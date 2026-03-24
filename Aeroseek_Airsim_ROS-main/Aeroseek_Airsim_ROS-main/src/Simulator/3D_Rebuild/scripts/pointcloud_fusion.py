#!/usr/bin/env python3
"""
3D Reconstruction Node
======================
功能：
1. 订阅深度图，使用相机内参重建3D点云
2. 订阅已有的PointCloud2话题
3. 使用TF将点云转换到世界坐标系
4. 实现点云累积和融合

核心原理（小孔成像模型）：
- 像素坐标 (u, v) + 深度 d → 相机坐标系点 (X, Y, Z)
- 公式:
    X = d * (u - cx) / fx
    Y = d * (v - cy) / fy
    Z = d

订阅话题：
- /airsim_node/drone_1/front_center/DepthPlanner (深度图)
- /airsim_node/drone_1/front_center/DepthPlanner/camera_info (相机内参)
- /airsim_node/drone_1/odom_local_ros (无人机位姿 - 四元数)
- /airsim_node/drone_1/front_center/DepthPlanner/pointcloud (已有点云)

发布话题：
- /3d_rebuild/pointcloud (融合后的点云)
- /3d_rebuild/depth_pointcloud (从深度图重建的点云)
"""

import rospy
import numpy as np
import pcl
import pcl_ros
from sensor_msgs.msg import PointCloud2, PointField, Image, CameraInfo
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from cv_bridge import CvBridge
import tf2_ros
import tf
from message_filters import Subscriber, ApproximateTimeSynchronizer


class DepthToPointCloud:
    """深度图转3D点云类"""

    def __init__(self):
        # 参数
        self.max_depth = rospy.get_param('~max_depth', 50.0)  # 最大深度(m)
        self.min_depth = rospy.get_param('~min_depth', 0.1)   # 最小深度(m)
        self.voxel_size = rospy.get_param('~voxel_size', 0.1) # 体素滤波大小
        self.enable_fusion = rospy.get_param('~enable_fusion', True)  # 是否启用点云融合

        # 相机内参 (从camera_info获取)
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        self.width = None
        self.height = None

        # 无人机位姿 (四元数)
        self.drone_position = np.array([0.0, 0.0, 0.0])
        self.drone_orientation = np.array([0.0, 0.0, 0.0, 1.0])  # 四元数 (x, y, z, w)

        # 累积点云
        self.accumulated_cloud = pcl.PointCloud_PointXYZ()
        self.max_points = rospy.get_param('~max_points', 10000000)  # 最大点数

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # CV Bridge
        self.bridge = CvBridge()

        # 订阅者
        self.camera_info_received = False

        # 方案1: 使用ApproximateTimeSynchronizer同步深度图和相机信息
        self.depth_sub = Subscriber('/airsim_node/drone_1/front_center/DepthPlanner', Image)
        self.camera_info_sub = Subscriber('/airsim_node/drone_1/front_center/DepthPlanner/camera_info', CameraInfo)
        self.odom_sub = Subscriber('/airsim_node/drone_1/odom_local_ros', Odometry)

        sync = ApproximateTimeSynchronizer(
            [self.depth_sub, self.camera_info_sub, self.odom_sub],
            queue_size=10,
            slop=0.1  # 时间同步允许的误差(s)
        )
        sync.registerCallback(self.depth_callback)

        # 方案2: 直接订阅已有的点云
        self.existing_cloud_sub = rospy.Subscriber(
            '/airsim_node/drone_1/front_center/DepthPlanner/pointcloud',
            PointCloud2,
            self.existing_cloud_callback
        )

        # 发布者
        self.depth_pc_pub = rospy.Publisher('/3d_rebuild/depth_pointcloud', PointCloud2, queue_size=1)
        self.fused_pc_pub = rospy.Publisher('/3d_rebuild/pointcloud', PointCloud2, queue_size=1)

        # 定时器 - 定期发布融合点云
        self.publish_timer = rospy.Timer(rospy.Duration(0.1), self.publish_fused_cloud)

        rospy.loginfo("3D Rebuild Node initialized")
        rospy.loginfo("Subscribing to:")
        rospy.loginfo("  - /airsim_node/drone_1/front_center/DepthPlanner")
        rospy.loginfo("  - /airsim_node/drone_1/front_center/DepthPlanner/camera_info")
        rospy.loginfo("  - /airsim_node/drone_1/odom_local_ros")
        rospy.loginfo("Publishing to:")
        rospy.loginfo("  - /3d_rebuild/depth_pointcloud")
        rospy.loginfo("  - /3d_rebuild/pointcloud")

    def depth_callback(self, depth_msg, camera_info_msg, odom_msg):
        """深度图回调函数"""
        # 获取相机内参
        if not self.camera_info_received:
            self.fx = camera_info_msg.K[0]
            self.fy = camera_info_msg.K[4]
            self.cx = camera_info_msg.K[2]
            self.cy = camera_info_msg.K[5]
            self.width = camera_info_msg.width
            self.height = camera_info_msg.height
            self.camera_info_received = True
            rospy.loginfo(f"Camera params: fx={self.fx}, fy={self.fy}, cx={self.cx}, cy={self.cy}")
            rospy.loginfo(f"Image size: {self.width}x{self.height}")

        # 获取无人机位姿 (从odom中提取四元数)
        self.drone_position = np.array([
            odom_msg.pose.pose.position.x,
            odom_msg.pose.pose.position.y,
            odom_msg.pose.pose.position.z
        ])
        self.drone_orientation = np.array([
            odom_msg.pose.pose.orientation.x,
            odom_msg.pose.pose.orientation.y,
            odom_msg.pose.pose.orientation.z,
            odom_msg.pose.pose.orientation.w
        ])

        # 转换深度图
        try:
            # AirSim深度图是32FC1格式
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="32FC1")
        except Exception as e:
            rospy.logerr(f"Failed to convert depth image: {e}")
            return

        # 深度图转点云
        pointcloud = self.depth_to_pointcloud(cv_depth, depth_msg.header.stamp)

        # 发布从深度图重建的点云
        if pointcloud.width > 0:
            self.depth_pc_pub.publish(pointcloud)

            # 融合点云
            if self.enable_fusion:
                self.fuse_pointcloud(pointcloud)

    def depth_to_pointcloud(self, depth_image, stamp):
        """
        核心函数：深度图 -> 3D点云

        小孔成像模型反投影：
        ====================
        已知: 像素坐标(u, v), 深度d, 相机内参(fx, fy, cx, cy)
        求: 3D坐标(X, Y, Z)

        步骤:
        1. 归一化坐标: x_norm = (u - cx) / fx, y_norm = (v - cy) / fy
        2. 计算相机坐标系下的3D坐标:
           X = x_norm * depth
           Y = y_norm * depth
           Z = depth
        3. 使用TF转换到世界坐标系(这里简化为直接使用)
        """
        height, width = depth_image.shape

        # 创建点云数组
        points = []

        for v in range(0, height, 2):  # 步长2降采样，减少计算量
            for u in range(0, width, 2):
                d = depth_image[v, u]

                # 检查深度有效性
                if np.isnan(d) or np.isinf(d):
                    continue
                if d < self.min_depth or d > self.max_depth:
                    continue

                # 小孔成像反投影公式
                # 像素 -> 归一化相机坐标 -> 3D
                x = (u - self.cx) * d / self.fx
                y = (v - self.cy) * d / self.fy
                z = d

                points.append([x, y, z])

        # 创建PCL点云
        cloud = pcl.PointCloud_PointXYZ()
        if len(points) > 0:
            cloud.from_list(points)

        # 设置点云头信息
        header = cloud.make_header()
        header.stamp = stamp.to_nsec()
        header.frame_id = 'world_ros'
        cloud.header = header

        return cloud

    def existing_cloud_callback(self, cloud_msg):
        """已有的点云回调"""
        # 如果想要融合已有的点云，可以在这里处理
        rospy.logdebug(f"Received existing pointcloud with {cloud_msg.width} points")

    def fuse_pointcloud(self, new_cloud):
        """
        点云融合
        =====
        将新点云与累积点云合并
        """
        if new_cloud.width == 0:
            return

        # 合并点云
        if self.accumulated_cloud.width == 0:
            self.accumulated_cloud = new_cloud
        else:
            # 使用PCL拼接
            combined = pcl.PointCloud_PointXYZ()
            # 简单合并 (实际应用中可能需要去重/滤波)
            all_points = list(self.accumulated_cloud) + list(new_cloud)
            if len(all_points) > self.max_points:
                # 如果超过最大点数，只保留最近的
                all_points = all_points[-self.max_points:]
            combined.from_list(all_points)
            self.accumulated_cloud = combined

        rospy.loginfo(f"Fused pointcloud: {self.accumulated_cloud.width} points")

    def publish_fused_cloud(self, event):
        """定时发布融合后的点云"""
        if self.accumulated_cloud.width > 0 and self.enable_fusion:
            # 转换为ROS消息
            ros_cloud = pcl_ros.toROSMessage(self.accumulated_cloud)
            ros_cloud.header.stamp = rospy.Time.now()
            ros_cloud.header.frame_id = 'world_ros'
            self.fused_pc_pub.publish(ros_cloud)


def main():
    rospy.init_node('3d_rebuild_node', anonymous=True)

    try:
        node = DepthToPointCloud()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
