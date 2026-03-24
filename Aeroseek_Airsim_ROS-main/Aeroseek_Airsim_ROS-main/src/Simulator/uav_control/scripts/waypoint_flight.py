#!/usr/bin/env python3
import rospy
import numpy as np
from quadrotor_msgs.msg import PositionCommand
from nav_msgs.msg import Odometry

odom_topic = "/airsim_node/drone_1/odom_local_ros"
cmd_topic = "/position_cmd"

# 航点列表 [x, y, z]
waypoints = [
    [0, 0, 0],
    [20, 0, 0],
    [20, 40, 0],
    [0, 40, 0],
]
hover_time = 2.0  # 每个点悬停时间(秒)
flight_time = 8.0  # 飞行到下一个点的时间

current_pos = [0, 0, 0]


def odom_callback(data):
    global current_pos
    current_pos = [
        data.pose.pose.position.x,
        data.pose.pose.position.y,
        data.pose.pose.position.z,
    ]


class Poly5Traj:
    def __init__(self, p0, p1, T):
        self.p0 = np.array(p0)
        self.p1 = np.array(p1)
        self.T = T

    def get_position(self, t):
        if t > self.T:
            t = self.T
        tau = t / self.T
        # 5次多项式
        a0 = self.p0
        a3 = 10 * (self.p1 - self.p0)
        a4 = -15 * (self.p1 - self.p0)
        a5 = 6 * (self.p1 - self.p0)
        return a0 + a3 * tau**3 + a4 * tau**4 + a5 * tau**5

    def get_velocity(self, t):
        if t > self.T:
            t = self.T
        tau = t / self.T
        a3 = 10 * (self.p1 - self.p0)
        a4 = -15 * (self.p1 - self.p0)
        a5 = 6 * (self.p1 - self.p0)
        return (3 * a3 * tau**2 + 4 * a4 * tau**3 + 5 * a5 * tau**4) / self.T

    def get_acceleration(self, t):
        if t > self.T:
            t = self.T
        tau = t / self.T
        a3 = 10 * (self.p1 - self.p0)
        a4 = -15 * (self.p1 - self.p0)
        a5 = 6 * (self.p1 - self.p0)
        return (6 * a3 * tau + 12 * a4 * tau**2 + 20 * a5 * tau**3) / (self.T**2)


if __name__ == "__main__":
    rospy.init_node("waypoint_flight_node", anonymous=False)
    cmd_pub = rospy.Publisher(cmd_topic, PositionCommand, queue_size=10)
    odom_sub = rospy.Subscriber(odom_topic, Odometry, odom_callback, queue_size=10)

    rospy.sleep(1.0)
    print(f"Starting waypoint flight through {len(waypoints)} points")

    idx = 0
    t_waypoint = 0.0
    is_hovering = True
    hover_start = 0

    rate = rospy.Rate(20)

    while not rospy.is_shutdown():
        if is_hovering:
            # 悬停模式
            cmd = PositionCommand()
            cmd.position.x = waypoints[idx][0]
            cmd.position.y = waypoints[idx][1]
            cmd.position.z = waypoints[idx][2]
            cmd.velocity.x = 0
            cmd.velocity.y = 0
            cmd.velocity.z = 0
            cmd.acceleration.x = 0
            cmd.acceleration.y = 0
            cmd.acceleration.z = 0
            cmd.yaw = 0
            cmd_pub.publish(cmd)

            if hover_start == 0:
                hover_start = rospy.Time.now().to_sec()

            if rospy.Time.now().to_sec() - hover_start >= hover_time:
                is_hovering = False
                hover_start = 0
                idx = (idx + 1) % len(waypoints)
        else:
            # 飞行模式
            t_waypoint += 0.05
            traj = Poly5Traj(
                waypoints[(idx - 1) % len(waypoints)], waypoints[idx], flight_time
            )

            pos = traj.get_position(t_waypoint)
            vel = traj.get_velocity(t_waypoint)
            acc = traj.get_acceleration(t_waypoint)

            cmd = PositionCommand()
            cmd.position.x = pos[0]
            cmd.position.y = pos[1]
            cmd.position.z = pos[2]
            cmd.velocity.x = vel[0]
            cmd.velocity.y = vel[1]
            cmd.velocity.z = vel[2]
            cmd.acceleration.x = acc[0]
            cmd.acceleration.y = acc[1]
            cmd.acceleration.z = acc[2]
            cmd.yaw = 0
            cmd_pub.publish(cmd)

            if t_waypoint >= flight_time:
                is_hovering = True
                t_waypoint = 0

        rate.sleep()
