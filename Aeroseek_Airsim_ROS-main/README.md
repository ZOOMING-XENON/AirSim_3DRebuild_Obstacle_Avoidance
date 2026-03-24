## 📁 项目目录结构说明

本项目基于 ROS + AirSim 构建, 目录结构如下：

```
.
├── .vscode/                # VS Code 配置文件夹
├── build/                  # catkin 编译生成目录（自动生成，可忽略）
├── devel/                  # catkin 开发环境目录（自动生成，可忽略）
├── shfiles/                # 自定义脚本文件夹（如启动脚本、工具脚本）
├── src/                    # ROS 工作空间源码目录
│   ├── AirsimLib/          # AirSim 原始源码和依赖库
│   │   ├── AirLib/         # AirSim 核心飞行控制库
│   │   ├── cmake/          # CMake 配置模板和宏
│   │   ├── external/       # 第三方依赖库（rpc）
│   │   └── MavLinkCom/     # MAVLink 通信库
│   └── Simulator/          # 自定义 ROS 仿真模块合集
│       ├── airsim_ros_pkgs/   # ROS 封装的 AirSim 接口（话题/服务桥接）
│       ├── quadrotor_msgs/    # 自定义消息定义包（如 PositionCommand）
│       ├── uav_control/       # 控制器主程序（接收 odom、输出控制指令）
│       └── uav_utils/         # 控制与导航通用工具包（坐标转换、旋转变化等）
├── .catkin_workspace       # 标记 catkin workspace
├── .gitignore              # Git 忽略规则
└── README.md               # 项目说明文件（即本文件）
```

### 📌 补充说明

- 本项目基于 `catkin` 构建系统，所有 ROS 包放置于 `src/Simulator/` 中。
- `AirsimLib/` 是直接集成的 AirSim 源码，通常不修改，也不建议提交其编译产物。
- `quadrotor_msgs/` 中定义了如 `PositionCommand.msg` 的消息类型，用于控制数据通信。
- `uav_control/` 为主控制逻辑 ROS 包，包含控制节点与参数配置。
- `uav_utils/` 封装了控制/导航过程常用的数学工具与四元数等旋转矩阵函数。

### 使用教程

1. 本项目基于`Ubuntu20.04 WSL`，`ros-noetic`以及`Cosys-AirSim v3.3 for Unreal v5.5`构建。

2. 首先需要下载本仓库（建议下载到WSL目录下）
    ```
    git clone https://github.com/Gancenty/Aeroseek_Airsim_ROS.git
    ```

3. 安装`ros-noetic`，推荐使用fish ros一键安装
    ```
    wget http://fishros.com/install -O fishros && . fishros
    ```ok
    安装 mavros
    ```
    sudo apt-get install ros-noetic-mavros
    cd /opt/ros/noetic/lib/mavros
    sudo ./install_geographiclib_datasets.sh

    ```
    安装Foxglove，用于Windows可视化
    ```
    sudo apt install ros-$ROS_DISTRO-foxglove-bridge
    ```ok
    安装 pybind11_catkin
    ```
    sudo apt install ros-$ROS_DISTRO-pybind11-catkin
    ```ok
    安装 octomap
    ```
    sudo apt install ros-noetic-octomap-server
    ```ok
    新建conda环境
    ```
    conda create -n airsim python=3.10
    conda activate airsim
    conda install libffi==3.3
    pip install rospkg scipy ruamel.yaml safetensors opencv-python==4.11.0.86 opencv-contrib-python==4.11.0.86 empy==3.3.4 numpy==1.26.4 -i https://pypi.tuna.tsinghua.edu.cn/simple
    ```ok
    

4. 编译本项目
    ```
    catkin_make
    ```

5. 复制`src/Simulator/airsim_ros_pkgs/config/settings.json`到Windows的`~\Documents\AirSim`目录下。(我重写了一个)（win的文件也是我新建的）

    更改`src/Simulator/airsim_ros_pkgs/config/vehicle.yaml`中的相对应相机分辨率，（我保持的160）
    
    更改`src/Simulator/airsim_ros_pkgs/launch/airsim_node.launch`中的`host`为Windows的ip地址，
    需要通过在WSL终端运行`ip route show | grep -i default | awk '{ print $3}'`查看，通常是`172.22.96.1` 

    我查下来实验室电脑是<arg name="host" default="172.29.64.1" ls/>
    '''
    (airsim) zhexi@DESKTOP-6HLC19L:~/Aeroseek_Airsim_ROS-main$ nc -vz 192.168.122.239 41451
    Connection to 192.168.122.239 41451 port [tcp/*] succeeded!
    (airsim) zhexi@DESKTOP-6HLC19L:~/Aeroseek_Airsim_ROS-main$n 
    c -vz 192.168.122.1 41451
    nc: connect to 192.168.122.1 port 41451 (tcp) failed: Connection refused
    '''
    注意UE5的防火墙允许公有访问。

5. 编译成功后测试与Airsim的连接，Windows启动Airsim，WSL运行以下命令，观察是否连接成功，
    ```
    source ./devel/setup.bash
    roslaunch airsim_ros_pkgs airsim_node.launch 
    ```
    成功后可以运行`rqt_image_view`查看深度图。

6. Airsim的控制话题（姿态控制或者角速度控制）为`/setpoint_raw/attitude`，如需控制器则需要运行以下命令（airsim_node默认启动）
    ```
    source ./devel/setup.bash
    roslaunch uav_control control_node.launch 
    ```
    该节点会订阅`/position_cmd`收到的PositionCommand信息，用于发布`/airsim_node/drone_1/setpoint_raw/attitude`话题到Airsim实现位置，速度，加速度和偏航角控制。

    测试文件在`src/Simulator/uav_control/scripts/main.py`。用于发布目标点。

7. 将Policy中的Aeroseek附加到PYTHONPATH中，注意`~/Aeroseek_Airsim_ROS/src/Policy`路径可能不一样在你的电脑上。
    ```
    export PYTHONPATH=$PYTHONPATH:~/Aeroseek_Airsim_ROS/src/Policy
    ```
    
### Issue

1. 使用conda的python运行cv_bridge相关代码时候报错`ImportError: /lib/x86_64-linux-gnu/libp11-kit.so.0: undefined symbol: ffi_type_pointer, version LIBFFI_BASE_7.0`解决方案
    ```
    conda install libffi==3.3
    ```

2. 避免每次都要`source ./devel/setup.bash`的方法，打开`~/.bashrc`文件，最后面加上这一段。
    ```
    if [ -f ./devel/setup.bash ]; then
        source ./devel/setup.bash
        echo 'ros source success'
    fi
    ```

3. 删除所有的__pycache__文件夹
    ```
    find . -type d -name "__pycache__" -exec rm -r {} +
    ```

4. 删除所有的Zone.Identifier文件
    ```
    find . -type f -name '*:Zone.Identifier' -delete
    ```
5. 清除缓存
# 删除 build 和 devel 目录（这将强制完全重新编译）
rm -rf build/ devel/

# 重新编译
catkin_make

# 重新加载环境

# 确保 source 了 ROS (不要用 conda 的)
source /opt/ros/noetic/setup.bash

# 运行编译，强制指定 python 和 empy
catkin_make \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_INCLUDE_DIR=/usr/include/python3.8 \
  -DPYTHON_LIBRARY=/usr/lib/x86_64-linux-gnu/libpython3.8.so
 
roslaunch airsim_ros_pkgs airsim_node.launch output:=screen host:=192.168.122.239



### 常用ROS操作
A. 查看无人机状态 (位置、速度)
只看位置 (x, y, z)
rostopic echo /airsim_node/drone_1/odom_local_ros/pose/pose/position

只看姿态 (四元数)
rostopic echo /airsim_node/drone_1/odom_local_ros/pose/pose/orientation

只看线速度
rostopic echo /airsim_node/drone_1/odom_local_ros/twist/twist/linear

B. 查看传感器数据 (IMU)
查看加速度和角速度
rostopic echo /airsim_node/drone_1/imu/Imu/angular_velocity
rostopic echo /airsim_node/drone_1/imu/Imu/linear_acceleration

C. 查看地图数据 (Octomap)注意：地图数据量很大，不要直接 echo 整个话题，会卡死终端。
只看地图元数据 (分辨率、边界框)
rostopic echo /octomap_full/header
rostopic info /octomap_binary

D. 查看图像/深度图数据图像数据是二进制大数组，直接 echo 会看到一堆数字，通常只看头部信息或频率。
查看图像发布的频率 (Hz) 和 延迟
rostopic hz /airsim_node/drone_1/front_center/DepthPlanner

查看图像的尺寸 (width, height, encoding)
rostopic echo /airsim_node/drone_1/front_center/DepthPlanner/header
或者查看压缩后的信息
rostopic info /airsim_node/drone_1/front_center/DepthPlanner/compressed

E. 查看轨迹和路径
查看规划好的全局路径 (包含一系列点位)
rostopic echo /airsim_node/drone_1/odom_path/poses[0]  # 只看第一个点

查看当前设定的目标点 (如果有)
rostopic echo /move_base_simple/goal


如果之前 rqt_image_view 打不开，可以用命令行简单检查图像是否正常发布：
        # 如果这个命令能每隔几秒返回 "received 1 messages"，说明图像节点工作正常，只是 GUI 库有问题
    rostopic hz /airsim_node/drone_1/front_center/DepthPlanner
    
# foxglove

首先打开UE环境
# 设置转发

## 1. 获取 WSL Ubuntu-20.04 的 IP (根据你的发行版名称调整，如果是默认的 Ubuntu 则去掉 -d Ubuntu-20.04)
$wsl_name = "Ubuntu-20.04" 
$wsl_ip = (wsl -d $wsl_name -- ip addr show eth0 | Select-String "inet ").ToString().Split()[5].Split('/')[0]
Write-Host "Found WSL IP: $wsl_ip"

## 2. 添加转发规则 (将 Windows 的 8765 转发到 $wsl_ip 的 8765)
netsh interface portproxy add v4tov4 listenport=8765 listenaddress=0.0.0.0 connectport=8765 connectaddress=$wsl_ip

## 3. 验证规则
netsh interface portproxy show all

# 启动ros：
source /opt/ros/noetic/setup.bash
source ./devel/setup.bash
## 验证环境变量是否加载成功 (应该能看到 airsim_ros_pkgs 的路径)
echo $ROS_PACKAGE_PATH
roslaunch airsim_ros_pkgs airsim_node.launch 

# 启动foxbridge
## 再次确保 source 了环境 (如果是新开的终端)
source /opt/ros/noetic/setup.bash
cd Aeroseek_Airsim_ROS-main/
source ./devel/setup.bash


## 启动 bridge
roslaunch foxglove_bridge foxglove_bridge.launch port:=8765

