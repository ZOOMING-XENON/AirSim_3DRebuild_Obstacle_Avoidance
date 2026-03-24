cmake_minimum_required(VERSION 3.0.2)
project(3d_rebuild)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  sensor_msgs
  std_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  pcl_ros
  message_generation
)

# Generate messages
add_message_files(
  FILES
)

add_service_files(
  FILES
)

generate_messages(
  DEPENDENCIES
  sensor_msgs
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS
    roscpp
    rospy
    sensor_msgs
    std_msgs
    geometry_msgs
    nav_msgs
    pcl_conversions
    pcl_ros
    message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

# Python nodes
catkin_install_python(PROGRAMS
  scripts/pointcloud_fusion.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# C++ nodes (if needed)
# add_executable(pointcloud_fusion_node src/pointcloud_fusion_node.cpp)
# target_link_libraries(pointcloud_fusion_node ${catkin_LIBRARIES})
