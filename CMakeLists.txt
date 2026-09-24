cmake_minimum_required(VERSION 3.5)
project(orbslam3)

# You should set the PYTHONPATH to your own python site-packages path
# set(ENV{PYTHONPATH} "/opt/ros/foxy/lib/python3.8/site-packages/")
# ROS 2 Humble uses the Python environment configured by /opt/ros/humble/setup.bash

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${CMAKE_CURRENT_SOURCE_DIR}/CMakeModules)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(Sophus REQUIRED)
find_package(Pangolin REQUIRED)
find_package(OpenCV REQUIRED)
# find_package(ORB_SLAM3 REQUIRED)

set(ORB_SLAM3_ROOT_DIR "/home/rg-asus-01/ORB_SLAM3")

set(ORB_SLAM3_LIBRARY
    ${ORB_SLAM3_ROOT_DIR}/lib/libORB_SLAM3.so
)

include_directories(
  include
  ${ORB_SLAM3_ROOT_DIR}
  ${ORB_SLAM3_ROOT_DIR}/include
  ${ORB_SLAM3_ROOT_DIR}/include/CameraModels
  ${EIGEN3_INCLUDE_DIRS}
  /usr/include/eigen3
)

link_directories(
  include
)

# --------------------------------------------------------------------------
# Shared RViz2 visualization helper (map_points PointCloud2 + current_frame
# Image), used by all four SLAM executables. Requires System::GetAllMapPoints()
# — see ORB_SLAM3_core_patch/add-GetAllMapPoints.patch.
# --------------------------------------------------------------------------
add_library(orbslam3_visualization STATIC
  src/orbslam3-visualization.cpp
)
ament_target_dependencies(orbslam3_visualization
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  cv_bridge
  Pangolin
)
target_link_libraries(orbslam3_visualization
  ${ORB_SLAM3_LIBRARY}
  ${OpenCV_LIBS}
)

add_executable(mono
  src/monocular/mono.cpp
  src/monocular/monocular-slam-node.cpp
)
ament_target_dependencies(
  mono
  rclcpp
  sensor_msgs
  cv_bridge
  Pangolin
)
target_link_libraries(mono
  orbslam3_visualization
  ${ORB_SLAM3_LIBRARY}
  ${OpenCV_LIBS}
)

add_executable(rgbd
  src/rgbd/rgbd.cpp
  src/rgbd/rgbd-slam-node.cpp
)
ament_target_dependencies(
  rgbd
  rclcpp
  sensor_msgs
  cv_bridge
  message_filters
  Pangolin
)
target_link_libraries(rgbd
  orbslam3_visualization
  ${ORB_SLAM3_LIBRARY}
  ${OpenCV_LIBS}
)

add_executable(stereo
  src/stereo/stereo.cpp
  src/stereo/stereo-slam-node.cpp
)
ament_target_dependencies(
  stereo
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  cv_bridge
  message_filters
  Pangolin
)
target_link_libraries(stereo
  orbslam3_visualization
  ${ORB_SLAM3_LIBRARY}
  ${OpenCV_LIBS}
)

add_executable(stereo-inertial
  src/stereo-inertial/stereo-inertial.cpp
  src/stereo-inertial/stereo-inertial-node.cpp
)
ament_target_dependencies(
  stereo-inertial
  rclcpp
  sensor_msgs
  cv_bridge
  message_filters
  Pangolin
)
target_link_libraries(stereo-inertial
  orbslam3_visualization
  ${ORB_SLAM3_LIBRARY}
  ${OpenCV_LIBS}
)

install(TARGETS
  mono
  rgbd
  stereo
  stereo-inertial
  DESTINATION lib/${PROJECT_NAME}
)

# ib2_msgs/IMU -> sensor_msgs/Imu relay (Int-Ball2 sim, stereo-inertial mode)
install(PROGRAMS
  scripts/ib2_imu_relay.py
  scripts/odom_eval.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files, RViz2 config, and settings YAMLs/vocabulary layout
# referenced by launch/orbslam3.launch.py.
install(DIRECTORY launch rviz config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
