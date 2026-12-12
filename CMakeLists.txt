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
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(Sophus REQUIRED)
find_package(Pangolin REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# find_package(ORB_SLAM3 REQUIRED)

set(ORB_SLAM3_ROOT_DIR "$ENV{HOME}/ORB_SLAM3" CACHE PATH
  "Path to the built ORB-SLAM3 source tree")
if(NOT EXISTS "${ORB_SLAM3_ROOT_DIR}/lib/libORB_SLAM3.so")
  message(FATAL_ERROR
    "ORB-SLAM3 library not found at ${ORB_SLAM3_ROOT_DIR}/lib/libORB_SLAM3.so. "
    "Build ORB-SLAM3 first or set -DORB_SLAM3_ROOT_DIR=<path>.")
endif()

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
# orbslam3/srv/SaveMap, served by every SLAM executable on /orbslam3/save_map
# and called by scripts/map_saver_gui.py.
# --------------------------------------------------------------------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SaveMap.srv"
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

# --------------------------------------------------------------------------
# Shared RViz2 visualization helper (map_points PointCloud2 + current_frame
# Image), used by all four SLAM executables. Requires System::GetAllMapPoints()
# The linked ORB-SLAM3 fork must provide System::GetAllMapPoints().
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

# --------------------------------------------------------------------------
# Shared map saving (/orbslam3/save_map service), used by all four SLAM
# executables. Requires System::SaveMap() in the ORB-SLAM3 core.
# --------------------------------------------------------------------------
add_library(orbslam3_map_saver STATIC
  src/orbslam3-map-saver.cpp
)
target_compile_features(orbslam3_map_saver PRIVATE cxx_std_17)
ament_target_dependencies(orbslam3_map_saver
  rclcpp
  cv_bridge
  Pangolin
)
target_link_libraries(orbslam3_map_saver
  ${ORB_SLAM3_LIBRARY}
  ${OpenCV_LIBS}
  "${cpp_typesupport_target}"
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
  orbslam3_map_saver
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
  orbslam3_map_saver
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
  orbslam3_map_saver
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
  std_msgs
  cv_bridge
  message_filters
  Pangolin
)
target_link_libraries(stereo-inertial
  orbslam3_visualization
  orbslam3_map_saver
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
  scripts/map_saver_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files, RViz2 config, and settings YAMLs
# referenced by launch/orbslam3.launch.py.
install(DIRECTORY launch rviz config
  DESTINATION share/${PROJECT_NAME}/
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
