cmake_minimum_required(VERSION 3.16)
project(romi_diff_drive)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(romi_diff_drive
  src/romi_diff_drive.cpp
  src/i2c_slave.cpp
)
target_include_directories(romi_diff_drive PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(romi_diff_drive
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  diagnostic_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS romi_diff_drive
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
