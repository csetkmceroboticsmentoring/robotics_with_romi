cmake_minimum_required(VERSION 3.16)
project(track_auto_node)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(track_auto_node src/track_auto_node.cpp)
ament_target_dependencies(track_auto_node rclcpp geometry_msgs nav_msgs sensor_msgs)

install(TARGETS track_auto_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
