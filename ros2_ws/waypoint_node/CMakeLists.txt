cmake_minimum_required(VERSION 3.16)
project(waypoint_node)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(waypoint_node src/waypoint_node.cpp)
ament_target_dependencies(waypoint_node rclcpp geometry_msgs nav_msgs)

install(TARGETS waypoint_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
