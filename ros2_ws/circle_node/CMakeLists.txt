cmake_minimum_required(VERSION 3.16)
project(circle_node)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(circle_node src/circle_node.cpp)
ament_target_dependencies(circle_node rclcpp geometry_msgs)

install(TARGETS circle_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
