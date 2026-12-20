cmake_minimum_required(VERSION 3.16)
project(ros2_ws)

# Build every ROS 2 package in this workspace.
# Add a new node by creating a folder with package.xml and CMakeLists.txt.
file(GLOB _ws_entries CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/*")
list(SORT _ws_entries)

set(ROS2_WS_PACKAGES "")
foreach(_entry IN LISTS _ws_entries)
  set(_pkg_dir "${CMAKE_CURRENT_SOURCE_DIR}/${_entry}")
  if(IS_DIRECTORY "${_pkg_dir}"
     AND EXISTS "${_pkg_dir}/CMakeLists.txt"
     AND EXISTS "${_pkg_dir}/package.xml")
    list(APPEND ROS2_WS_PACKAGES "${_entry}")
  endif()
endforeach()

if(NOT ROS2_WS_PACKAGES)
  message(FATAL_ERROR "No ROS 2 packages found in ${CMAKE_CURRENT_SOURCE_DIR}")
endif()

message(STATUS "ROS 2 packages: ${ROS2_WS_PACKAGES}")

foreach(_pkg IN LISTS ROS2_WS_PACKAGES)
  add_subdirectory("${_pkg}")
  # ament_cmake stores the current package name globally.
  unset(_AMENT_PACKAGE_NAME)
endforeach()
