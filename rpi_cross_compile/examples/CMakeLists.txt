cmake_minimum_required(VERSION 3.16)

# Loaded before project() so `cmake ..` from build/ uses the Pi compiler.
# Passing -DCMAKE_TOOLCHAIN_FILE=toolchain-pi.cmake still works.
if(NOT CMAKE_SYSROOT)
  include("${CMAKE_CURRENT_LIST_DIR}/toolchain-pi.cmake")
endif()

project(rpi_cross_compile_examples LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(QT_INCLUDE "${CMAKE_SYSROOT}/usr/include/aarch64-linux-gnu/qt6")
if(NOT EXISTS "${QT_INCLUDE}/QtCore/QString")
  message(FATAL_ERROR
    "Qt6 headers are missing from the sysroot.\n"
    "On the Pi: sudo apt install qt6-base-dev\n"
    "Then re-run sync-sysroot.sh")
endif()

function(rpi_qt6_library out_var lib_name)
  set(lib_path "${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu/lib${lib_name}.so")
  if(NOT EXISTS "${lib_path}")
    set(lib_path "${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu/lib${lib_name}.so.6")
  endif()
  if(NOT EXISTS "${lib_path}")
    message(FATAL_ERROR
      "Qt6 library ${lib_name} is missing from the sysroot.\n"
      "On the Pi: sudo apt install qt6-base-dev\n"
      "Then re-run sync-sysroot.sh")
  endif()
  set(${out_var} "${lib_path}" PARENT_SCOPE)
endfunction()

rpi_qt6_library(QT_CORE_LIB Qt6Core)
rpi_qt6_library(QT_GUI_LIB Qt6Gui)
rpi_qt6_library(QT_WIDGETS_LIB Qt6Widgets)

add_executable(qt6_hello qt6_hello.cpp)
target_include_directories(qt6_hello PRIVATE
  "${QT_INCLUDE}"
  "${QT_INCLUDE}/QtCore"
)
target_link_libraries(qt6_hello PRIVATE "${QT_CORE_LIB}")

add_executable(qt6_gui qt6_gui.cpp)
target_include_directories(qt6_gui PRIVATE
  "${QT_INCLUDE}"
  "${QT_INCLUDE}/QtCore"
  "${QT_INCLUDE}/QtGui"
  "${QT_INCLUDE}/QtWidgets"
)
target_link_libraries(qt6_gui PRIVATE
  "${QT_WIDGETS_LIB}"
  "${QT_GUI_LIB}"
  "${QT_CORE_LIB}"
)
