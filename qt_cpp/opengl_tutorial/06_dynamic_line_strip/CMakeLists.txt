cmake_minimum_required(VERSION 3.16)
project(opengl_lesson_06)

set(CMAKE_AUTOMOC ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall")

find_package(Qt6 COMPONENTS Core Widgets OpenGL OpenGLWidgets REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_executable(opengl_lesson_06 main.cpp)
target_include_directories(opengl_lesson_06 PRIVATE ${HELPER_OPENGL_DIR})
target_link_libraries(opengl_lesson_06
                      helper_opengl
                      Eigen3::Eigen
                      Qt6::Core
                      Qt6::Widgets
                      Qt6::OpenGL)
