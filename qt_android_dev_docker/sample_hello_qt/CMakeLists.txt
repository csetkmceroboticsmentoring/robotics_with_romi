cmake_minimum_required(VERSION 3.21)

project(hello_qt_android VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Qt6 REQUIRED COMPONENTS Quick QuickControls2)

qt_standard_project_setup(REQUIRES 6.5)

qt_add_executable(hello_qt_android
    main.cpp
)

qt_add_qml_module(hello_qt_android
    URI HelloQt
    VERSION 1.0
    QML_FILES
        Main.qml
)

target_link_libraries(hello_qt_android PRIVATE Qt6::Quick Qt6::QuickControls2)

set_target_properties(hello_qt_android PROPERTIES
    QT_ANDROID_PACKAGE_NAME org.qtproject.example.hello_qt_android
    QT_ANDROID_APP_NAME "Hello Qt Android"
    QT_ANDROID_MIN_SDK_VERSION 28
    QT_ANDROID_TARGET_SDK_VERSION 37
)
