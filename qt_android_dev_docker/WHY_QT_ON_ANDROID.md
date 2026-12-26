# Why Qt on Android

This file explains why this repository puts Qt apps on an Android phone. Setup commands live in [README.md](README.md). The first hardware example lives in [QT_SENSORS_EXAMPLE.md](QT_SENSORS_EXAMPLE.md).

## A bachelor's course has limited time

Lab time, project time, and study time are finite. Each extra programming language takes weeks of syntax, tools, and debugging habits. Even with LLM-assisted coding, that work stays difficult: the person still has to read the generated code, use the new toolchain, and debug failures in a language they do not yet know well. Those weeks come out of the topics robotics actually needs: `C++`, kinematics, control, sensing, and time on the robot.

Robotics needs a deeper knowledge of `C++`. Motor control, sensor drivers, kinematics, visualization, and host software in this repository already live in that language. Language time is better spent making `C++` stronger, including memory, types, build systems, and debugging.

Qt keeps the phone in that same `C++` ecosystem. Application logic stays in `C++`. The touch UI is QML, a small declarative layer on top of that `C++` code. An Android app can use the same language and CMake workflow already used on the desktop and the Raspberry Pi. Robot software, including the phone, can stay on one primary language, and there is no need to learn Java for Android. ROS 2's main client library, `rclcpp`, is `C++`. Community projects have cross-compiled `rclcpp` for Android, so a phone ROS 2 node can stay in that same language.

## Why a phone is in this project

A phone is already a capable robot computer. It has a camera, IMU, GPS, touchscreen, Bluetooth, Wi-Fi, and its own battery. A phone is often already available before a Raspberry Pi is.

The same drive base can use a lab PC, a Raspberry Pi, or a phone as the host. The phone is often already on hand. The robot supplies the motors, encoders, and motor controller.

The split of work stays the same on every host:

- The motor-controller MCU owns PWM, encoder counting, wheel PID, odometry, and the watchdog.
- The phone, Pi, or PC sends wheel-speed commands and reads pose.
- A smartphone can run ROS 2. Android is outside the official ROS 2 platform list, so phone builds use community toolchains. The phone can also be a camera, sensor pack, compute host, and operator device.

## Why Qt

This repository already uses Qt. Desktop robot apps live in [`qt_cpp/`](../qt_cpp/). Python simulations use PySide6. Raspberry Pi examples use Qt 6. A phone app in Qt reuses that knowledge: `C++`, CMake, signals, serial, networking, and QML.

The move from Qt for Python to Qt `C++` is also easy. PySide6 in this repository, and PyQt, use the same Qt classes, signals and slots, widgets, and QML ideas as Qt `C++`. A Python prototype can move to `C++` without learning a new UI toolkit.

The same person can write a desktop viewer, a Pi app, and a phone app in the same ecosystem. The Android Docker image already includes the Qt modules a robot phone app needs.

| Module | Job on the robot phone |
|---|---|
| Qt Quick / QML | Touch teleop, status screen, virtual joystick |
| Sensors | Accelerometer, gyroscope, compass |
| Positioning | GPS pose outdoors |
| Multimedia | Camera preview and simple vision |
| Serial Port, Bluetooth, WebSockets | Commands to the MCU, Pi, or lab PC |
| Charts | Live speed, battery, and IMU plots |
| Network | TCP to the existing inverse-kinematics apps |
| Virtual Keyboard | Text entry on a phone screen |

Android UI in this project uses Qt Quick. Phone screens are touch-first and usually portrait, so QML is the natural UI layer. `C++` still owns the robot logic, protocol, and sensor processing.

## What to build with Qt on Android

Use the phone for jobs that match its hardware:

- Operator console: drive, stop, and show pose and battery.
- Sensor pack: camera frames and IMU readings.
- Compute host on the robot, talking to the MCU over USB serial or BLE/Wi-Fi.
- ROS 2 nodes on the phone, with a Qt UI for teleop, status, and sensors. Phone ROS 2 builds are community work; official ROS 2 packages target platforms such as Ubuntu.
- Apps that reuse Qt skills from the desktop and Pi work.

Keep real-time motor control on the MCU. A phone can run ROS 2 through a community Android build. Official ROS 2 packages target the Pi and a PC.

## Why this Docker image

An Android build needs a matching Qt kit, JDK, Android SDK, NDK, Gradle, and `adb`. The image in this folder pins those versions so a WSL or Linux host can build and install a phone app without a separate local Android install. This image builds Qt Android apps. It does not currently include a ROS 2 Android toolchain. Follow [README.md](README.md) for the commands.

## Where to go next

1. Build the image, then build and install [`sample_hello_qt`](sample_hello_qt/).
2. Run Sensors Showcase with [QT_SENSORS_EXAMPLE.md](QT_SENSORS_EXAMPLE.md).
3. Write a small robot app: a QML screen, one phone sensor, and a serial or network link to the robot.

## Interesting examples from the official Qt list

These Qt 6.12.1 examples match modules that are useful on an Android robot host. Clone the matching module tag, then build the example with `build_apk.sh`.

| Example | Module | What it shows | Robot use |
|---|---|---|---|
| [Bluetooth Chat](https://doc.qt.io/qt-6/qtbluetooth-btchat-example.html) | Qt Bluetooth | RFCOMM chat between devices | Phone link to a Bluetooth MCU or another robot host |
| [Map Viewer (QML)](https://doc.qt.io/qt-6/qtlocation-mapviewer-example.html) | Qt Location | Map display, address search, and driving directions | Outdoor pose and route display |
| [Satellite Info](https://doc.qt.io/qt-6/qtpositioning-satelliteinfo-example.html) | Qt Positioning | Current position and satellites in view | GPS status on the phone |
| [Serial Terminal](https://doc.qt.io/qt-6/qtserialport-terminal-example.html) | Qt Serial Port | Open a serial port, then read and write data | USB serial commands to the motor MCU |
| [QML Oscilloscope](https://doc.qt.io/qt-6/qtcharts-qmloscilloscope-example.html) | Qt Charts | Fast live plots in QML | Wheel speed, battery, and IMU traces |
| [View3D](https://doc.qt.io/qt-6/qtquick3d-view3d-example.html) | Qt Quick 3D | One 3D scene from several cameras | Robot or sensor view in 3D |
| [Secure Socket Client](https://doc.qt.io/qt-6/qtnetwork-securesocketclient-example.html) | Qt Network | Encrypted SSL socket connection | TLS link from the phone to a lab PC or cloud service |
| [QML Camera](https://doc.qt.io/qt-6/qtmultimedia-declarative-camera-example.html) | Qt Multimedia | Camera preview, still capture, and video | Phone camera on the robot |

The Docker image already includes Bluetooth, Positioning, Serial Port, Charts, Quick 3D, Network, and Multimedia. Map Viewer needs Qt Location, which is not in the image yet. Add `qtlocation` to `QT_MODULES` in the `Dockerfile` and rebuild before building that example. Secure Socket Client also needs the Android OpenSSL libraries already packaged by this image.
