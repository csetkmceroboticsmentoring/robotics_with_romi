# Qt Sensors example with the Android Docker

This file shows how to clone, build, and install the official Qt Sensors Showcase example on an Android phone using the Qt 6.12.1 Docker image in this folder.

The example lives in the Qt Sensors repository:

```text
https://code.qt.io/qt/qtsensors.git
```

Clone tag `v6.12.1` so the example matches the Qt version in the image.

## Start the Docker shell

From the host:

```bash
cd qt_android_dev_docker
./launch_docker_shell.sh
```

The repository root is mounted at `/workspace`. Run the remaining commands inside the container unless a step says otherwise.

Confirm the toolchain:

```bash
verify_setup.sh
```

Qt Sensors is already installed in the image. Confirm the Android libraries:

```bash
ls /opt/Qt/6.12.1/android_arm64_v8a/lib/libQt6Sensors_arm64-v8a.so
ls /opt/Qt/6.12.1/android_arm64_v8a/lib/cmake/Qt6Sensors
```

You do not need to compile the Sensors module before building the example.

## Clone the matching example

```bash
cd /workspace
rm -rf qtsensors
git clone --branch v6.12.1 --depth 1 https://code.qt.io/qt/qtsensors.git
```

If the repository is already cloned, switch it to the matching tag and delete any old CMake cache:

```bash
cd /workspace/qtsensors
git fetch --tags
git checkout v6.12.1
rm -rf build-android
```

Confirm the version:

```bash
git -C /workspace/qtsensors describe --tags --always
grep QT_REPO_MODULE_VERSION /workspace/qtsensors/.cmake.conf
```

Both commands should report `6.12.1`.

## Connect the phone

Enable **Developer options** and **Wireless debugging** on the phone.

The pairing port and the debug port are different:

- The **pairing port** is shown in **Pair device with pairing code**.
- The **debug port** is shown on the main **Wireless debugging** screen, on the **IP address & Port** line.

Pair once, then connect with the debug port:

```bash
adb pair PHONE_IP:PAIR_PORT
adb connect PHONE_IP:DEBUG_PORT
adb devices
```

`adb devices` should list the phone as `device`. The phone and the computer need to be on the same network.

USB debugging also works. On WSL, attach the phone with `usbipd` first. See [README.md](README.md).

## Build and install Sensors Showcase

The example is not at `/workspace/qtsensors/sensorsshowcase`. Use this path:

```bash
build_apk.sh /workspace/qtsensors/examples/sensors/sensorsshowcase
```

`build_apk.sh` configures the app with the Android Qt kit, builds it, and packages an APK. The first APK build may download extra Gradle plugins.

Install and launch it:

```bash
adb devices
deploy_apk.sh /workspace/qtsensors/examples/sensors/sensorsshowcase/build-android/android-build/build/outputs/apk/debug/android-build-debug.apk
```

If that APK path does not exist, use the exact path printed by `build_apk.sh`.

On the phone, open **Sensors Showcase**. The app shows views for the accelerometer, compass, gyroscope, magnetometer, and proximity sensor. Tilt or move the phone to see the values change.

![Sensors Showcase running on an Android phone](qt_sensors.gif)

Watch logs with:

```bash
adb logcat | grep -i qt
```

## What not to build with `build_apk.sh`

`/workspace/qtsensors` is the Sensors **module**, not an Android app. This command compiles the libraries, then fails because there is no APK:

```bash
./build_apk.sh /workspace/qtsensors
```

That is expected. Use the example path above when you want an app on the phone.

This path is also wrong, because it has no `CMakeLists.txt`:

```bash
./build_apk.sh /workspace/qtsensors/sensorsshowcase
```

## Common configure errors

### Qt version mismatch

If CMake reports that the requested Qt version is incompatible with 6.12.1, the clone is not on tag `v6.12.1`. Check out that tag, remove `build-android`, and configure again.

### `Could NOT find Qt6DBus`

```text
Could NOT find Qt6DBus (missing: Qt6DBus_DIR)
Failed to find optional Qt component "DBus".
```

This appears when configuring the Sensors module for Android. DBus is optional on Android. The warning can be ignored.

### `Build finished, but no APK was found`

`build_apk.sh` was pointed at the Sensors module or another non-app directory. Build `examples/sensors/sensorsshowcase` instead.

## Use Qt Sensors in your own app

Add the module to CMake:

```cmake
find_package(Qt6 REQUIRED COMPONENTS Quick Sensors)

target_link_libraries(your_target PRIVATE
    Qt6::Quick
    Qt6::Sensors
)
```

In QML:

```qml
import QtSensors

Accelerometer {
    active: true
    dataRate: 25
    onReadingChanged: {
        console.log(reading.x, reading.y, reading.z)
    }
}
```

Then build and install the app with `build_apk.sh` and `deploy_apk.sh`.

## Optional: rebuild the Sensors module from source

The image already contains Qt Sensors. Rebuild the module only if you changed the `qtsensors` sources.

Check out `v6.12.1` first, then configure and compile without `build_apk.sh`:

```bash
/opt/Qt/6.12.1/android_arm64_v8a/bin/qt-cmake \
  -S /workspace/qtsensors \
  -B /workspace/qtsensors/build-android \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DQT_HOST_PATH=/opt/Qt/6.12.1/gcc_64 \
  -DANDROID_SDK_ROOT=/opt/android-sdk \
  -DANDROID_NDK_ROOT=/opt/android-sdk/ndk/30.0.16248370

cmake --build /workspace/qtsensors/build-android --parallel
```

That produces libraries, not an APK. After a module rebuild, install the new libraries into the Qt kit before building an app against them:

```bash
cmake --install /workspace/qtsensors/build-android
```

For normal example use, skip this section and build Sensors Showcase against the preinstalled module.
