# Qt 6 Android Docker

This folder builds a Docker image for developing Qt 6 apps and installing them on an Android phone. Use it on WSL or Linux so the host does not need a local Qt, JDK, Android SDK, or NDK install.

For why this repository uses Qt on the phone, see [WHY_QT_ON_ANDROID.md](WHY_QT_ON_ANDROID.md).

The image is based on Ubuntu 24.04 and matches the Qt 6.12 Android requirements:

| Tool | Version |
|---|---|
| Qt | 6.12.1 LTS, Linux host + Android `arm64-v8a` |
| JDK | OpenJDK 21 |
| Android SDK | platform `android-37.0`, build-tools `37.0.0`, platform-tools |
| Android NDK | `30.0.16248370` (r30) |
| Gradle | 9.5.1 |
| CMake / Ninja | Ubuntu 24.04 packages |

Most current phones use `arm64-v8a`. The image also includes Qt modules that are useful on a phone: Quick/QML, Multimedia, Serial Port, WebSockets, Bluetooth, Sensors, Positioning, Charts, Virtual Keyboard, Quick 3D, and the supporting modules listed in the `Dockerfile`.

OpenSSL for Android is installed from [KDAB/android_openssl](https://github.com/KDAB/android_openssl) so Qt Network can package TLS libraries into an APK.

## Layout

```text
qt_android_dev_docker/
  Dockerfile                      Qt 6.12 Android image
  docker-compose.yml              Container, mounts, and runtime environment
  docker-compose.usb.yml          Extra USB mount when /dev/bus/usb exists
  docker_entrypoint.sh            Set SDK, NDK, Qt, and ADB paths
  build_qt_android_docker.sh      Build the image
  launch_docker_shell.sh          Start the container and open a shell
  build_apk.sh                    Configure a CMake project and produce an APK
  deploy_apk.sh                   Install an APK on a connected phone
  verify_setup.sh                 Check the toolchain inside the container
  sample_hello_qt/                Minimal Qt Quick app used to test the image
  README.md                       This file
  WHY_QT_ON_ANDROID.md            Why this repository uses Qt on an Android phone
  QT_SENSORS_EXAMPLE.md           Build and install the Qt Sensors Showcase example
```

## Prerequisites

On WSL or Linux:

```bash
docker --version
docker compose version
```

The first image build downloads Qt, the Android SDK/NDK, and Gradle. Allow several gigabytes of disk space and a working network connection.

## Build the image

```bash
cd qt_android_dev_docker
./build_qt_android_docker.sh
```

The script passes your host username, UID, and GID into the image so files created in the container match the host user.

Rebuild after changing the `Dockerfile`:

```bash
./build_qt_android_docker.sh
./build_qt_android_docker.sh --no-cache
```

## Open a development shell

```bash
cd qt_android_dev_docker
./launch_docker_shell.sh
```

The repository root is mounted at `/workspace`. Inside the container:

```bash
verify_setup.sh
```

## Connect an Android phone

Enable **Developer options** and **USB debugging** or **Wireless debugging** on the phone.

### Wireless debugging (simplest on WSL)

On the phone, open Wireless debugging and note the pairing address and pairing code. Then, inside the container:

```bash
adb pair PHONE_IP:PAIR_PORT
adb connect PHONE_IP:DEBUG_PORT
adb devices
```

The phone and the computer need to be on the same network. Compose uses host networking so `adb` can reach the phone.

### USB debugging

On native Linux, plug the phone in and accept the debugging prompt. `./launch_docker_shell.sh` mounts `/dev/bus/usb` when that directory exists.

On WSL, USB devices stay on Windows until they are attached to the distro. In an elevated Windows PowerShell:

```powershell
usbipd list
usbipd bind --busid <BUSID>
usbipd attach --wsl --busid <BUSID>
```

Then start a new container shell so the USB mount is present:

```bash
./launch_docker_shell.sh
adb devices
```

Accept the RSA fingerprint prompt on the phone. `adb devices` should show the device as `device`.

## Build and install the sample app

Inside the container:

```bash
build_apk.sh /workspace/qt_android_dev_docker/sample_hello_qt
deploy_apk.sh /workspace/qt_android_dev_docker/sample_hello_qt/build-android/*.apk \
  org.qtproject.example.hello_qt_android
```

If the APK path contains more than one file, pass the exact APK printed by `build_apk.sh`.

The first APK build may download extra Gradle plugins. Later builds reuse the Gradle cache volume.

To build the official Qt Sensors Showcase example instead, follow [QT_SENSORS_EXAMPLE.md](QT_SENSORS_EXAMPLE.md).

## Build your own app

Create a Qt 6 CMake project that uses `qt_add_executable`. From the container:

```bash
build_apk.sh /workspace/path/to/your_app
deploy_apk.sh /workspace/path/to/your_app/build-android/<apk-file>.apk
```

The equivalent manual commands are:

```bash
/opt/Qt/6.12.1/android_arm64_v8a/bin/qt-cmake \
  -S /workspace/path/to/your_app \
  -B /workspace/path/to/your_app/build-android \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DQT_HOST_PATH=/opt/Qt/6.12.1/gcc_64 \
  -DANDROID_SDK_ROOT=/opt/android-sdk \
  -DANDROID_NDK_ROOT=/opt/android-sdk/ndk/30.0.16248370

cmake --build /workspace/path/to/your_app/build-android --parallel
cmake --build /workspace/path/to/your_app/build-android --target apk
adb install -r /workspace/path/to/your_app/build-android/<apk-file>.apk
```

Useful environment variables inside the container:

| Variable | Value |
|---|---|
| `QT_HOST_PATH` | `/opt/Qt/6.12.1/gcc_64` |
| `QT_ANDROID_PATH` | `/opt/Qt/6.12.1/android_arm64_v8a` |
| `ANDROID_SDK_ROOT` | `/opt/android-sdk` |
| `ANDROID_NDK_ROOT` | `/opt/android-sdk/ndk/30.0.16248370` |
| `JAVA_HOME` | `/usr/lib/jvm/java-21-openjdk-amd64` |
| `ANDROID_OPENSSL_DIR` | `/opt/android_openssl` |

To package OpenSSL with a CMake app:

```cmake
if (ANDROID)
    include(${ANDROID_OPENSSL_DIR}/android_openssl.cmake)
    add_android_openssl_libraries(your_target_name)
endif()
```

Watch phone logs with:

```bash
adb logcat | grep -i qt
```

## Add more Qt modules or ABIs

Edit `QT_MODULES` in the `Dockerfile`, then rebuild. List modules with:

```bash
aqt list-qt all_os android --modules 6.12.1 android_arm64_v8a
```

To target 32-bit ARM or an emulator ABI, install the matching Qt kit with `aqt` and pass `QT_ANDROID_ABIS` to CMake. Phones used for this project are expected to be `arm64-v8a`.
