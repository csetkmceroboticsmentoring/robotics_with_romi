#!/usr/bin/env bash
# Configure, build, and package a Qt 6 Android app.
# Run inside the container:
#   build_apk.sh /workspace/qt_android_dev_docker/sample_hello_qt
#   build_apk.sh /workspace/my_app /workspace/my_app/build-android Release

set -euo pipefail

SOURCE_DIR="${1:-}"
BUILD_DIR="${2:-}"
BUILD_TYPE="${3:-Debug}"

usage() {
  cat <<'EOF'
Usage: build_apk.sh <source_dir> [build_dir] [Debug|Release|RelWithDebInfo]

Configure a Qt 6 CMake project for Android arm64-v8a and build an APK.
The default build directory is <source_dir>/build-android.
EOF
}

if [[ -z "${SOURCE_DIR}" || "${SOURCE_DIR}" == "-h" || "${SOURCE_DIR}" == "--help" ]]; then
  usage
  exit 0
fi

SOURCE_DIR="$(readlink -f "${SOURCE_DIR}")"
if [[ ! -f "${SOURCE_DIR}/CMakeLists.txt" ]]; then
  echo "No CMakeLists.txt in ${SOURCE_DIR}" >&2
  exit 1
fi

if [[ -z "${BUILD_DIR}" ]]; then
  BUILD_DIR="${SOURCE_DIR}/build-android"
fi
mkdir -p "${BUILD_DIR}"
BUILD_DIR="$(readlink -f "${BUILD_DIR}")"

QT_ANDROID_PATH="${QT_ANDROID_PATH:-/opt/Qt/6.12.1/android_arm64_v8a}"
QT_HOST_PATH="${QT_HOST_PATH:-/opt/Qt/6.12.1/gcc_64}"
ANDROID_SDK_ROOT="${ANDROID_SDK_ROOT:-/opt/android-sdk}"
ANDROID_NDK_ROOT="${ANDROID_NDK_ROOT:-/opt/android-sdk/ndk/30.0.16248370}"

echo "Configuring ${SOURCE_DIR}"
"${QT_ANDROID_PATH}/bin/qt-cmake" \
  -S "${SOURCE_DIR}" \
  -B "${BUILD_DIR}" \
  -G Ninja \
  -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
  -DQT_HOST_PATH="${QT_HOST_PATH}" \
  -DANDROID_SDK_ROOT="${ANDROID_SDK_ROOT}" \
  -DANDROID_NDK_ROOT="${ANDROID_NDK_ROOT}" \
  -DQT_ANDROID_ABIS="arm64-v8a"

echo "Building native libraries"
cmake --build "${BUILD_DIR}" --parallel

echo "Packaging APK"
cmake --build "${BUILD_DIR}" --parallel --target apk

APK_PATH="$(find "${BUILD_DIR}" -type f -name '*.apk' | head -n 1 || true)"
if [[ -z "${APK_PATH}" ]]; then
  echo "Build finished, but no APK was found under ${BUILD_DIR}" >&2
  exit 1
fi

echo "APK: ${APK_PATH}"
