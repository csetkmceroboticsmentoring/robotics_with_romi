#!/usr/bin/env bash
# Check that the Qt 6 Android toolchain is present. Run inside the container.

set -euo pipefail

fail=0

check_cmd() {
  local name="$1"
  shift
  if "$@" >/dev/null 2>&1; then
    echo "OK   ${name}"
  else
    echo "FAIL ${name}"
    fail=1
  fi
}

echo "Qt 6 Android toolchain"
echo "----------------------"
echo "JAVA_HOME=${JAVA_HOME:-}"
echo "ANDROID_SDK_ROOT=${ANDROID_SDK_ROOT:-}"
echo "ANDROID_NDK_ROOT=${ANDROID_NDK_ROOT:-}"
echo "QT_HOST_PATH=${QT_HOST_PATH:-}"
echo "QT_ANDROID_PATH=${QT_ANDROID_PATH:-}"
echo

check_cmd "java" java -version
check_cmd "cmake" cmake --version
check_cmd "ninja" ninja --version
check_cmd "gradle" gradle --version
check_cmd "adb" adb version
check_cmd "sdkmanager" sdkmanager --version
check_cmd "host qmake" "${QT_HOST_PATH}/bin/qmake" -v
check_cmd "android qt-cmake" test -x "${QT_ANDROID_PATH}/bin/qt-cmake"
check_cmd "NDK clang" test -x "${ANDROID_NDK_ROOT}/toolchains/llvm/prebuilt/linux-x86_64/bin/clang"
check_cmd "SDK platform android-37.0" test -d "${ANDROID_SDK_ROOT}/platforms/android-37.0"
check_cmd "build-tools 37.0.0" test -d "${ANDROID_SDK_ROOT}/build-tools/37.0.0"
check_cmd "OpenSSL for Android" test -f "${ANDROID_OPENSSL_DIR}/android_openssl.cmake"

echo
echo "adb devices"
adb devices || true

if [[ "${fail}" -ne 0 ]]; then
  echo
  echo "One or more toolchain checks failed."
  exit 1
fi

echo
echo "Toolchain looks ready."
