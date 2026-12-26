#!/usr/bin/env bash
set -euo pipefail

export ANDROID_SDK_ROOT="${ANDROID_SDK_ROOT:-/opt/android-sdk}"
export ANDROID_HOME="${ANDROID_HOME:-$ANDROID_SDK_ROOT}"
export ANDROID_NDK_VERSION="${ANDROID_NDK_VERSION:-30.0.16248370}"
export ANDROID_NDK_ROOT="${ANDROID_NDK_ROOT:-$ANDROID_SDK_ROOT/ndk/$ANDROID_NDK_VERSION}"
export ANDROID_NDK_HOME="${ANDROID_NDK_HOME:-$ANDROID_NDK_ROOT}"
export JAVA_HOME="${JAVA_HOME:-/usr/lib/jvm/java-21-openjdk-amd64}"
export QT_VERSION="${QT_VERSION:-6.12.1}"
export QT_HOST_PATH="${QT_HOST_PATH:-/opt/Qt/${QT_VERSION}/gcc_64}"
export QT_ANDROID_PATH="${QT_ANDROID_PATH:-/opt/Qt/${QT_VERSION}/android_arm64_v8a}"
export ANDROID_OPENSSL_DIR="${ANDROID_OPENSSL_DIR:-/opt/android_openssl}"
export GRADLE_USER_HOME="${GRADLE_USER_HOME:-$HOME/.gradle}"

# Reuse host ADB keys when the launch script mounted them.
if [[ -d "${HOME}/.host-android" ]]; then
  mkdir -p "${HOME}/.android"
  if [[ -f "${HOME}/.host-android/adbkey" && ! -f "${HOME}/.android/adbkey" ]]; then
    cp "${HOME}/.host-android/adbkey" "${HOME}/.android/adbkey"
    cp "${HOME}/.host-android/adbkey.pub" "${HOME}/.android/adbkey.pub" 2>/dev/null || true
  fi
fi

mkdir -p "${GRADLE_USER_HOME}" "${HOME}/.android"

exec "$@"
