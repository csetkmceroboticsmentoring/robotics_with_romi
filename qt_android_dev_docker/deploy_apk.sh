#!/usr/bin/env bash
# Install an APK on a connected Android phone and optionally launch it.
# Run inside the container:
#   deploy_apk.sh path/to/app.apk
#   deploy_apk.sh path/to/app.apk org.qtproject.example.hello_qt_android

set -euo pipefail

APK_PATH="${1:-}"
PACKAGE_NAME="${2:-}"

usage() {
  cat <<'EOF'
Usage: deploy_apk.sh <apk_path> [package_name]

Install the APK with adb. If package_name is given, launch that package.
List devices first with: adb devices
EOF
}

if [[ -z "${APK_PATH}" || "${APK_PATH}" == "-h" || "${APK_PATH}" == "--help" ]]; then
  usage
  exit 0
fi

if [[ ! -f "${APK_PATH}" ]]; then
  echo "APK not found: ${APK_PATH}" >&2
  exit 1
fi

echo "Connected devices:"
adb devices

if ! adb get-state >/dev/null 2>&1; then
  echo "No authorized Android device found. Enable USB or wireless debugging, then retry." >&2
  exit 1
fi

adb install -r "${APK_PATH}"

if [[ -n "${PACKAGE_NAME}" ]]; then
  adb shell monkey -p "${PACKAGE_NAME}" -c android.intent.category.LAUNCHER 1
fi
