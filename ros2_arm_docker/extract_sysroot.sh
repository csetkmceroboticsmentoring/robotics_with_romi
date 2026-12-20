#!/usr/bin/env bash
# Extract the ARM64 ROS 2 image filesystem for use as a cross-compile sysroot.
#
#   ./extract_sysroot.sh
#   SYSROOT_DIR=/other/path ./extract_sysroot.sh
#   ./extract_sysroot.sh --force

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

IMAGE_NAME="${IMAGE_NAME:-ros2_arm:humble}"
ARCHIVE_NAME="${ARCHIVE_NAME:-ros2_arm_humble_arm64.tar.gz}"
SYSROOT_DIR="${SYSROOT_DIR:-$HOME/sysroot_ros2}"
PLATFORM="linux/arm64"
FORCE=0
CONTAINER_ID=""

usage() {
  cat <<'EOF'
Usage: ./extract_sysroot.sh [options]

Extract ros2_arm:humble into a sysroot for WSL or Linux cross-compilation.

Options:
  --force       Replace an existing sysroot directory
  -h, --help    Show this help

Environment:
  SYSROOT_DIR   Destination directory (default: $HOME/sysroot_ros2)
  IMAGE_NAME    Docker image to extract (default: ros2_arm:humble)
EOF
}

cleanup() {
  if [[ -n "$CONTAINER_ID" ]]; then
    docker rm -f "$CONTAINER_ID" >/dev/null 2>&1 || true
  fi
}

trap cleanup EXIT

while [[ $# -gt 0 ]]; do
  case "$1" in
    --force)
      FORCE=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found. Install Docker Engine first." >&2
  exit 1
fi

if ! docker info >/dev/null 2>&1; then
  echo "Cannot talk to the Docker daemon. Start Docker and try again." >&2
  exit 1
fi

if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
  if [[ -f "$ARCHIVE_NAME" ]]; then
    echo "Image ${IMAGE_NAME} not found; loading ${ARCHIVE_NAME}..."
    gunzip -c "$ARCHIVE_NAME" | docker load
  else
    echo "Image ${IMAGE_NAME} not found, and ${ARCHIVE_NAME} is missing." >&2
    echo "Build or load the ARM image first." >&2
    exit 1
  fi
fi

IMAGE_ARCH="$(docker image inspect "$IMAGE_NAME" --format '{{.Os}}/{{.Architecture}}')"
if [[ "$IMAGE_ARCH" != "linux/arm64" ]]; then
  echo "Image ${IMAGE_NAME} is ${IMAGE_ARCH}, expected linux/arm64." >&2
  exit 1
fi

if [[ -e "$SYSROOT_DIR" ]]; then
  if [[ "$FORCE" -ne 1 ]]; then
    echo "Sysroot already exists: ${SYSROOT_DIR}" >&2
    echo "Re-run with --force to replace it." >&2
    exit 1
  fi
  echo "Removing existing sysroot: ${SYSROOT_DIR}"
  rm -rf "$SYSROOT_DIR"
fi

mkdir -p "$SYSROOT_DIR"

echo "Creating temporary container from ${IMAGE_NAME}..."
CONTAINER_ID="$(docker create --platform "$PLATFORM" "$IMAGE_NAME")"

echo "Extracting sysroot to ${SYSROOT_DIR}..."
docker export "$CONTAINER_ID" | tar -x -C "$SYSROOT_DIR"

echo "Rewriting absolute symlinks into the sysroot..."
python3 - "$SYSROOT_DIR" <<'PY'
import os
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
rewritten = 0

for dirpath, dirnames, filenames in os.walk(root):
    for name in dirnames + filenames:
        path = Path(dirpath) / name
        if not path.is_symlink():
            continue
        target = Path(os.readlink(path))
        if not target.is_absolute():
            continue
        new_target = root / target.relative_to("/")
        path.unlink()
        path.symlink_to(os.path.relpath(new_target, path.parent))
        rewritten += 1

print(f"Rewrote {rewritten} absolute symlinks")
PY

QT_LIB="${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu/libQt6Core.so.6"
ROS_SETUP="${SYSROOT_DIR}/opt/ros/humble/setup.bash"

if [[ ! -e "$ROS_SETUP" ]]; then
  echo "Extracted sysroot is missing ${ROS_SETUP}" >&2
  exit 1
fi

if [[ -e "$QT_LIB" ]]; then
  echo "Qt library: $(file -L "$QT_LIB")"
fi

echo "Sysroot ready: ${SYSROOT_DIR}"
echo "ROS setup: ${ROS_SETUP}"
