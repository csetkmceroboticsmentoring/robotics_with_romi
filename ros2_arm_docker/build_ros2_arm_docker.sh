#!/usr/bin/env bash
# Build the ROS 2 Humble ARM64 image for Raspberry Pi.
# Works on WSL or Linux x86_64 (cross-build with QEMU) and on the Pi itself.
#
#   ./build_ros2_arm_docker.sh
#   ./build_ros2_arm_docker.sh --no-cache
#   ./build_ros2_arm_docker.sh --save
#   ./build_ros2_arm_docker.sh --no-cache --save

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

IMAGE_NAME="${IMAGE_NAME:-ros2_arm:humble}"
PLATFORM="linux/arm64"
SAVE_IMAGE=0
NO_CACHE=0
ARCHIVE_NAME="ros2_arm_humble_arm64.tar.gz"

usage() {
  cat <<'EOF'
Usage: ./build_ros2_arm_docker.sh [options]

Build the Raspberry Pi ARM64 ROS 2 image.

Options:
  --no-cache    Rebuild without Docker layer cache
  --save        After building, write ros2_arm_humble_arm64.tar.gz for transfer to the Pi
  -h, --help    Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-cache)
      NO_CACHE=1
      shift
      ;;
    --save)
      SAVE_IMAGE=1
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

if ! docker buildx version >/dev/null 2>&1; then
  echo "docker buildx not found. Install the Docker Buildx plugin first." >&2
  exit 1
fi

if ! docker info >/dev/null 2>&1; then
  echo "Cannot talk to the Docker daemon. Start Docker and try again." >&2
  exit 1
fi

HOST_ARCH="$(uname -m)"
if [[ "$HOST_ARCH" != "aarch64" && "$HOST_ARCH" != "arm64" ]]; then
  if ! docker buildx inspect --bootstrap 2>/dev/null | grep -q 'linux/arm64'; then
    echo "This host is ${HOST_ARCH}, and Docker cannot build linux/arm64 yet." >&2
    echo "Install QEMU user-mode emulation, then retry:" >&2
    echo "  docker run --privileged --rm tonistiigi/binfmt --install arm64" >&2
    exit 1
  fi
  echo "Host is ${HOST_ARCH}; building ${PLATFORM} with QEMU emulation."
else
  echo "Host is ${HOST_ARCH}; building native ${PLATFORM} image."
fi

BUILD_ARGS=(
  --platform "$PLATFORM"
  -t "$IMAGE_NAME"
  --load
  --build-arg "USERNAME=${USER:-ros2_user}"
  --build-arg "USER_UID=$(id -u)"
  --build-arg "USER_GID=$(id -g)"
)

if [[ "$NO_CACHE" -eq 1 ]]; then
  BUILD_ARGS+=(--no-cache)
fi

echo "Building ${IMAGE_NAME} for ${PLATFORM}..."
docker buildx build "${BUILD_ARGS[@]}" .

IMAGE_ARCH="$(docker image inspect "$IMAGE_NAME" --format '{{.Os}}/{{.Architecture}}')"
if [[ "$IMAGE_ARCH" != "linux/arm64" ]]; then
  echo "Build finished, but image architecture is ${IMAGE_ARCH}, expected linux/arm64." >&2
  exit 1
fi

echo "Built ${IMAGE_NAME} (${IMAGE_ARCH})"

if [[ "$SAVE_IMAGE" -eq 1 ]]; then
  echo "Saving ${IMAGE_NAME} to ${ARCHIVE_NAME}..."
  docker save "$IMAGE_NAME" | gzip > "$ARCHIVE_NAME"
  echo "Saved $(du -h "$ARCHIVE_NAME" | cut -f1) archive: $(pwd)/${ARCHIVE_NAME}"
  echo "Copy it to the Pi, then run:"
  echo "  gunzip -c ${ARCHIVE_NAME} | docker load"
fi
