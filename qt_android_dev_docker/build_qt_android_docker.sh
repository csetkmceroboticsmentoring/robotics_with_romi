#!/usr/bin/env bash
# Build the Qt 6 Android development image.
# Works on WSL or Linux.
#
#   ./build_qt_android_docker.sh
#   ./build_qt_android_docker.sh --no-cache

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

NO_CACHE=0

usage() {
  cat <<'EOF'
Usage: ./build_qt_android_docker.sh [options]

Build the Qt 6 Android development image.

Options:
  --no-cache    Rebuild without Docker layer cache
  -h, --help    Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-cache)
      NO_CACHE=1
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

if ! docker compose version >/dev/null 2>&1; then
  echo "docker compose not found. Install the Docker Compose plugin first." >&2
  exit 1
fi

if ! docker info >/dev/null 2>&1; then
  echo "Cannot talk to the Docker daemon. Start Docker and try again." >&2
  exit 1
fi

compose() {
  env UID="$(id -u)" GID="$(id -g)" USER="${USER}" \
    REPO_ROOT="$(readlink -f ..)" \
    docker compose "$@"
}

BUILD_ARGS=(build)
if [[ "$NO_CACHE" -eq 1 ]]; then
  BUILD_ARGS+=(--no-cache)
fi

echo "Building the Qt 6 Android development image..."
echo "This downloads Qt, the Android SDK/NDK, and Gradle, so the first build can take a while."
compose "${BUILD_ARGS[@]}"
echo "Built the image used by ./launch_docker_shell.sh"
