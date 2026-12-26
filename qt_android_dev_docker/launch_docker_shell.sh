#!/usr/bin/env bash
# Start the Qt 6 Android container and open a shell.
# Run this from Ubuntu in WSL or Linux:  ./launch_docker_shell.sh

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found. Install Docker Engine in this WSL distro first." >&2
  exit 1
fi

if ! docker info >/dev/null 2>&1; then
  echo "Cannot talk to the Docker daemon. Start Docker and try again." >&2
  exit 1
fi

mkdir -p "${HOME}/.android"

COMPOSE_FILES=(-f docker-compose.yml)
if [[ -d /dev/bus/usb ]]; then
  COMPOSE_FILES+=(-f docker-compose.usb.yml)
fi

compose() {
  env UID="$(id -u)" GID="$(id -g)" USER="${USER}" \
    REPO_ROOT="$(readlink -f ..)" \
    docker compose "${COMPOSE_FILES[@]}" "$@"
}

compose up -d

if docker ps --format '{{.Names}}' | grep -qx 'qt_android_dev_container'; then
  compose exec qt_android bash
else
  echo "Container exited after start; opening a one-off shell." >&2
  compose run --rm qt_android bash
fi
