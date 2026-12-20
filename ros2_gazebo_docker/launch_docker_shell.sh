#!/usr/bin/env bash
# Start the ROS 2 Humble + Gazebo Fortress container and open a shell.
# Run this from Ubuntu in WSL or Linux:  ./launch_docker_shell.sh

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found. Install Docker Engine in this WSL distro first." >&2
  exit 1
fi

# docker-compose.yml bind-mounts this file; create it when WSLg did not.
if [[ ! -e "${HOME}/.Xauthority" ]]; then
  touch "${HOME}/.Xauthority"
fi

# WSLg usually publishes the display on :0.
if [[ -z "${DISPLAY:-}" && -d /tmp/.X11-unix ]]; then
  export DISPLAY=:0
fi

if command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

# UID is a readonly shell variable, so pass it through env.
compose() {
  env UID="$(id -u)" GID="$(id -g)" docker compose "$@"
}

compose up -d

if docker ps --format '{{.Names}}' | grep -qx 'ros2_gazebo_container'; then
  compose exec ros2_gazebo bash
else
  echo "Container exited after start; opening a one-off shell." >&2
  compose run --rm ros2_gazebo bash
fi
