#!/usr/bin/env bash
# Start the Raspberry Pi ROS 2 container.
# Override the DDS domain with: ROS_DOMAIN_ID=7 ./launch_docker_shell.sh

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

IMAGE_NAME="${IMAGE_NAME:-ros2_arm:humble}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
WORKSPACE="${WORKSPACE:-$HOME/robotics_with_romi}"

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found. Install Docker Engine first." >&2
  exit 1
fi

DOCKER_ARGS=(
  -it --rm
  --network host
  --privileged
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
  -v "${WORKSPACE}:/ros2_ws"
)

add_host_group() {
  local group_name="$1"
  local group_id
  group_id="$(getent group "${group_name}" | cut -d: -f3 || true)"
  if [[ -n "${group_id}" ]]; then
    DOCKER_ARGS+=(--group-add "${group_id}")
  fi
}

if [[ -e /dev/i2c-1 ]]; then
  DOCKER_ARGS+=(--device /dev/i2c-1)
  add_host_group i2c
fi

if [[ -e /dev/gpiomem ]]; then
  DOCKER_ARGS+=(--device /dev/gpiomem)
fi

if [[ -d /dev/input ]]; then
  DOCKER_ARGS+=(-v /dev/input:/dev/input)
  add_host_group input
fi

echo "Starting ${IMAGE_NAME} with ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_NAME"
