#!/usr/bin/env bash
# Launch a ROS 2 node binary inside the Raspberry Pi container.
#
#   ./launch_node.sh /ros2_ws/romi_diff_drive
#   ./launch_node.sh /ros2_ws/romi_diff_drive --ros-args -p i2c_address:=20
#   ROS_DOMAIN_ID=7 ./launch_node.sh /ros2_ws/romi_diff_drive

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

IMAGE_NAME="${IMAGE_NAME:-ros2_arm:humble}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
WORKSPACE="${WORKSPACE:-$HOME/robotics_with_romi}"

usage() {
  cat <<'EOF'
Usage: ./launch_node.sh <node-path> [node-args...]

Start the ROS 2 container and run the given node binary.

  node-path    Path to the executable inside the container, for example
               /ros2_ws/romi_diff_drive
  node-args    Optional arguments passed through to the node
EOF
}

if [[ $# -ge 1 && ( "$1" == "-h" || "$1" == "--help" ) ]]; then
  usage
  exit 0
fi

if [[ $# -lt 1 ]]; then
  usage
  exit 1
fi

NODE_PATH="$1"
shift

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found. Install Docker Engine first." >&2
  exit 1
fi

# If the node lives under the mounted workspace, confirm the host file exists.
if [[ "${NODE_PATH}" == /ros2_ws/* ]]; then
  HOST_NODE="${WORKSPACE}/${NODE_PATH#/ros2_ws/}"
  if [[ ! -e "${HOST_NODE}" ]]; then
    echo "Node not found on host: ${HOST_NODE}" >&2
    echo "Container path ${NODE_PATH} maps to that file." >&2
    exit 1
  fi
  if [[ ! -x "${HOST_NODE}" ]]; then
    echo "Node is not executable: ${HOST_NODE}" >&2
    exit 1
  fi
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

echo "Starting ${NODE_PATH} in ${IMAGE_NAME} with ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_NAME" "${NODE_PATH}" "$@"
