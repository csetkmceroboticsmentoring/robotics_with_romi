#!/usr/bin/env bash
# Launch the Romi in joystick teleop mode from the Pi shell.
#
# This script starts one ROS 2 container and runs the three nodes needed
# to drive the robot with a Bluetooth game controller:
#
#   1. joy_node              reads /dev/input/js0 and publishes /joy
#   2. teleop_twist_joy      converts /joy into /cmd_vel
#   3. romi_diff_drive       sends wheel commands to the Romi over I2C
#
# The container uses the same hardware access as launch_docker_shell.sh: host networking,
# /dev/i2c-1, /dev/input, and the host i2c/input groups.
#
# Usage:
#   ./launch_teleop_joystick.sh
#   ./launch_teleop_joystick.sh /ros2_ws/romi_diff_drive
#   ROS_DOMAIN_ID=7 ./launch_teleop_joystick.sh
#   LINEAR_SCALE=0.20 ANGULAR_SCALE=2.0 ./launch_teleop_joystick.sh
#
# Stop teleop with Ctrl+C. The script then stops every node and removes
# the container.
#
# Environment variables:
#   IMAGE_NAME       Docker image. Default: ros2_arm:humble
#   ROS_DOMAIN_ID    DDS domain. Default: 42
#   WORKSPACE        Host directory mounted at /ros2_ws.
#                    Default: $HOME/robotics_with_romi
#   DRIVE_NODE       Drive-node path inside the container.
#                    Default: /ros2_ws/romi_diff_drive
#   JOY_DEV          Joystick index for /dev/input/jsN. Default: 0
#   LINEAR_SCALE     Max forward speed in m/s. Default: 0.25
#   ANGULAR_SCALE    Max turn rate in rad/s. Default: 1.5
#   JOY_DEADZONE     Stick deadzone. Default: 0.3
#
# Preconditions:
#   - The Pro Controller is connected and /dev/input/js0 exists
#   - hid_nintendo is blacklisted so hid-generic keeps the controller
#   - The Docker image includes ros-humble-joy and ros-humble-teleop-twist-joy
#   - The drive binary exists at DRIVE_NODE inside the mounted workspace

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

IMAGE_NAME="${IMAGE_NAME:-ros2_arm:humble}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
WORKSPACE="${WORKSPACE:-$HOME/robotics_with_romi}"
DRIVE_NODE="${1:-${DRIVE_NODE:-/ros2_ws/romi_diff_drive}}"
JOY_DEV="${JOY_DEV:-0}"
LINEAR_SCALE="${LINEAR_SCALE:-0.25}"
ANGULAR_SCALE="${ANGULAR_SCALE:-1.5}"
JOY_DEADZONE="${JOY_DEADZONE:-0.3}"

usage() {
  cat <<'EOF'
Usage: ./launch_teleop_joystick.sh [drive-node-path]

Start the ROS 2 container and launch joystick teleop for the Romi.

  drive-node-path    Optional path to romi_diff_drive inside the container.
                     Default: /ros2_ws/romi_diff_drive

The script starts joy_node, teleop_twist_joy, and romi_diff_drive in one
container. Press Ctrl+C to stop all three nodes.
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found. Install Docker Engine first." >&2
  exit 1
fi

JOY_DEVICE="/dev/input/js${JOY_DEV}"
if [[ ! -e "${JOY_DEVICE}" ]]; then
  echo "Joystick not found: ${JOY_DEVICE}" >&2
  echo "Connect the controller and confirm it appears as ${JOY_DEVICE}." >&2
  exit 1
fi

if [[ ! -e /dev/i2c-1 ]]; then
  echo "/dev/i2c-1 not found. Enable I2C on the Pi before launching teleop." >&2
  exit 1
fi

# /ros2_ws in the container is WORKSPACE on the Pi. Check the binary there.
if [[ "${DRIVE_NODE}" == /ros2_ws/* ]]; then
  HOST_DRIVE_NODE="${WORKSPACE}/${DRIVE_NODE#/ros2_ws/}"
  if [[ ! -x "${HOST_DRIVE_NODE}" ]]; then
    echo "Drive node not found or not executable: ${HOST_DRIVE_NODE}" >&2
    echo "Container path ${DRIVE_NODE} maps to that file." >&2
    exit 1
  fi
fi

DOCKER_ARGS=(
  -it --rm
  --network host
  --privileged
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
  -e "DRIVE_NODE=${DRIVE_NODE}"
  -e "JOY_DEV=${JOY_DEV}"
  -e "LINEAR_SCALE=${LINEAR_SCALE}"
  -e "ANGULAR_SCALE=${ANGULAR_SCALE}"
  -e "JOY_DEADZONE=${JOY_DEADZONE}"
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

DOCKER_ARGS+=(--device /dev/i2c-1)
add_host_group i2c

if [[ -e /dev/gpiomem ]]; then
  DOCKER_ARGS+=(--device /dev/gpiomem)
fi

DOCKER_ARGS+=(-v /dev/input:/dev/input)
add_host_group input

# This script runs inside the container after the image entrypoint has
# sourced ROS 2. It starts the three teleop nodes, waits until one exits,
# then stops the rest so a joystick disconnect or drive-node crash does
# not leave the robot running.
read -r -d '' CONTAINER_SCRIPT <<'EOF' || true
set -euo pipefail

pids=()

cleanup() {
  local pid
  for pid in "${pids[@]+"${pids[@]}"}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      kill "${pid}" 2>/dev/null || true
    fi
  done
  wait || true
}

trap cleanup EXIT INT TERM

echo "Starting joy_node on /dev/input/js${JOY_DEV}"
ros2 run joy joy_node --ros-args \
  -p device_id:="${JOY_DEV}" \
  -p deadzone:="${JOY_DEADZONE}" \
  -p autorepeat_rate:=20.0 &
pids+=("$!")

echo "Starting teleop_twist_joy"
# require_enable_button is false because the Pro Controller button map
# does not match the default PS3 teleop config.
# axis 1 is left-stick vertical, axis 0 is left-stick horizontal.
ros2 run teleop_twist_joy teleop_node --ros-args \
  -p require_enable_button:=false \
  -p axis_linear.x:=1 \
  -p axis_angular.yaw:=0 \
  -p scale_linear.x:="${LINEAR_SCALE}" \
  -p scale_angular.yaw:="${ANGULAR_SCALE}" &
pids+=("$!")

echo "Starting ${DRIVE_NODE}"
"${DRIVE_NODE}" &
pids+=("$!")

echo "Teleop is running. Move the left stick to drive. Press Ctrl+C to stop."

# Exit when any node stops, then the EXIT trap shuts down the others.
wait -n
exit_code=$?
echo "A teleop node exited with status ${exit_code}. Stopping the rest."
exit "${exit_code}"
EOF

echo "Starting teleop in ${IMAGE_NAME} with ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "Drive node: ${DRIVE_NODE}"
echo "Joystick:   ${JOY_DEVICE}"
exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_NAME" bash -c "${CONTAINER_SCRIPT}"
