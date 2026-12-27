#!/usr/bin/env bash
# Launch the Romi in keyboard teleop mode from the Pi shell.
#
# This script starts one ROS 2 container and runs the nodes needed
# to drive the robot with the keyboard:
#
#   1. teleop_twist_keyboard  reads keys and publishes /cmd_vel_teleop
#   2. cmd_vel hold           republishes the last Twist on /cmd_vel
#   3. romi_diff_drive        sends wheel commands to the Romi over I2C
#
# teleop_twist_keyboard publishes only when a key is pressed. romi_diff_drive
# stops the wheels if /cmd_vel is older than 0.5 s, so this script republishes
# the last command at 10 Hz. Tap a move key to start, then tap k or space to stop.
#
# The container uses the same hardware access as launch_docker_shell.sh: host
# networking, /dev/i2c-1, and the host i2c group. Keyboard teleop needs an
# interactive terminal so the container can read keypresses.
#
# Usage:
#   ./launch_teleop_keyboard.sh
#   ./launch_teleop_keyboard.sh /ros2_ws/romi_diff_drive
#   ROS_DOMAIN_ID=7 ./launch_teleop_keyboard.sh
#   LINEAR_SCALE=0.20 ANGULAR_SCALE=2.0 ./launch_teleop_keyboard.sh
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
#   LINEAR_SCALE     Starting forward speed in m/s. Default: 0.25
#   ANGULAR_SCALE    Starting turn rate in rad/s. Default: 1.5
#
# Preconditions:
#   - The Docker image includes ros-humble-teleop-twist-keyboard
#   - The drive binary exists at DRIVE_NODE inside the mounted workspace
#   - This script is run from an interactive terminal

set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

IMAGE_NAME="${IMAGE_NAME:-ros2_arm:humble}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
WORKSPACE="${WORKSPACE:-$HOME/robotics_with_romi}"
DRIVE_NODE="${1:-${DRIVE_NODE:-/ros2_ws/romi_diff_drive}}"
LINEAR_SCALE="${LINEAR_SCALE:-0.25}"
ANGULAR_SCALE="${ANGULAR_SCALE:-1.5}"

usage() {
  cat <<'EOF'
Usage: ./launch_teleop_keyboard.sh [drive-node-path]

Start the ROS 2 container and launch keyboard teleop for the Romi.

  drive-node-path    Optional path to romi_diff_drive inside the container.
                     Default: /ros2_ws/romi_diff_drive

The script starts teleop_twist_keyboard, a /cmd_vel republisher, and
romi_diff_drive in one container. Press Ctrl+C to stop all three nodes.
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

if [[ ! -t 0 || ! -t 1 ]]; then
  echo "Keyboard teleop needs an interactive terminal." >&2
  echo "Run ./launch_teleop_keyboard.sh from a Pi shell, not from a pipe or cron." >&2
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
  -e "LINEAR_SCALE=${LINEAR_SCALE}"
  -e "ANGULAR_SCALE=${ANGULAR_SCALE}"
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

# This script runs inside the container after the image entrypoint has
# sourced ROS 2. The keyboard node stays in the foreground so it can read
# stdin. A hold node republishes the last Twist so the drive-node timeout
# does not stop the robot between keypresses.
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

if ! ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1; then
  echo "ros-humble-teleop-twist-keyboard is not installed in this image." >&2
  exit 1
fi

echo "Starting ${DRIVE_NODE}"
"${DRIVE_NODE}" &
pids+=("$!")
drive_pid="${pids[-1]}"

echo "Starting /cmd_vel hold publisher"
python3 - <<'PY' &
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelHold(Node):
    def __init__(self):
        super().__init__("cmd_vel_hold")
        self.last = Twist()
        self.create_subscription(Twist, "cmd_vel_teleop", self.on_cmd, 10)
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_timer(0.1, self.publish_last)

    def on_cmd(self, msg):
        self.last = msg
        self.pub.publish(msg)

    def publish_last(self):
        self.pub.publish(self.last)


def main():
    rclpy.init()
    node = CmdVelHold()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = Twist()
        node.pub.publish(stop)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
PY
pids+=("$!")
hold_pid="${pids[-1]}"

sleep 0.4
if ! kill -0 "${drive_pid}" 2>/dev/null; then
  echo "Drive node failed to start." >&2
  exit 1
fi
if ! kill -0 "${hold_pid}" 2>/dev/null; then
  echo "The /cmd_vel hold publisher failed to start." >&2
  exit 1
fi

echo "Starting teleop_twist_keyboard"
echo "Tap i to drive forward, j/l to turn, k or space to stop. Ctrl+C quits."
# Keep this node in the foreground so it can read the terminal.
# Remap its output so the hold node can republish on /cmd_vel.
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:="${LINEAR_SCALE}" \
  -p turn:="${ANGULAR_SCALE}" \
  -r cmd_vel:=cmd_vel_teleop
EOF

echo "Starting keyboard teleop in ${IMAGE_NAME} with ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "Drive node: ${DRIVE_NODE}"
exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_NAME" bash -c "${CONTAINER_SCRIPT}"
