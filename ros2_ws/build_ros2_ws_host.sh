#!/usr/bin/env bash
# Build ROS 2 packages in this workspace for the host.
# romi_diff_drive is skipped because it is meant to run on the Pi.
#
#   ./build_ros2_ws_host.sh
#
# Run this inside the ROS 2 Humble environment, for example the
# ros2_gazebo_docker container:
#   cd /ros2_ws/robotics_with_romi/ros2_ws
#   ./build_ros2_ws_host.sh

set -euo pipefail

ROS2_WS="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
BUILD_DIR="${ROS2_WS}/build_host"
SKIP_PACKAGES="romi_diff_drive"
ROS_SETUP="/opt/ros/humble/setup.bash"

if [[ ! -f "${ROS_SETUP}" ]]; then
  echo "ROS 2 Humble not found at ${ROS_SETUP}" >&2
  echo "Run this script inside the ROS 2 Humble environment." >&2
  echo "From the Gazebo container:" >&2
  echo "  cd /ros2_ws/robotics_with_romi/ros2_ws" >&2
  echo "  ./build_ros2_ws_host.sh" >&2
  exit 1
fi

# ROS setup scripts reference unset variables.
set +u
# shellcheck disable=SC1090
source "${ROS_SETUP}"
set -u

mapfile -t PACKAGES < <(
  for pkg_xml in "${ROS2_WS}"/*/package.xml; do
    [[ -f "$pkg_xml" ]] || continue
    pkg_dir="$(dirname "$pkg_xml")"
    [[ -f "${pkg_dir}/CMakeLists.txt" ]] || continue
    pkg_name="$(basename "$pkg_dir")"
    skip=0
    for skip_pkg in ${SKIP_PACKAGES}; do
      if [[ "${pkg_name}" == "${skip_pkg}" ]]; then
        skip=1
        break
      fi
    done
    [[ "${skip}" -eq 0 ]] || continue
    echo "${pkg_name}"
  done | sort
)

if [[ ${#PACKAGES[@]} -eq 0 ]]; then
  echo "No host ROS 2 packages found in ${ROS2_WS}" >&2
  exit 1
fi

echo "Skipping Pi-only packages: ${SKIP_PACKAGES}"
echo "Packages: ${PACKAGES[*]}"

mkdir -p "${BUILD_DIR}"

cmake -S "${ROS2_WS}" -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DROS2_WS_SKIP_PACKAGES="${SKIP_PACKAGES}"

cmake --build "${BUILD_DIR}" -j"$(nproc)"

echo
echo "Built binaries:"
for pkg in "${PACKAGES[@]}"; do
  bin="${BUILD_DIR}/${pkg}/${pkg}"
  if [[ ! -x "$bin" ]]; then
    echo "Expected executable not found: ${bin}" >&2
    exit 1
  fi
  echo "  ${bin}"
done

echo
echo "Run a built node from this workspace:"
echo "  ${BUILD_DIR}/circle_node/circle_node"
echo "  ros2 topic echo /cmd_vel"
