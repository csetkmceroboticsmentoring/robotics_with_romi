#!/usr/bin/env bash
# Cross-compile every ROS 2 package in this workspace for Raspberry Pi.
#
#   ./cross_compile_ros2_ws.sh

set -euo pipefail

ROS2_WS="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
BUILD_DIR="${ROS2_WS}/build_pi"
SYSROOT_DIR="${SYSROOT_DIR:-$HOME/sysroot_ros2}"
TOOLCHAIN_FILE="${ROS2_WS}/aarch64-ros2-humble.cmake"
ROS_PREFIX="${SYSROOT_DIR}/opt/ros/humble"

if [[ ! -f "${ROS_PREFIX}/setup.bash" ]]; then
  echo "Sysroot ROS 2 Humble not found at ${ROS_PREFIX}" >&2
  echo "Run ros2_arm_docker/extract_sysroot.sh first." >&2
  exit 1
fi

if ! command -v aarch64-linux-gnu-g++ >/dev/null 2>&1; then
  echo "aarch64-linux-gnu-g++ not found. Install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu." >&2
  exit 1
fi

mapfile -t PACKAGES < <(
  for pkg_xml in "${ROS2_WS}"/*/package.xml; do
    [[ -f "$pkg_xml" ]] || continue
    pkg_dir="$(dirname "$pkg_xml")"
    [[ -f "${pkg_dir}/CMakeLists.txt" ]] || continue
    basename "$pkg_dir"
  done | sort
)

if [[ ${#PACKAGES[@]} -eq 0 ]]; then
  echo "No ROS 2 packages found in ${ROS2_WS}" >&2
  exit 1
fi

echo "Packages: ${PACKAGES[*]}"

# ament_cmake Python modules are pure Python; host Python can run them.
export PYTHONPATH="${SYSROOT_DIR}/usr/lib/python3/dist-packages:${ROS_PREFIX}/lib/python3.10/site-packages:${ROS_PREFIX}/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
export AMENT_PREFIX_PATH="${ROS_PREFIX}${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export CMAKE_PREFIX_PATH="${ROS_PREFIX}${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"

rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"

cmake -S "${ROS2_WS}" -B "${BUILD_DIR}" \
  -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}" \
  -DSYSROOT_DIR="${SYSROOT_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="${ROS_PREFIX}" \
  -DCMAKE_MAKE_PROGRAM=/usr/bin/make \
  -DCMAKE_C_COMPILER=/usr/bin/aarch64-linux-gnu-gcc \
  -DCMAKE_CXX_COMPILER=/usr/bin/aarch64-linux-gnu-g++ \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3

# CMake records some ARM libs as host multiarch paths. Point those
# Makefile dependencies at the sysroot copies instead.
python3 - "${BUILD_DIR}" "${SYSROOT_DIR}" <<'PY'
from pathlib import Path
import sys

build_dir = Path(sys.argv[1])
sysroot = sys.argv[2].rstrip("/")
host_lib = "/usr/lib/aarch64-linux-gnu/"
sysroot_lib = f"{sysroot}/usr/lib/aarch64-linux-gnu/"
for path in build_dir.rglob("*"):
    if not path.is_file():
        continue
    if path.name not in {"Makefile", "build.make", "DependInfo.cmake", "link.txt"} and path.suffix != ".make":
        continue
    try:
        text = path.read_text()
    except UnicodeDecodeError:
        continue
    # Only rewrite host multiarch paths. Leave paths already under the sysroot alone.
    rewritten = text.replace(sysroot_lib, "___SYSROOT_LIB___")
    rewritten = rewritten.replace(host_lib, sysroot_lib)
    rewritten = rewritten.replace("___SYSROOT_LIB___", sysroot_lib)
    if rewritten != text:
        path.write_text(rewritten)
PY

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
  file "${bin}"
  aarch64-linux-gnu-readelf -h "${bin}" | grep -E 'Class|Machine'
  echo "  GLIBC versions:"
  aarch64-linux-gnu-readelf -V "${bin}" | grep -o 'GLIBC_[0-9.]*' | sort -u | sed 's/^/    /'
done

echo
echo "Copy to the Pi, then run inside the ROS 2 container:"
echo "  scp ${BUILD_DIR}/<package>/<package> pi@<PI_IP>:~/"
echo "  docker run ... ros2_arm:humble"
echo "  ./test_node"
echo "  ros2 topic echo /test_chatter"
