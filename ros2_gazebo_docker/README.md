# ROS 2 Humble + Gazebo Fortress Docker

This folder builds a host Docker image for ROS 2 Humble and Gazebo Fortress. Use it on WSL or Linux to run Gazebo, RViz, and the Romi simulation without installing ROS 2 on the host.

The image is based on `osrf/ros:humble-desktop-full` (Ubuntu 22.04). Gazebo Fortress is Ignition Gazebo 6. The `ign` command starts the simulator.

The Raspberry Pi runtime lives in [`../ros2_arm_docker/`](../ros2_arm_docker/). ROS 2 packages for the Pi live in [`../ros2_ws/`](../ros2_ws/). This folder is the desktop simulation environment.

## Why use this container

ROS 2 Humble and Gazebo Fortress expect Ubuntu 22.04. A WSL or Linux host can be a newer Ubuntu release. The container supplies the matching userspace, packages, and GUI libraries.

- **Same simulation environment on every machine.** Package versions, `GZ_VERSION`, and `ROS_DOMAIN_ID` stay consistent.
- **Host OS can stay independent.** Rebuild the image instead of installing ROS 2 and Gazebo on the host.
- **GUI support.** Compose mounts X11 so Gazebo and RViz can open windows.
- **Workspace access.** The host home directory is mounted at `/ros2_ws`. If this repository is at `~/robotics_with_romi`, it appears in the container as `/ros2_ws/robotics_with_romi`.

## Layout

```text
ros2_gazebo_docker/
  Dockerfile                      ROS 2 Humble + Gazebo Fortress image
  docker-compose.yml              Container, mounts, and runtime environment
  docker_entrypoint.sh            Source ROS 2 and set Gazebo paths
  build_ros2_gazebo_docker.sh     Build the image
  launch_docker_shell.sh          Start the container and open a shell
  verify_setup.sh                 Check ROS 2, Gazebo, and control packages
  .env                            Default ROS_DOMAIN_ID
  tugbot_depot/                   Depot world used by the Romi simulation
  README.md                       This file
```

## Prerequisites

On WSL or Linux:

1. Docker Engine and the Compose plugin:

   ```bash
   docker --version
   docker compose version
   ```

2. X11 forwarding for Gazebo and RViz. `./launch_docker_shell.sh` creates `~/.Xauthority` if needed, sets `DISPLAY=:0` when WSLg is present, and runs `xhost +local:docker`.

## Build the image

```bash
cd ros2_gazebo_docker
./build_ros2_gazebo_docker.sh
```

The script builds the Compose image used by `./launch_docker_shell.sh`. It passes your host username, UID, and GID into the image so files created in the container match the host user.

Rebuild after changing the `Dockerfile`:

```bash
./build_ros2_gazebo_docker.sh
./build_ros2_gazebo_docker.sh --no-cache
```

`--no-cache` rebuilds every layer. Cached rebuilds are faster. Rebuilding the image leaves mounted workspace files in place.

## Start the container

```bash
cd ros2_gazebo_docker
./launch_docker_shell.sh
```

The script starts `ros2_gazebo_container` and opens a shell. ROS 2 is already sourced. Open a second shell with:

```bash
docker exec -it ros2_gazebo_container bash
```

Override the DDS domain for one launch:

```bash
ROS_DOMAIN_ID=7 ./launch_docker_shell.sh
```

The default domain is `42`, from `.env`.

Stop the container from another host terminal:

```bash
cd ros2_gazebo_docker
docker compose down
```

`docker compose down` removes the container and keeps the Gazebo models volume. `docker compose down -v` also removes that volume.

## Check the setup

Inside the container:

```bash
/ros2_ws/robotics_with_romi/ros2_gazebo_docker/verify_setup.sh
```

The script checks ROS 2 control packages, Gazebo, and the `ros_gz` bridge.

## Run Gazebo and RViz

Inside the container, ROS 2 is sourced by the entrypoint. These commands still work if you open a shell that did not source it:

```bash
source /opt/ros/humble/setup.bash
```

Empty world:

```bash
ign gazebo empty.sdf
```

Differential-drive demo:

```bash
ros2 launch ros_gz_sim_demos diff_drive.launch.py
```

In a second container shell:

```bash
ros2 topic pub --rate 10 /model/vehicle_blue/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}"
```

RViz:

```bash
rviz2
```

## Run the Romi simulation

Build and launch the encoder plugin from [`../romi_gazebo/`](../romi_gazebo/). Inside the container:

```bash
cd /ros2_ws/robotics_with_romi/romi_gazebo
mkdir -p build
cd build
cmake ..
make
```

Then follow the launch steps in `romi_gazebo/README.md`. The depot world files used by that simulation are in `tugbot_depot/`.

## Build a ROS 2 workspace

Inside the container, build the packages in [`../ros2_ws/`](../ros2_ws/):

```bash
cd /ros2_ws/robotics_with_romi/ros2_ws
./build_ros2_ws_host.sh
```

That host build skips `romi_diff_drive`, which is meant to run on the Pi. Use `./cross_compile_ros2_ws.sh` on the WSL or Linux host to build the Pi binaries. Host binaries are written under `ros2_ws/build_host/`. This workspace build does not create an `install/` space.

## Container environment

| Variable | Default | Purpose |
|---|---|---|
| `ROS_DOMAIN_ID` | `42` | ROS 2 DDS domain |
| `GZ_VERSION` | `fortress` | Gazebo release |
| `GZ_SIM_RESOURCE_PATH` | `/usr/share/gz-fortress` plus the user Gazebo directory | World and model search path |
| `GZ_SIM_SYSTEM_PLUGIN_PATH` | `/opt/ros/humble/lib` | ROS 2 Gazebo system plugins |
| `DISPLAY` | host `DISPLAY` | GUI forwarding |

Compose also sets:

- `network_mode: host` for ROS 2 DDS discovery
- `privileged: true`
- home directory mount: `$HOME` → `/ros2_ws`
- X11 socket mount: `/tmp/.X11-unix`
- persistent Gazebo models volume at `~/.gz` inside the container

The container user matches the host UID and GID and has passwordless `sudo`.

## Installed packages

### ROS 2

- `ros-humble-desktop-full` (base image)
- `ros-humble-ros-gz`
- `ros-humble-ros-gz-bridge`
- `ros-humble-ros-gz-sim`
- `ros-humble-ros2-control`
- `ros-humble-ros2-controllers`
- `ros-humble-controller-manager`
- `ros-humble-joint-state-broadcaster`
- `ros-humble-diff-drive-controller`
- `ros-humble-robot-state-publisher`
- `ros-humble-joint-state-publisher`
- `ros-humble-joint-state-publisher-gui`
- `ros-humble-rviz2`
- `ros-humble-xacro`
- `ros-humble-urdf`
- `ros-humble-gtsam`

### Gazebo

- `gz-fortress`

### Build tools

- Qt 6: `qt6-base-dev`, `libqt6opengl6-dev`, `libqt6serialport6-dev`
- OpenGL: `libgl1-mesa-dev`, `libglu1-mesa-dev`
- Ceres Solver: `libceres-dev`
- `build-essential`, `git`, `python3-colcon-common-extensions`, `python3-vcstool`
- Python packages: `transforms3d`, `pyyaml`

## Quick reference

```bash
# Build
./build_ros2_gazebo_docker.sh

# Start and open a shell
./launch_docker_shell.sh

# Second shell
docker exec -it ros2_gazebo_container bash

# Logs
docker compose logs -f ros2_gazebo

# Stop
docker compose down

# Rebuild from scratch
./build_ros2_gazebo_docker.sh --no-cache
```

## Additional resources

- [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- [Gazebo Fortress documentation](https://gazebosim.org/docs/fortress)
- [ROS 2 / Gazebo integration](https://github.com/gazebosim/ros_gz)
- [Romi Gazebo plugin](../romi_gazebo/README.md)
