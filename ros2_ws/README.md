# ros2_ws

ROS 2 Humble workspace for the Romi. It holds the C++ packages, a host build script, and a Raspberry Pi cross-compile script.

The WSL or Linux host builds the binaries. Create the folder `robotics_with_romi` in the Pi home directory and copy the ARM executables into that folder. Copy the launch scripts to the Pi home directory.

## Layout

```text
ros2_ws/
  README.md                     This file
  CMakeLists.txt                Build every package in this workspace
  build_ros2_ws_host.sh         Native build for the host / Gazebo container
  cross_compile_ros2_ws.sh      Cross-compile every package for the Pi
  aarch64-ros2-humble.cmake     Cross-compile toolchain file
  circle_node/                  Publish /cmd_vel for a circular path
  track_auto_node/              Skeleton for camera-based track following
  waypoint_node/                Skeleton for PD waypoint navigation
  romi_diff_drive/              Drive the Romi over I2C on the Pi
  test_node/                    Minimal publisher used to check a Pi build
  build_host/                   Host build output
  build_pi/                     Pi cross-compile output
```

| Package | Runs on | Purpose |
|---|---|---|
| `circle_node` | Host Gazebo and Pi | Publish a constant `/cmd_vel` at 5 Hz so the robot drives in a circle |
| `track_auto_node` | Host Gazebo | Skeleton that subscribes to `/model/romi/camera`. Students add the vision controller |
| `waypoint_node` | Host Gazebo and Pi | Skeleton that queues `/waypoint` goals. Students add the PD controller |
| `romi_diff_drive` | Pi | Subscribe to `/cmd_vel`, talk to the Romi over I2C, and publish odometry |
| `test_node` | Host and Pi | Publish `test_chatter` once a second |

`romi_diff_drive` is Pi-only. The host build skips it. The Pi cross-compile builds every package.

Add another node by creating a folder with `package.xml` and `CMakeLists.txt`. Keep the executable name the same as the package name. The workspace `CMakeLists.txt` picks up every such folder.

## Host build

Run the host build inside the `ros2_gazebo_docker` container. That container already has ROS 2 Humble.

```bash
cd ros2_gazebo_docker
./launch_docker_shell.sh
```

Then, in the container:

```bash
cd /ros2_ws/robotics_with_romi/ros2_ws
./build_ros2_ws_host.sh
```

Binaries are written to:

```text
build_host/circle_node/circle_node
build_host/test_node/test_node
build_host/track_auto_node/track_auto_node
build_host/waypoint_node/waypoint_node
```

To drive the simulated Romi, launch Gazebo and remap `/cmd_vel` to `/model/romi/cmd_vel`. The steps are in [`circle_node/README.md`](circle_node/README.md).

## Pi cross-compile

Cross-compile on the WSL or Linux host. Install the ARM cross compilers and build tools once:

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake gcc-aarch64-linux-gnu g++-aarch64-linux-gnu
```

`gcc-aarch64-linux-gnu` provides `aarch64-linux-gnu-gcc`. `g++-aarch64-linux-gnu` provides `aarch64-linux-gnu-g++`. `build-essential` provides `make`. Confirm the compilers are on `PATH`:

```bash
aarch64-linux-gnu-gcc --version
aarch64-linux-gnu-g++ --version
```

The host also needs the ARM sysroot from [`../ros2_arm_docker/`](../ros2_arm_docker/). Build the `linux/arm64` image first, then extract the sysroot and compile:

```bash
cd ros2_arm_docker
./extract_sysroot.sh
cd ../ros2_ws
./cross_compile_ros2_ws.sh
```

Binaries are written to:

```text
build_pi/circle_node/circle_node
build_pi/romi_diff_drive/romi_diff_drive
build_pi/test_node/test_node
build_pi/track_auto_node/track_auto_node
build_pi/waypoint_node/waypoint_node
```

## Copy and run on the Pi

Create the folder `robotics_with_romi` in the Pi home directory. Copy the ARM binaries into that folder. The launch scripts mount that directory at `/ros2_ws`. Copy the launch scripts to the Pi home directory. From `ros2_ws` on the host:

```bash
ssh pi@<PI_IP> 'mkdir -p ~/robotics_with_romi'
scp build_pi/romi_diff_drive/romi_diff_drive pi@<PI_IP>:~/robotics_with_romi/romi_diff_drive
scp build_pi/circle_node/circle_node pi@<PI_IP>:~/robotics_with_romi/circle_node
scp ../ros2_arm_docker/launch_node.sh pi@<PI_IP>:~/
ssh pi@<PI_IP> 'chmod +x ~/robotics_with_romi/romi_diff_drive ~/robotics_with_romi/circle_node ~/launch_node.sh'
```

For teleop, also copy `launch_teleop_joystick.sh` or `launch_teleop_keyboard.sh` to the Pi home directory. See [`../ros2_arm_docker/TELEOP.md`](../ros2_arm_docker/TELEOP.md).

On the Pi, start each node in its own terminal:

```bash
cd ~
./launch_node.sh /ros2_ws/romi_diff_drive
./launch_node.sh /ros2_ws/circle_node
```

To drive with a controller or the keyboard, start one teleop script instead:

```bash
cd ~
./launch_teleop_joystick.sh
./launch_teleop_keyboard.sh
```

Package details:

- [`circle_node/README.md`](circle_node/README.md)
- [`romi_diff_drive/README.md`](romi_diff_drive/README.md)
- `track_auto_node/` is a student skeleton for Challenge 1. It subscribes to `/model/romi/camera` and `/model/romi/odometry`, prints each image, and leaves the vision controller unimplemented.
- `waypoint_node/` is a student skeleton. It queues `/waypoint` goals and leaves the PD controller unimplemented.
