# ROS 2 ARM Docker for Raspberry Pi

This folder builds a ROS 2 Humble `linux/arm64` Docker image for the Raspberry Pi, then uses that same image as a sysroot so ROS 2 packages can be cross-compiled on a WSL or Linux x86_64 host.

The Pi image is based on `ros:humble-ros-base` (Ubuntu 22.04). The host compiler is `aarch64-linux-gnu-g++`. Headers and libraries come from the extracted image filesystem in `$HOME/sysroot_ros2`.

## Why use Docker for ROS 2 development

ROS 2 depends on a matching Ubuntu release, compiler ABI, Python version, and a large set of middleware libraries. Docker keeps that environment in one image.

- **Same runtime on every machine.** The Pi runs the same Humble image that was built or loaded from this folder. Package versions, `RMW_IMPLEMENTATION`, and workspace layout stay consistent.
- **Host OS can stay independent.** A WSL or Linux host can be Ubuntu 24.04. ROS 2 Humble targets Ubuntu 22.04. The container supplies the 22.04 userspace the Pi image expects.
- **Repeatable setup.** `Dockerfile` records the ROS packages, Qt6, I2C/GPIO libraries, OpenCV, Ceres Solver, GTSAM, and build tools. Rebuilding the image recreates that environment without installing ROS 2 on the host.
- **Clean transfer to the Pi.** `./build_ros2_arm_docker.sh --save` writes `ros2_arm_humble_arm64.tar.gz`. On the Pi, `docker load` installs the image once. Later launches reuse it.
- **Hardware access without installing ROS on the Pi OS.** `./launch_docker_shell.sh` starts the container with host networking and, when present, `/dev/i2c-1` and `/dev/gpiomem`.
- **Runtime configuration stays outside the image.** `ROS_DOMAIN_ID` defaults to `42` and can be overridden when the container starts.

## Layout

```text
ros2_arm_docker/
  Dockerfile                      ARM64 ROS 2 Humble image
  build_ros2_arm_docker.sh        Build (and optionally save) the image
  extract_sysroot.sh              Export the image filesystem as a sysroot
  launch_docker_shell.sh          Start the container on the Pi
  launch_node.sh                  Run one node binary on the Pi
  launch_teleop_joystick.sh       Start joystick teleop on the Pi
  launch_teleop_keyboard.sh       Start keyboard teleop on the Pi
  docker_entrypoint.sh            Source ROS 2 and set ROS_DOMAIN_ID
  TELEOP.md                       Joystick and keyboard teleop steps
```

The ROS 2 packages and cross-compile scripts live in [`../ros2_ws/`](../ros2_ws/). See the [ros2_ws README](../ros2_ws/README.md).

Create the folder `robotics_with_romi` in the Pi home directory. Copy the ARM node binaries into that folder. Copy the launch scripts to the Pi home directory. `launch_docker_shell.sh` mounts `$HOME/robotics_with_romi` at `/ros2_ws` inside the container.

## Build and run the Pi image

On an x86_64 WSL or Linux host, Docker needs ARM64 emulation before it can build the Pi image. Docker and Buildx are enough for a native `linux/amd64` build. They cannot run `linux/arm64` steps until a QEMU user-mode handler is registered.

Register ARM64 emulation once:

```bash
docker run --privileged --rm tonistiigi/binfmt --install arm64
```

That command pulls the `tonistiigi/binfmt` image and installs the `qemu-aarch64` handler. Confirm Buildx can target ARM64:

```bash
docker buildx inspect --bootstrap
```

The platforms line should include `linux/arm64`. If WSL or Docker is restarted and the build later reports that it cannot build `linux/arm64`, run the `binfmt --install arm64` command again.

The same emulation can also come from host packages:

```bash
sudo apt-get update
sudo apt-get install -y qemu-user-static binfmt-support
```

On WSL, those packages often leave Buildx without `linux/arm64`. Prefer the `tonistiigi/binfmt` command above.

Then build and save the image:

```bash
cd ros2_arm_docker
./build_ros2_arm_docker.sh --save
```

Copy `ros2_arm_humble_arm64.tar.gz` to the Pi, then load it once:

```bash
gunzip -c ros2_arm_humble_arm64.tar.gz | docker load
```

Create the folder `robotics_with_romi` in the Pi home directory:

```bash
mkdir -p ~/robotics_with_romi
```

From the host, copy the launch scripts to the Pi home directory, then start the container on the Pi:

```bash
ssh pi@<PI_IP> 'mkdir -p ~/robotics_with_romi'
scp launch_docker_shell.sh launch_node.sh launch_teleop_joystick.sh launch_teleop_keyboard.sh pi@<PI_IP>:~/
ssh pi@<PI_IP> 'chmod +x ~/launch_docker_shell.sh ~/launch_node.sh ~/launch_teleop_joystick.sh ~/launch_teleop_keyboard.sh'
```

On the Pi:

```bash
cd ~
./launch_docker_shell.sh
ROS_DOMAIN_ID=7 ./launch_docker_shell.sh
```

To drive the Romi, start one of the teleop scripts instead of a plain container shell:

```bash
cd ~
./launch_teleop_joystick.sh
./launch_teleop_keyboard.sh
```

Joystick teleop needs a connected controller. Keyboard teleop needs an interactive terminal. Setup, controls, and checks are in [`TELEOP.md`](TELEOP.md).

## Extract and use the ROS 2 sysroot

A sysroot is a copy of the target filesystem. For this project it is the unpacked `ros2_arm:humble` image: `/opt/ros/humble`, `/usr/include`, `/usr/lib/aarch64-linux-gnu`, and the rest of the ARM Ubuntu 22.04 tree.

Extract the sysroot before cross-compiling. The host build reads ROS 2 headers and libraries from this directory.

### Extract

After the ARM image exists locally, or after `ros2_arm_humble_arm64.tar.gz` is present:

```bash
cd ros2_arm_docker
./extract_sysroot.sh
```

The default destination is `$HOME/sysroot_ros2`. Override it with `SYSROOT_DIR`. Re-extract with `--force`.

`extract_sysroot.sh` does the following:

1. Confirms `ros2_arm:humble` is `linux/arm64`. If the image is missing and the archive is present, it loads the archive.
2. Creates a temporary container from the image.
3. Exports that container filesystem with `docker export` and unpacks it into the sysroot directory.
4. Rewrites absolute symlinks so they point inside the sysroot. An image symlink such as `/usr/lib/aarch64-linux-gnu/libfoo.so` would otherwise escape to the host filesystem.
5. Checks that `$SYSROOT_DIR/opt/ros/humble/setup.bash` exists.

The temporary container is removed when the script exits.

### Use during cross-compilation

`../ros2_ws/aarch64-ros2-humble.cmake` tells CMake that the target is Linux aarch64 and that the sysroot is `$HOME/sysroot_ros2` unless `SYSROOT_DIR` is set.

During the build:

- **Compiler tools** come from the host: `/usr/bin/aarch64-linux-gnu-gcc`, `/usr/bin/aarch64-linux-gnu-g++`, `ar`, `ranlib`, and host `python3`/`make`.
- **Headers and CMake packages** come from the sysroot, including `/opt/ros/humble`.
- **Libraries** come from the sysroot. `CMAKE_FIND_ROOT_PATH_MODE_LIBRARY` is `ONLY`, so CMake searches the sysroot for ARM libraries.
- **glibc and libstdc++** come from the sysroot. A newer WSL or Linux host `libstdc++` can need a newer glibc than the Pi image, so the toolchain links the sysroot `libstdc++.so.6`.
- **ament / catkin Python modules** come from the sysroot. They are pure Python, so host `python3` can run them. `cross_compile_ros2_ws.sh` sets `PYTHONPATH` for that.

The result is an ARM aarch64 executable whose shared-library and glibc requirements match the Pi container.

## Cross-compile ROS 2 packages on the host

There are two ways to produce ARM binaries from an x86_64 host.

1. **Build inside the ARM container with QEMU.** Docker runs the ARM compilers under emulation. This matches the Pi environment closely, and it is slow for C++ builds.
2. **Cross-compile on the host.** The host runs the native `aarch64-linux-gnu-g++` cross compiler. CMake reads headers and libraries from a sysroot taken from the ARM image. This is the workflow in `../ros2_ws`.

Host cross-compilation is useful because:

- The compiler runs at native x86_64 speed.
- The produced binary still links against the Pi image libraries: glibc 2.35, ROS 2 Humble, and the image `libstdc++`.
- The host does not need a full ROS 2 Humble install. CMake uses ament Python modules from the sysroot.

Install the cross compiler and build tools once on the WSL or Linux host:

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake gcc-aarch64-linux-gnu g++-aarch64-linux-gnu
```

`gcc-aarch64-linux-gnu` provides `aarch64-linux-gnu-gcc`. `g++-aarch64-linux-gnu` provides `aarch64-linux-gnu-g++`. Confirm both compilers:

```bash
aarch64-linux-gnu-gcc --version
aarch64-linux-gnu-g++ --version
```

Extract the sysroot first, then build every package in `ros2_ws`. From the repository root:

```bash
cd ros2_ws
./cross_compile_ros2_ws.sh
```

Add another node by creating a package folder with `package.xml` and `CMakeLists.txt`. Keep the executable name the same as the package name. The workspace `CMakeLists.txt` picks up every such folder. Cross-compile builds every package, including `romi_diff_drive`. A native host build is `./build_ros2_ws_host.sh` inside the Gazebo ROS 2 container, and that host build skips `romi_diff_drive`.

Binaries are written to `ros2_ws/build_pi/<package>/<package>`. Create the folder `robotics_with_romi` in the Pi home directory, then copy the binary into that folder. The container mounts that directory at `/ros2_ws`:

```bash
scp build_pi/test_node/test_node pi@<PI_IP>:~/robotics_with_romi/test_node
```

On the Pi:

```bash
cd ~
./launch_node.sh /ros2_ws/test_node
```

In a second Pi terminal, open another container shell and echo the topic:

```bash
cd ~
./launch_docker_shell.sh
ros2 topic echo /test_chatter
```

## Environment variables

| Variable | Default | Used by |
|---|---|---|
| `IMAGE_NAME` | `ros2_arm:humble` | build, extract, run |
| `SYSROOT_DIR` | `$HOME/sysroot_ros2` | extract, cross-compile |
| `ROS_DOMAIN_ID` | `42` | container runtime |
| `WORKSPACE` | `$HOME/robotics_with_romi` | launch scripts mount to `/ros2_ws` |
| `LINEAR_SCALE` | `0.25` | joystick and keyboard teleop |
| `ANGULAR_SCALE` | `1.5` | joystick and keyboard teleop |
