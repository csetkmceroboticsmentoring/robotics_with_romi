# circle_node

ROS 2 Humble C++ node that drives a Romi in a circle. It publishes a constant `geometry_msgs/msg/Twist` on `/cmd_vel` at 5 Hz:

| Field | Value |
|---|---|
| `linear.x` | 0.10 m/s |
| `angular.z` | 0.40 rad/s |
| Circle radius | 0.25 m |

Press Ctrl+C to stop the node. On exit it publishes a zero Twist so the robot stops.

`romi_diff_drive` stops the wheels if `/cmd_vel` is older than 0.5 s. This node publishes at 5 Hz, so that timeout stays clear while it is running.

## File structure

```text
circle_node/
  README.md
  package.xml
  CMakeLists.txt
  src/
    circle_node.cpp
```

## Run on the host with Gazebo

Use the `ros2_gazebo_docker` container. The WSL or Linux host does not need a ROS 2 install.

The Gazebo Romi listens on `/model/romi/cmd_vel`. `circle_node` publishes `/cmd_vel`, so remap the topic when you start the node.

### 1. Start the container

```bash
cd ros2_gazebo_docker
./launch_docker_shell.sh
```

Open a second container shell with:

```bash
docker exec -it ros2_gazebo_container bash
```

### 2. Build and launch the world

In the first container shell, build the encoder plugin if needed, then launch the empty world:

```bash
cd /ros2_ws/robotics_with_romi/romi_gazebo
mkdir -p build
cd build
cmake ..
make
cd ..
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
ros2 launch romi_control_world.launch.py
```

Leave this launch running.

### 3. Build and run `circle_node`

In the second container shell:

```bash
cd /ros2_ws/robotics_with_romi/ros2_ws
./build_ros2_ws_host.sh
./build_host/circle_node/circle_node --ros-args -r /cmd_vel:=/model/romi/cmd_vel
```

The robot should drive in a circle in Gazebo. Check the command with:

```bash
ros2 topic echo /model/romi/cmd_vel
```

Without the remap, Gazebo never receives the Twist and the robot stays still.

## Run on the Pi with `romi_diff_drive`

Create the folder `robotics_with_romi` in the Pi home directory. Build the ARM binaries on the host, then copy the nodes into that folder. Copy the launch script to the Pi home directory. `romi_diff_drive` subscribes to `/cmd_vel`, so `circle_node` can publish that topic directly. Upload `arduino/velocity_control_i2c` first. The Pi also needs Docker and the `ros2_arm:humble` image.

### 1. Cross-compile on the host

On WSL or Linux, install the ARM cross compilers once if they are not already present:

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake gcc-aarch64-linux-gnu g++-aarch64-linux-gnu
```

Then, after the ARM sysroot exists:

```bash
cd ros2_ws
./cross_compile_ros2_ws.sh
```

That build includes both `circle_node` and `romi_diff_drive`. The binaries are:

```text
ros2_ws/build_pi/circle_node/circle_node
ros2_ws/build_pi/romi_diff_drive/romi_diff_drive
```

### 2. Copy the nodes and script to the Pi

Create the folder `robotics_with_romi` in the Pi home directory. From the repository root on the host, copy the binaries into that folder and the launch script to the Pi home directory:

```bash
ssh pi@<PI_IP> 'mkdir -p ~/robotics_with_romi'
scp ros2_ws/build_pi/romi_diff_drive/romi_diff_drive pi@<PI_IP>:~/robotics_with_romi/romi_diff_drive
scp ros2_ws/build_pi/circle_node/circle_node pi@<PI_IP>:~/robotics_with_romi/circle_node
scp ros2_arm_docker/launch_node.sh pi@<PI_IP>:~/
ssh pi@<PI_IP> 'chmod +x ~/robotics_with_romi/romi_diff_drive ~/robotics_with_romi/circle_node ~/launch_node.sh'
```

Replace `pi@<PI_IP>` with the Pi user and address. The copied files are enough to run the nodes. Source folders such as `ros2_ws` and `ros2_arm_docker` stay on the host.

The Pi container mounts `~/robotics_with_romi` at `/ros2_ws`, so the binaries appear as `/ros2_ws/romi_diff_drive` and `/ros2_ws/circle_node`.

### 3. Start both nodes

On the Pi, confirm the firmware is visible:

```bash
sudo i2cdetect -y 1
```

Address `0x14` should appear.

Start `romi_diff_drive` in one Pi terminal:

```bash
cd ~
./launch_node.sh /ros2_ws/romi_diff_drive
```

Start `circle_node` in a second Pi terminal:

```bash
cd ~
./launch_node.sh /ros2_ws/circle_node
```

The robot should drive in a circle. Stop `circle_node` with Ctrl+C. That publishes a zero Twist, and `romi_diff_drive` stops the wheels.

Both nodes use `ROS_DOMAIN_ID` `42` by default. Keep that value the same in both terminals. Copy the binaries and `launch_node.sh` again after a rebuild or script change.
