# Challenge 3: Localization with ArUco markers

## Overview

This challenge uses a simulated indoor field with ArUco markers on the walls. The field measures 5 m × 3 m. Ten `DICT_4X4_50` markers, IDs 0–9, are mounted on the inner wall faces.

![Gazebo ArUco field](aruco_field.png)

The objective is to estimate the robot pose in the field by fusing wheel odometry with ArUco marker observations. The robot will be placed at a random pose anywhere inside the field. The localization must remain usable when wheel odometry is unreliable, including during wheel slip.

## Simulation setup

Run the following commands inside the `ros2_gazebo_docker` container. If `romi_gazebo/build` is missing, build the encoder plugin first. Setup instructions are in the [Gazebo README](../romi_gazebo/README.md) and the [Docker README](../ros2_gazebo_docker/README.md).

```bash
cd /ros2_ws/robotics_with_romi/romi_gazebo
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
ros2 launch romi_control_aruco.launch.py
```

Launch file: [romi_control_aruco.launch.py](https://github.com/csetkmceroboticsmentoring/robotics_with_romi/blob/main/romi_gazebo/romi_control_aruco.launch.py)

The launch file starts Gazebo with the Romi in `aruco_field.sdf` and bridges the following topics between Gazebo and ROS 2:

| Topic | Type | Direction |
|---|---|---|
| `/model/romi/cmd_vel` | `geometry_msgs/msg/Twist` | ROS 2 and Gazebo |
| `/model/romi/odometry` | `nav_msgs/msg/Odometry` | Gazebo to ROS 2 |

The camera publishes on the Gazebo topic `/model/romi/camera`. Bridge that image topic into ROS 2 before running the pose estimation node:

```bash
ros2 run ros_gz_bridge parameter_bridge /model/romi/camera@sensor_msgs/msg/Image[gz.msgs.Image
```

## Field and markers

The field origin is the center of the floor. `+X` is east, `+Y` is north, and `+Z` is up. Each marker is 0.18 m square and is mounted at `z = 0.20 m`.

Marker ground truth is in [`romi_gazebo/markers/poses.yaml`](../romi_gazebo/markers/poses.yaml). Marker images are in [`romi_gazebo/markers/`](../romi_gazebo/markers/).

| ID | Wall | Position (m) |
|---|---|---|
| 0 | South | (−1.6, −1.5, 0.20) |
| 1 | South | (0.0, −1.5, 0.20) |
| 2 | South | (1.6, −1.5, 0.20) |
| 3 | North | (−1.6, 1.5, 0.20) |
| 4 | North | (0.0, 1.5, 0.20) |
| 5 | North | (1.6, 1.5, 0.20) |
| 6 | West | (−2.5, −0.6, 0.20) |
| 7 | West | (−2.5, 0.6, 0.20) |
| 8 | East | (2.5, −0.6, 0.20) |
| 9 | East | (2.5, 0.6, 0.20) |

## Robot interfaces

The robot is equipped with a front-facing Raspberry Pi Camera Module v2. Camera images are 1640×1232 `sensor_msgs/msg/Image` messages on `/model/romi/camera`.

Wheel odometry is published on `/model/romi/odometry`.

Motion commands are issued by publishing `geometry_msgs/msg/Twist` messages on `/model/romi/cmd_vel`.

## Nodes to create

Create two ROS 2 nodes in `ros2_ws`.

The ArUco pose estimation node must:

- Subscribe to `/model/romi/camera`
- Detect the wall markers
- Estimate the robot pose in the field from the observed markers
- Publish that pose for the localization node

The EKF node must:

- Subscribe to `/model/romi/odometry`
- Subscribe to the ArUco pose estimate
- Fuse wheel odometry and the ArUco pose
- Publish the fused robot pose

## Build and run

Start the container from the host:

```bash
cd ros2_gazebo_docker
./launch_docker_shell.sh
```

Open additional container shells from other host terminals:

```bash
cd ros2_gazebo_docker
./launch_docker_shell.sh
```

(`docker exec -it ros2_gazebo_container bash` also opens another shell in the same container.)

In the first container shell, launch the ArUco field as shown above and leave it running.

In a second container shell, bridge the camera and start the localization nodes.

In another container shell, drive the robot if a motion command is needed:

```bash
ros2 topic pub /model/romi/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}, angular: {z: 0.0}}"
```

Stop the robot with a zero `Twist`.

## Task

Implement the ArUco pose estimation node and the EKF node.

The robot starts at an unknown pose inside the field. The fused estimate must recover the robot position and heading, then keep tracking the pose while the robot moves.

Wheel odometry alone is not sufficient. Encoder pose drifts, and wheel slip makes that drift worse. The EKF must use ArUco observations to correct the pose when markers are visible, and continue from wheel odometry when no marker is in view.

## Test scenarios

Evaluate the localization in these conditions:

- The robot is placed at a random pose in the field, with a random heading.
- The robot drives while at least one marker is visible.
- The robot drives while no marker is visible.
- Wheel slip is introduced so that wheel odometry no longer matches the true motion.
- The robot is turned so that the visible markers change from one wall to another.

In each case, compare the fused pose with the true robot pose in Gazebo. The estimate must remain close to the true pose after slip and after the robot is moved to a new starting pose.

## Real-world demonstration

Demonstrate the same localization on the real robot.

A physical field must be created for this demonstration. Build a walled field with the same marker dictionary, marker IDs, and marker size as the simulation. Place the markers on the walls using the simulated layout, or publish the measured marker poses for the physical field.

Run the ArUco pose estimation node and the EKF node on the Romi with `romi_diff_drive` and the real camera. Place the robot at an unknown pose in the field and show that the fused pose tracks the robot, including after wheel slip.
