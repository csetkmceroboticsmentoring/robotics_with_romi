# Challenge 1: Autonomous navigation on the elliptical track

## Overview

This challenge uses a simulated Romi race track with a pit stop. The enclosed arena measures approximately 7 m × 4 m.

![Gazebo elliptical track](gazebo_track.png)

The objective is to drive the robot around the elliptical track using the onboard camera. The robot must follow the track, negotiate the curves, and complete multiple laps without human intervention.

## Simulation setup

Run the following commands inside the `ros2_gazebo_docker` container. If `romi_gazebo/build` is missing, build the encoder plugin first. Setup instructions are in the [Gazebo README](../romi_gazebo/README.md) and the [Docker README](../ros2_gazebo_docker/README.md).

```bash
cd /ros2_ws/robotics_with_romi/romi_gazebo
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
ros2 launch romi_control_elliptical_track.launch.py
```

Launch file: [romi_control_elliptical_track.launch.py](https://github.com/csetkmceroboticsmentoring/robotics_with_romi/blob/main/romi_gazebo/romi_control_elliptical_track.launch.py)

The launch file starts Gazebo with the Romi on the track and bridges the following topics between Gazebo and ROS 2:

| Topic | Type | Direction |
|---|---|---|
| `/model/romi/cmd_vel` | `geometry_msgs/msg/Twist` | ROS 2 and Gazebo |
| `/model/romi/odometry` | `nav_msgs/msg/Odometry` | Gazebo to ROS 2 |
| `/model/romi/camera` | `sensor_msgs/msg/Image` | Gazebo to ROS 2 |

## Robot interfaces

The robot is equipped with a front-facing Raspberry Pi Camera Module v2. Camera images are published on `/model/romi/camera` as 820×616 `sensor_msgs/msg/Image` messages.

Motion commands are issued by publishing `geometry_msgs/msg/Twist` messages on `/model/romi/cmd_vel`.

Odometry is available on `/model/romi/odometry`.

## Starter node

Use [`track_auto_node`](../ros2_ws/track_auto_node/src/track_auto_node.cpp) as the starting point. The package is in [`ros2_ws/track_auto_node/`](../ros2_ws/track_auto_node/).

The node already:

- Subscribes to `/model/romi/camera`
- Subscribes to `/model/romi/odometry`
- Publishes `/model/romi/cmd_vel`
- Prints the image count, size, encoding, and timestamp when a camera image arrives

The control loop currently publishes a zero velocity, so the robot stays stopped.

## Build and run `track_auto_node`

Start the container from the host:

```bash
cd ros2_gazebo_docker
./launch_docker_shell.sh
```

Open a second container shell from another host terminal:

```bash
cd ros2_gazebo_docker
./launch_docker_shell.sh
```

(`docker exec -it ros2_gazebo_container bash` also opens a second shell in the same container.)

In the first container shell, launch the elliptical track as shown above and leave it running.

In the second container shell, build and start the node:

```bash
cd /ros2_ws/robotics_with_romi/ros2_ws
./build_ros2_ws_host.sh
./build_host/track_auto_node/track_auto_node
```

The node should print a line for each camera image. Stop it with Ctrl+C.

After editing `track_auto_node.cpp`, rebuild and run the node again.

## Task

Complete `track_auto_node` so the robot drives autonomously around the elliptical track.

Use the camera images to decide the motion command, then publish that command on `/model/romi/cmd_vel`. The robot must stay on the track through the curves and complete multiple laps without human intervention.

Odometry may be used if it helps the controller. The completed node must run with the elliptical-track launch and drive the robot from the starter skeleton.

## Real-world demonstration

Demonstrate real-world track following on the real robot.

A physical track must be created for this demonstration. Build a track that follows the simulated layout: a white driving surface, a pit stop, and a pit lane that joins the track. The robot starts in the pit and must leave the pit, join the track, and complete multiple laps using the onboard camera.

Use the completed `track_auto_node` with `romi_diff_drive` on the Romi. On the robot, remap the node topics to the real camera, `/odom`, and `/cmd_vel`. Show that the robot follows the physical track without human intervention.
