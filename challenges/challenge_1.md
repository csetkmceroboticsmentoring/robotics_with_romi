# Challenge 1: Waypoint navigation

## Overview

This challenge uses the simulated Romi in an empty Gazebo world. The robot starts at the origin and must drive to a sequence of waypoint coordinates.

The objective is to visit the waypoints one by one without human intervention. Each waypoint is a position in the plane. The robot must reach the current waypoint, then continue to the next one in the order they were received.

## Simulation setup

Run the following commands inside the `ros2_gazebo_docker` container. If `romi_gazebo/build` is missing, build the encoder plugin first. Setup instructions are in the [Gazebo README](../romi_gazebo/README.md) and the [Docker README](../ros2_gazebo_docker/README.md).

```bash
cd /ros2_ws/robotics_with_romi/romi_gazebo
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
ros2 launch romi_control_world.launch.py
```

Launch file: [romi_control_world.launch.py](https://github.com/csetkmceroboticsmentoring/robotics_with_romi/blob/main/romi_gazebo/romi_control_world.launch.py)

The launch file starts Gazebo with the Romi in `romi_world.sdf` and bridges the following topics between Gazebo and ROS 2:

| Topic | Type | Direction |
|---|---|---|
| `/model/romi/cmd_vel` | `geometry_msgs/msg/Twist` | ROS 2 and Gazebo |
| `/model/romi/odometry` | `nav_msgs/msg/Odometry` | Gazebo to ROS 2 |

## Robot interfaces

Motion commands are issued by publishing `geometry_msgs/msg/Twist` messages on `/model/romi/cmd_vel`.

Odometry is available on `/model/romi/odometry`.

Waypoints are sent on `/waypoint` as `geometry_msgs/msg/PointStamped` messages. The `point.x` and `point.y` fields are the target coordinates in metres.

## Starter node

Use [`waypoint_node`](../ros2_ws/waypoint_node/src/waypoint_node.cpp) as the starting point. The package is in [`ros2_ws/waypoint_node/`](../ros2_ws/waypoint_node/).

The node already:

- Subscribes to `/waypoint`
- Subscribes to `/odom`
- Publishes `/cmd_vel`
- Queues each incoming waypoint and prints the coordinate and queue size

The control loop currently publishes a zero velocity, so the robot stays stopped.

Gazebo uses `/model/romi/cmd_vel` and `/model/romi/odometry`. Remap `/cmd_vel` and `/odom` when the node is started in simulation.

## Build and run `waypoint_node`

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

In the first container shell, launch the empty world as shown above and leave it running.

In the second container shell, build and start the node:

```bash
cd /ros2_ws/robotics_with_romi/ros2_ws
./build_ros2_ws_host.sh
./build_host/waypoint_node/waypoint_node --ros-args -r /cmd_vel:=/model/romi/cmd_vel -r /odom:=/model/romi/odometry
```

Open a third container shell and publish a waypoint:

```bash
ros2 topic pub --once /waypoint geometry_msgs/msg/PointStamped "{header: {frame_id: odom}, point: {x: 1.0, y: 0.5, z: 0.0}}"
```

The node should print the queued waypoint. Stop the node with Ctrl+C.

Without the remaps, Gazebo does not receive the Twist and the node does not receive odometry.

After editing `waypoint_node.cpp`, rebuild and run the node again.

## Task

Complete `waypoint_node` so the robot drives to each waypoint in arrival order.

Use the current odometry pose and the front waypoint to decide the motion command, then publish that command on `/cmd_vel`. When the robot reaches a waypoint, continue to the next one in the queue. The robot must visit every published waypoint without human intervention.

The completed node must run with `romi_control_world.launch.py` and the topic remaps shown above.

## Real-world demonstration

Demonstrate real world waypoint navigation on the real robot.

Use the completed `waypoint_node` with `romi_diff_drive` on the Romi. On the robot, the node can publish `/cmd_vel` and subscribe to `/odom` directly. Send waypoints on `/waypoint` and show that the robot visits them in order.
