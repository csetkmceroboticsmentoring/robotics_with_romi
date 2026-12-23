# Challenges

Challenges for the Romi robot. Each challenge includes the simulation setup, the starter material, and the task to complete.

| Challenge | File | Summary |
|---|---|---|
| Challenge 1 | [challenge_1.md](challenge_1.md) | Waypoint navigation in the empty Gazebo world with `waypoint_node` |
| Challenge 2 | [challenge_2.md](challenge_2.md) | Camera-based driving on the elliptical track with `track_auto_node` |
| Challenge 3 | [challenge_3.md](challenge_3.md) | Localization in the ArUco field by fusing wheel odometry and marker pose |

## Challenge 1: Waypoint navigation

Drive the robot to a sequence of waypoints in `romi_world.sdf`. Complete `waypoint_node` so the robot visits each waypoint in arrival order. The challenge also includes a real-robot demonstration.

Launch file: `romi_control_world.launch.py`

## Challenge 2: Autonomous navigation on the elliptical track

Use the onboard camera to drive the robot around the elliptical track and complete multiple laps. Complete `track_auto_node` for this task. The challenge also includes a physical track and a real-robot demonstration.

Launch file: `romi_control_elliptical_track.launch.py`

## Challenge 3: Localization with ArUco markers

Estimate the robot pose in the 5 m × 3 m ArUco field. Create an ArUco pose estimation node and an EKF node that fuses wheel odometry with the marker pose. Test the localization from a random start pose and under wheel slip.

Launch file: `romi_control_aruco.launch.py`
