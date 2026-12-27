# romi_diff_drive

ROS 2 Humble C++ node that drives a Pololu Romi 32U4 as a differential-drive robot. The node talks to `velocity_control_i2c` firmware over I2C, converts `cmd_vel` into left and right wheel commands, and publishes odometry, TF, joint states, and diagnostics.

## Overview

`romi_diff_drive` is the host-side controller for the Romi. Firmware owns the 40 Hz PID loop and encoder odometry. This node:

- Subscribes to `cmd_vel` and stores the latest Twist
- Converts body velocity into left and right encoder ticks per 25 ms sample
- Sends `'v'` when the wheel ticks change, not on every cycle
- Polls firmware status at 20 Hz and publishes pose, heading, and battery voltage
- Accepts `initialpose` and writes that pose to firmware as the origin
- Stops the wheels if `cmd_vel` is older than 0.5 s
- Stops the wheels when the node exits

Each `'v'` command replaces the previous one. The node keeps the latest Twist only.

## Hardware and firmware

- Pololu Romi 32U4 with 70 mm wheels
- Raspberry Pi as I2C master (`/dev/i2c-1`, slave address 20 / `0x14`)
- Firmware: `arduino/velocity_control_i2c`

Upload `velocity_control_i2c` before running this node. Firmware details, wiring, and the I2C protocol are in that sketch's README.

## Topics

| Direction | Topic | Type | Notes |
|---|---|---|---|
| Subscribe | `cmd_vel` | `geometry_msgs/msg/Twist` | Uses `linear.x` (m/s) and `angular.z` (rad/s) |
| Subscribe | `initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | RViz 2D Pose Estimate topic |
| Publish | `odom` | `nav_msgs/msg/Odometry` | Frame `odom` → `base_link` |
| Publish | `/tf` | `tf2_msgs/msg/TFMessage` | Same `odom` → `base_link` transform |
| Publish | `joint_states` | `sensor_msgs/msg/JointState` | `left_wheel_joint`, `right_wheel_joint` |
| Publish | `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | I2C status and battery voltage |

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `i2c_device` | `/dev/i2c-1` | Linux I2C device |
| `i2c_address` | `20` | Firmware I2C slave address |

Robot geometry, firmware timing, and control rates are compile-time constants in `src/romi_diff_drive.cpp`.

## Robot and control constants

| Constant | Value |
|---|---|
| Wheel radius | 0.035 m |
| Wheelbase | 0.14 m |
| Encoder resolution | 1440 ticks/rev |
| Firmware sample period | 0.025 s (40 Hz) |
| Max wheel command | ±50 ticks/sample (~0.305 m/s) |
| Host I2C rate | 20 Hz |
| `cmd_vel` timeout | 0.5 s |

## Control loop

Every 50 ms the node:

1. Uses the latest Twist if it arrived within 0.5 s, otherwise commands zero
2. Converts Twist to wheel speeds:

```text
left_m_s  = linear.x - angular.z * (wheelbase / 2)
right_m_s = linear.x + angular.z * (wheelbase / 2)
ticks     = round(wheel_m_s * 0.025 / meters_per_tick)
```

3. Clamps each wheel command to ±50 ticks/sample
4. Sends `'v'` only if the ticks changed, a previous send failed, or I2C was reopened
5. Sends `'s'` and, if status is valid, publishes `odom`, TF, and `joint_states`
6. Always publishes `diagnostics`

Firmware keeps applying the last `'v'` command. The 20 Hz `'s'` poll is the heartbeat that keeps the firmware watchdog clear.

Firmware pose is millimeters and milliradians. The node divides those values by 1000 and wraps yaw to `[-pi, pi]`. Linear and angular odometry twists come from successive pose samples. Wheel joint angles are integrated from the same body motion.

`initialpose` extracts yaw from the quaternion, converts `x`, `y`, and yaw to millimeters and milliradians, and sends `'o'`. Firmware stores that origin and sets the current pose to it.

The node does not send firmware `'r'`. Reset remains a firmware command that restores the stored origin.

## Safety

- If `cmd_vel` stops for more than 0.5 s, the node sends zero wheel ticks once. Firmware then holds that stop command.
- The 20 Hz `'s'` poll keeps the 1 s firmware watchdog clear while the node is running.
- Firmware stops the motors if it receives no I2C command for about 1 s.
- After an I2C reconnect the node resends the current wheel ticks, because the watchdog may have stopped the motors.
- On shutdown the node sends zero velocity, then closes I2C.

Publish `cmd_vel` faster than 2 Hz. `ros2 topic pub` defaults to 1 Hz, which is slower than the 0.5 s timeout and makes the robot start, stop, and start again.

## Diagnostics

**I2C**

- `OK` / `Firmware status OK` when the required `'v'` send, if any, and `'s'` both succeed
- `ERROR` / `I2C communication failed` otherwise
- `left_ticks` and `right_ticks` are the current wheel commands, not measured encoder deltas

**Battery**

Firmware caches battery voltage every 1 s. The node reports `voltage_mv` from the latest status, or the last good value if I2C failed.

| Voltage | Level |
|---|---|
| no reading yet | `STALE` |
| below 6000 mV | `ERROR` |
| below 7000 mV | `WARN` |
| otherwise | `OK` |

## File structure

```text
romi_diff_drive/
  README.md
  package.xml
  CMakeLists.txt
  src/
    cmd_response.h          Packed I2C command/response structs
    i2c_slave.h/.cpp        PololuRPiSlave host protocol
    romi_diff_drive.cpp     ROS 2 node
```

`cmd_response.h` must stay packed and match the firmware layout. Static asserts check `CommandData` (14 bytes), `Status` (20 bytes), and `Data` (36 bytes).

## Build

On a WSL or Linux host, install the ARM cross compilers once if they are not already present:

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake gcc-aarch64-linux-gnu g++-aarch64-linux-gnu
```

Then cross-compile after the ARM sysroot exists:

```bash
cd ros2_ws
./cross_compile_ros2_ws.sh
```

The binary is written to:

```text
ros2_ws/build_pi/romi_diff_drive/romi_diff_drive
```

Create the folder `robotics_with_romi` in the Pi home directory. Copy the ARM binary into that folder. The launch scripts mount that directory at `/ros2_ws`. Copy the launch scripts to the Pi home directory. From `ros2_ws` on the host:

```bash
ssh pi@<PI_IP> 'mkdir -p ~/robotics_with_romi'
scp build_pi/romi_diff_drive/romi_diff_drive pi@<PI_IP>:~/robotics_with_romi/romi_diff_drive
scp ../ros2_arm_docker/launch_node.sh ../ros2_arm_docker/launch_docker_shell.sh ../ros2_arm_docker/launch_teleop_joystick.sh ../ros2_arm_docker/launch_teleop_keyboard.sh pi@<PI_IP>:~/
ssh pi@<PI_IP> 'chmod +x ~/robotics_with_romi/romi_diff_drive ~/launch_node.sh ~/launch_docker_shell.sh ~/launch_teleop_joystick.sh ~/launch_teleop_keyboard.sh'
```

## Run

On the Pi, confirm the firmware is visible:

```bash
sudo i2cdetect -y 1
```

Address `0x14` should appear.

Start the node on the Pi:

```bash
cd ~
./launch_node.sh /ros2_ws/romi_diff_drive
```

Override I2C settings if needed:

```bash
./launch_node.sh /ros2_ws/romi_diff_drive --ros-args -p i2c_device:=/dev/i2c-1 -p i2c_address:=20
```

`launch_node.sh` passes `/dev/i2c-1` into the container and adds the host `i2c` group, so the node can open the bus as a non-root user. Copy the script again after updating `launch_node.sh`.

To drive with a game controller or the keyboard, start one teleop script. Each script launches `romi_diff_drive` together with the matching teleop nodes:

```bash
cd ~
./launch_teleop_joystick.sh
./launch_teleop_keyboard.sh
```

Joystick and keyboard setup, controls, and checks are in [`../../ros2_arm_docker/TELEOP.md`](../../ros2_arm_docker/TELEOP.md).

## Example commands

Run these in a second Pi terminal, inside `./launch_docker_shell.sh`, while `romi_diff_drive` is running.

Drive forward at 0.2 m/s. Use a rate above the 0.5 s timeout:

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
```

Stop:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Inspect state:

```bash
ros2 topic echo /odom
ros2 topic echo /diagnostics
ros2 topic echo /joint_states
```

Set the origin from the command line, matching RViz `initialpose`:

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: 'odom'}, pose: {pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

## Notes

- Commands above about 0.305 m/s are clamped by the ±50 ticks/sample limit.
- `cmd_vel` uses only `linear.x` and `angular.z`. Other Twist fields are ignored.
- `initialpose` uses `x`, `y`, and yaw. Covariance is ignored.
- Odometry is published only after a successful status read. Diagnostics still publish on I2C failure.
