# Joystick teleop for Romi

Drive the Romi with a Bluetooth game controller. The controller publishes `/joy`. `teleop_twist_joy` converts that to `/cmd_vel`. `romi_diff_drive` sends the wheel commands to the robot over I2C.

These instructions match a Nintendo Switch Pro Controller on the Pi Zero 2 W. The same ROS 2 nodes work with other pads after the axis numbers are checked.

![Romi ROS 2 joystick teleop](romi_ros2_teleop.gif)

## One-time setup

### Bluetooth on the Pi

Run these on the Pi host, outside Docker.

If `bluetoothctl` reports `NotReady`, unblock and restart Bluetooth:

```bash
sudo rfkill unblock bluetooth
sudo systemctl restart bluetooth
```

Pair the controller:

```bash
bluetoothctl
```

```text
power on
agent on
scan on
pair 98:B6:E9:B5:28:9A
trust 98:B6:E9:B5:28:9A
connect 98:B6:E9:B5:28:9A
scan off
quit
```

Replace the MAC address with the address from `scan on`. The Pro Controller appears as `Pro Controller`.

### Keep the Pro Controller on hid-generic

`hid_nintendo` can time out on this Bluetooth link and leave no joystick device. Blacklist it so `hid-generic` keeps the controller:

```bash
echo 'blacklist hid_nintendo' | sudo tee /etc/modprobe.d/blacklist-hid-nintendo.conf
sudo modprobe -r hid_nintendo
```

Reconnect the controller, then confirm the joystick device exists:

```bash
bluetoothctl connect 98:B6:E9:B5:28:9A
ls -l /dev/input/js0
```

### Docker image and container launch

The Pi image must include `ros-humble-joy` and `ros-humble-teleop-twist-joy`. Rebuild and reload the image after those packages are added to the Dockerfile.

`launch_docker_shell.sh` mounts `/dev/input` and adds the host `i2c` and `input` groups. Create the folder `robotics_with_romi` in the Pi home directory. Copy `launch_teleop.sh` and `launch_docker_shell.sh` to the Pi home directory before launching. The container mounts `$HOME/robotics_with_romi` at `/ros2_ws`.

### Build and copy `romi_diff_drive`

Build the drive node on a WSL or Linux host, then copy the ARM binary to the Pi. Teleop cannot start until that executable is in place.

On WSL or Linux, after the ARM sysroot exists:

```bash
cd ros2_ws
./cross_compile_ros2_ws.sh
```

The binary is written to:

```text
ros2_ws/build_pi/romi_diff_drive/romi_diff_drive
```

Create the folder `robotics_with_romi` in the Pi home directory. From `ros2_ws` on the host, copy the binary into that folder so the container sees the node as `/ros2_ws/romi_diff_drive`. Copy the teleop scripts to the Pi home directory:

```bash
ssh pi@<PI_IP> 'mkdir -p ~/robotics_with_romi'
scp build_pi/romi_diff_drive/romi_diff_drive pi@<PI_IP>:~/robotics_with_romi/romi_diff_drive
scp ../ros2_arm_docker/launch_teleop.sh ../ros2_arm_docker/launch_docker_shell.sh pi@<PI_IP>:~/
ssh pi@<PI_IP> 'chmod +x ~/robotics_with_romi/romi_diff_drive ~/launch_teleop.sh ~/launch_docker_shell.sh'
```

Rebuild and copy the node again after any change to `romi_diff_drive`. Copy the scripts again after a script change.

## Daily launch

1. Turn on the controller and confirm it is connected:

```bash
bluetoothctl connect 98:B6:E9:B5:28:9A
ls -l /dev/input/js0
```

2. From the Pi shell, start teleop:

```bash
cd ~
./launch_teleop.sh
```

`launch_teleop.sh` starts one container and launches `joy_node`, `teleop_twist_joy`, and `romi_diff_drive`. The default drive-node path is `/ros2_ws/romi_diff_drive`. Pass another path if the binary lives elsewhere:

```bash
./launch_teleop.sh /ros2_ws/romi_diff_drive
```

Press Ctrl+C to stop all three nodes.

`require_enable_button` is false, so the sticks drive without holding a button. The default `teleop-launch.py` uses the PS3 config, which requires enable button 8 and does not match this Pro Controller.

To start the nodes by hand instead, use `./launch_docker_shell.sh` and run each node in its own container shell.

## Controls

| Input | Axis / scale | Robot motion |
|---|---|---|
| Left stick vertical | axis 1, `scale_linear.x = 0.25` | Forward / reverse, up to 0.25 m/s |
| Left stick horizontal | axis 0, `scale_angular.yaw = 1.5` | Turn, up to 1.5 rad/s |

The firmware clamps wheel speed near 0.305 m/s. Raise `scale_angular.yaw` if turning still feels slow. Lower it if the robot turns too sharply.

`romi_diff_drive` stops the wheels if `/cmd_vel` is older than 0.5 s. `joy_node` republishes at 20 Hz, so teleop stays inside that timeout while it is running.

## Checks

Joystick data:

```bash
ros2 topic echo /joy
```

Velocity commands:

```bash
ros2 topic echo /cmd_vel
```

Robot pose:

```bash
ros2 topic echo /odom
```

Battery voltage:

```bash
ros2 topic echo /diagnostics
```

## Troubleshooting

**`/dev/input/js0` is missing**  
Connect the controller, keep `hid_nintendo` blacklisted, and check `dmesg | tail`. `hid-generic` should claim `Pro Controller`.

**`Permission denied` on `/dev/i2c-1`**  
Restart the container with the current `launch_docker_shell.sh`. For a one-off test, `sudo ./romi_diff_drive` also works.

**`ros2 launch teleop_twist_joy teleop-launch.py --ros-args ...` fails**  
`ros2 launch` does not take `--ros-args`. Use the `ros2 run` commands above, or pass launch arguments as `joy_config:=ps3`.

**`/cmd_vel` echo never returns**  
`teleop_node` is not running. Restart `./launch_teleop.sh`, or start `joy_node` and `teleop_node` by hand.

**Robot does not move, `/joy` axes change, `/cmd_vel` stays zero**  
The enable button is still required. Relaunch `teleop_node` with `require_enable_button:=false`.

**Robot does not move, `/cmd_vel` is non-zero**  
Check `/diagnostics`. I2C must report `Firmware status OK`.

**`launch_teleop.sh` reports the drive node is missing**  
Build `romi_diff_drive` and copy it to `~/robotics_with_romi/romi_diff_drive` on the Pi.
