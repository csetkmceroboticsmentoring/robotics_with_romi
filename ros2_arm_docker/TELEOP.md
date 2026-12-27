# Teleop for Romi

Drive the Romi with a Bluetooth game controller or with the keyboard. Both launch scripts start `romi_diff_drive`, which sends wheel commands to the robot over I2C.

- Joystick: `./launch_teleop_joystick.sh`
- Keyboard: `./launch_teleop_keyboard.sh`

These instructions match a Nintendo Switch Pro Controller on the Pi Zero 2 W. The same ROS 2 joystick nodes work with other pads after the axis numbers are checked.

![Romi ROS 2 joystick teleop](romi_ros2_teleop.gif)

## Shared setup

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
scp ../ros2_arm_docker/launch_teleop_joystick.sh ../ros2_arm_docker/launch_teleop_keyboard.sh ../ros2_arm_docker/launch_docker_shell.sh pi@<PI_IP>:~/
ssh pi@<PI_IP> 'chmod +x ~/robotics_with_romi/romi_diff_drive ~/launch_teleop_joystick.sh ~/launch_teleop_keyboard.sh ~/launch_docker_shell.sh'
```

Rebuild and copy the node again after any change to `romi_diff_drive`. Copy the scripts again after a script change.

The container mounts `$HOME/robotics_with_romi` at `/ros2_ws`. `romi_diff_drive` stops the wheels if `/cmd_vel` is older than 0.5 s.

## Joystick teleop

The controller publishes `/joy`. `teleop_twist_joy` converts that to `/cmd_vel`.

### One-time joystick setup

#### Bluetooth on the Pi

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

#### Keep the Pro Controller on hid-generic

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

#### Docker image for joystick teleop

The Pi image must include `ros-humble-joy` and `ros-humble-teleop-twist-joy`. Rebuild and reload the image after those packages are added to the Dockerfile.

`launch_docker_shell.sh` mounts `/dev/input` and adds the host `i2c` and `input` groups.

### Daily joystick launch

1. Turn on the controller and confirm it is connected:

```bash
bluetoothctl connect 98:B6:E9:B5:28:9A
ls -l /dev/input/js0
```

2. From the Pi shell, start teleop:

```bash
cd ~
./launch_teleop_joystick.sh
```

`launch_teleop_joystick.sh` starts one container and launches `joy_node`, `teleop_twist_joy`, and `romi_diff_drive`. The default drive-node path is `/ros2_ws/romi_diff_drive`. Pass another path if the binary lives elsewhere:

```bash
./launch_teleop_joystick.sh /ros2_ws/romi_diff_drive
```

Press Ctrl+C to stop all three nodes.

`require_enable_button` is false, so the sticks drive without holding a button. The default `teleop-launch.py` uses the PS3 config, which requires enable button 8 and does not match this Pro Controller.

To start the nodes by hand instead, use `./launch_docker_shell.sh` and run each node in its own container shell.

### Joystick controls

| Input | Axis / scale | Robot motion |
|---|---|---|
| Left stick vertical | axis 1, `scale_linear.x = 0.25` | Forward / reverse, up to 0.25 m/s |
| Left stick horizontal | axis 0, `scale_angular.yaw = 1.5` | Turn, up to 1.5 rad/s |

The firmware clamps wheel speed near 0.305 m/s. Raise `scale_angular.yaw` if turning still feels slow. Lower it if the robot turns too sharply.

`joy_node` republishes at 20 Hz, so joystick teleop stays inside the 0.5 s `/cmd_vel` timeout while it is running.

## Keyboard teleop

`teleop_twist_keyboard` reads keys from the terminal and publishes a Twist. The Humble node publishes only when a key is pressed, so `launch_teleop_keyboard.sh` also starts a small hold node. That node republishes the last command on `/cmd_vel` at 10 Hz, which keeps the robot moving until you tap stop.

Keyboard teleop needs an interactive Pi shell. It does not need a game controller or `/dev/input/js0`.

The Pi image must include `ros-humble-teleop-twist-keyboard`. That package is already listed in the Dockerfile.

### Daily keyboard launch

From the Pi shell:

```bash
cd ~
./launch_teleop_keyboard.sh
```

The default drive-node path is `/ros2_ws/romi_diff_drive`. Pass another path if the binary lives elsewhere:

```bash
./launch_teleop_keyboard.sh /ros2_ws/romi_diff_drive
```

Press Ctrl+C to stop teleop.

Starting speed is 0.25 m/s and starting turn rate is 1.5 rad/s, matching joystick teleop. Override them with `LINEAR_SCALE` and `ANGULAR_SCALE`.

### Keyboard controls

The node uses the standard `teleop_twist_keyboard` layout. It works best with a US keyboard.

| Key | Robot motion |
|---|---|
| `i` | Forward |
| `,` | Reverse |
| `j` | Turn left |
| `l` | Turn right |
| `u` / `o` | Forward and turn |
| `m` / `.` | Reverse and turn |
| `k` or space | Stop |
| `q` / `z` | Increase / decrease both speeds by 10% |
| `w` / `x` | Increase / decrease linear speed by 10% |
| `e` / `c` | Increase / decrease turn rate by 10% |

Tap a move key to start. The command stays latched until you tap another key. Tap `k` or space to stop. Holding a key is optional; terminal key repeat just resends the same command.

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
The teleop publisher is not running. Restart the matching launch script, or start the teleop nodes by hand.

**Robot does not move, `/joy` axes change, `/cmd_vel` stays zero**  
The enable button is still required. Relaunch `teleop_node` with `require_enable_button:=false`.

**Robot does not move, `/cmd_vel` is non-zero**  
Check `/diagnostics`. I2C must report `Firmware status OK`.

**Keyboard teleop starts, then keys do nothing**  
Run the script from an interactive terminal. The container needs a TTY so `teleop_twist_keyboard` can read stdin.

**A teleop launch script reports the drive node is missing**  
Build `romi_diff_drive` and copy it to `~/robotics_with_romi/romi_diff_drive` on the Pi.
