# Velocity Control - Arduino Sketch (I2C Version)

Differential-drive velocity control for the Pololu Romi 32U4 robot, communicating over **I2C** with a Raspberry Pi. This firmware is intended as the low-level controller for a ROS 2 velocity-control node.

## Overview

This Arduino sketch enables the Romi robot to:
- Receive the latest left and right wheel velocities in encoder ticks over **I2C**
- Track those wheel velocities with PID control
- Integrate encoder odometry and report pose
- Set a start pose (`x`, `y`, `yaw`)
- Report cached battery voltage in status, refreshed every 1 second
- Stop if the host stops sending commands

Each new `'v'` command replaces the previous one. The ROS 2 node converts `cmd_vel` into left and right encoder ticks per sample before sending them.

## Hardware Requirements

- **Pololu Romi 32U4 Control Board**
- **Romi Chassis** with motors and encoders
- **Wheels**: 70mm diameter (default Romi wheels)
- **Raspberry Pi** (as I2C master) - connected via I2C bus
- **I2C Connection**: SDA and SCL pins connected between Romi and Raspberry Pi
- **USB Cable** for programming (I2C is used for runtime communication)

## Features

### Motion Control
- **Velocity Command**: Host sends left and right wheel velocities in encoder ticks per 25 ms sample
- **Velocity Control**: Individual wheel velocity control with PID feedback
- **Latest-command tracking**: The newest velocity is applied immediately

### Communication
- **I2C Protocol**: Binary communication using PololuRPiSlave library
- **I2C Address**: Default address 20 (configurable in `slave.init(20)`)
- **Shared Memory Buffer**: Uses structured data format for efficient communication
- **Command ID Tracking**: Each command includes a `cmd_id` to track command/response pairs and prevent duplicate processing
- **Command Types**:
  - `v`: Set velocity (`left` and `right` wheel speeds in encoder ticks per sample)
  - `o`: Set start pose (`x`, `y` in mm, `yaw` in mrad)
  - `s`: Get robot status (position, heading, battery voltage, timestamp)
  - `r`: Restore the stored origin pose, clear velocity commands, and stop
- **Binary Format**: Pose values transmitted as integers multiplied by 1000. Velocity values are encoder ticks per sample.
- **Designed for Raspberry Pi / ROS 2**: Host should republish the current velocity and poll status faster than the 1 s watchdog

## Control Algorithm

1. **Receive velocity**: Store the latest left and right encoder tick commands
2. **Velocity PID**: Each wheel tracks its commanded tick rate using encoder feedback
3. **Odometry**: Integrate encoder deltas into `x`, `y`, and `yaw`

### Default PID Gains

**Velocity PID** (Per-wheel motor control):
- Kp = 0.1613
- Ki = 12.9032
- Kd = 0.0

**Note**: This I2C version does not support runtime PID parameter updates. PID gains are fixed at compile time.

## Robot Parameters

| Parameter | Value | Unit |
|-----------|-------|------|
| Wheel Diameter | 0.07 | m |
| Wheelbase | 0.14 | m |
| Encoder Resolution | 1440 | ticks/rotation |
| Control Frequency | 40 | Hz (25ms period) |
| Max wheel command | 50 | ticks/sample (~0.305 m/s) |

## File Structure

```
velocity_control_i2c/
├── velocity_control_i2c.ino     # Main sketch (setup/loop)
├── application.h/cpp            # Application logic and I2C communication
├── motor_with_encoder.h/cpp     # Motor control with encoder feedback
├── pid_control.h/cpp            # PID controller implementation
└── cmd_response.h               # I2C command/response data structures
```

## Installation

1. **Install Arduino IDE** (1.8.x or 2.x)
2. **Install Pololu Romi 32U4 Board Support**:
   - In Arduino IDE: File → Preferences
   - Add to "Additional Boards Manager URLs":
     ```
     https://files.pololu.com/arduino/package_pololu_index.json
     ```
   - Tools → Board → Boards Manager → Search "Pololu" → Install

3. **Select Board**:
   - Tools → Board → Pololu A-Star 32U4 → Pololu Romi 32U4

4. **Upload Sketch**:
   - Open `velocity_control_i2c.ino`
   - Click Upload button (or Ctrl+U)
   - **Note**: After uploading, disconnect USB if using I2C for runtime communication

## Usage

### Basic Operation

1. **Upload sketch** to Romi robot
2. **Connect I2C** between Romi and Raspberry Pi:
   - Connect SDA (data) and SCL (clock) pins
   - Ensure proper pull-up resistors (usually on Raspberry Pi)
   - Connect ground between both devices
3. **Configure I2C on Raspberry Pi**:
   - Enable I2C interface: `sudo raspi-config` → Interface Options → I2C → Enable
   - Verify I2C device: `ls /dev/i2c-*` (should show `/dev/i2c-1` on most Pi models)
4. **Run the ROS 2 velocity-control node** on the Pi. The node should:
   - Subscribe to `cmd_vel`
   - Convert Twist to left/right wheel speeds
   - Send the latest `'v'` command over I2C
   - Poll `'s'` status and publish odometry
   - Send `'o'` when a start pose is known

### I2C Connection Setup

**Physical Connections:**
- **SDA**: Connect Romi's SDA pin to Raspberry Pi's SDA (GPIO 2, pin 3)
- **SCL**: Connect Romi's SCL pin to Raspberry Pi's SCL (GPIO 3, pin 5)
- **GND**: Connect ground between Romi and Raspberry Pi
- **VCC**: Ensure both devices share common power ground (Romi powered separately)

**I2C Address:**
- Default I2C slave address: **20** (set in `slave.init(20)` in `application.cpp`)
- To change address, modify `application.cpp` and re-upload

**Verifying I2C Connection:**
```bash
# On Raspberry Pi, scan for I2C devices
sudo i2cdetect -y 1

# Should show device at address 0x14 (20 in decimal)
```

### I2C Communication Protocol

**Protocol**: PololuRPiSlave library (index-based I2C communication)  
**I2C Address**: 20 (0x14 in hexadecimal)  
**Format**: Binary structured data (shared memory buffer). Host code should pack these structs (`#pragma pack(1)` or equivalent) so field offsets match the AVR layout.

#### Data Structures

Pose data is transmitted as integers multiplied by 1000. Velocity data is encoder ticks per 25 ms sample:

**Velocity Command** (`cmd='v'`):
```cpp
struct Velocity {
  int32_t left;   // Left wheel velocity in encoder ticks per sample
  int32_t right;  // Right wheel velocity in encoder ticks per sample
};
```

**Start Pose Command** (`cmd='o'`):
```cpp
struct Origin {
  int32_t x;    // X position in millimeters
  int32_t y;    // Y position in millimeters
  int32_t yaw;  // Heading in milliradians
};
```

**Status Response** (`cmd='s'`):
```cpp
struct Status {
  int32_t x;            // Position X in millimeters
  int32_t y;            // Position Y in millimeters
  int32_t yaw;          // Heading in milliradians
  uint16_t battery_mv;  // Battery voltage in millivolts
  uint16_t reserved;    // Alignment padding
  uint32_t time_stamp;  // Timestamp in milliseconds
};
```

**Command/Response Tracking:**
```cpp
struct CommandData {
  char cmd;               // Command character ('s', 'v', 'o', 'r')
  uint8_t cmd_id;         // Command ID for tracking (incremented by host)
  union CommandUnion {
    Origin origin;
    Velocity velocity;
  } data;
};

struct ResponseData {
  char cmd;               // Echo of command character
  uint8_t cmd_id;         // Echo of command ID (matches request)
  union ResponseUnion {
    Status status;
    Origin origin;
    Velocity velocity;
  } data;
};
```

#### Commands (Host → Robot via I2C)

**Command 'v'**: Set velocity
- **Format**: Binary velocity structure with `cmd_id` for tracking
- **left, right**: wheel speeds in encoder ticks per 25 ms sample
- **Behavior**: Replaces the previous velocity command immediately
- **Range**: Firmware clamps each wheel command to ±50 ticks/sample
- **Example**: Command both wheels at 20 ticks/sample:
  - Host writes: `cmd='v'`, `cmd_id=<unique_id>`, `data.velocity.left=20`, `data.velocity.right=20`
- **Response**: Echo of velocity with matching `cmd_id`

**Command 'o'**: Set start pose
- **Format**: Binary origin structure with `cmd_id` for tracking
- **x, y, yaw**: millimeters and milliradians (transmitted as int32_t, value × 1000)
- **Action**: Stores the origin and sets the current odometry pose to that origin. Does not change the current velocity command
- **Response**: Echo of origin with matching `cmd_id`

**Command 's'**: Get robot status
- **Format**: Command byte with `cmd_id` for tracking
- **Response**: Status structure with position, heading, cached battery voltage, and timestamp
- **Example Response**:
  - `x=450` (450 mm), `y=280` (280 mm), `yaw=1570` (1.57 rad), `battery_mv=7400`, `time_stamp=12500`

**Command 'r'**: Reset robot state
- **Format**: Command byte with `cmd_id` for tracking
- **Action**: Restores pose to the stored origin, clears left/right velocity commands, and stops the motors. Until `'o'` is sent, the origin is `(0, 0, 0)`
- **Command ID**: Used to track command/response pairs

#### ROS 2 Mapping

A ROS 2 diff-drive velocity node converts `cmd_vel` to wheel speeds, then to encoder ticks per sample:

```
left_m_s  = linear.x - angular.z * (wheelbase / 2)
right_m_s = linear.x + angular.z * (wheelbase / 2)
ticks     = wheel_m_s * 0.025 * 1440 / (0.07 * pi)
```

| ROS 2 | Firmware |
|---|---|
| Left wheel ticks/sample | `'v'` `left` |
| Right wheel ticks/sample | `'v'` `right` |
| Initial pose / localization | `'o'` with `x`, `y`, `yaw` × 1000 |
| `nav_msgs/Odometry` | `'s'` pose fields ÷ 1000 |
| Battery state | `'s'` `battery_mv` |

The ROS 2 node should send the current velocity periodically, or poll status, at least once per second so the watchdog does not stop the robot.

#### Safety Watchdog

The sketch includes a safety watchdog that stops the robot if no commands are received for 1 second (40 control loops). This prevents runaway behavior when I2C connection is lost.

**To disable watchdog (for testing only):**
- Comment out the watchdog check in `application.cpp`
- Re-upload the sketch
- **Remember to re-enable it for normal use!**

**Note**: The watchdog is reset whenever any command is received (`loop_count_last_hb = 0`).

## Tuning PID Parameters

### Velocity PID (Motor Control)
Tuned using motor characterization data (`pwm_to_enc_ticks` Arduino sketch) and system identification:
- **Kp = 0.1613**: Provides responsive velocity tracking
- **Ki = 12.9032**: Eliminates steady-state error
- **Kd = 0.0**: Not needed for this motor model

### Manual Tuning Tips (if needed)

If you modify robot parameters (different wheels, weight, etc.), you may need to retune:

1. Start with Kp only, set Ki and Kd to 0
2. Increase Kp until system oscillates
3. Add small Kd to reduce oscillations
4. Test with various velocity commands

**Better approach**: Use the simulation tools in `wheel_models/` to tune velocity PID gains before deploying to hardware.

## Dependencies

Required libraries (included with Pololu Romi 32U4 board support):
- **Romi32U4**: Motor, encoder, and battery functions
- **Arduino.h**: Standard Arduino functions
- **PololuRPiSlave**: I2C communication library (included with Romi board support)

**PololuRPiSlave Library:**
- Provides index-based I2C protocol for efficient communication
- Uses shared memory buffer structure for command/response data
- Handles I2C slave mode on Arduino (Raspberry Pi acts as master)
- Library documentation: [PololuRPiSlave Arduino Library](https://github.com/pololu/pololu-rpi-slave-arduino-library)

## Performance

- **Control Loop**: 40 Hz (25ms period)
- **Typical linear speed**: up to ~0.3 m/s with the current tick clamp
- **Turn Radius**: Differential drive (can turn in place)

## Notes

- Battery readings below 5500 mV may be inaccurate, as documented by `readBatteryMillivolts()`.
- Firmware samples battery voltage at startup and then every 1 second. `'s'` reports the cached value.
