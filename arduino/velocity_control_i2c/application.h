#pragma once

#include "pid_control.h"
#include "motor_with_encoder.h"

// 2D position in robot's coordinate frame (meters)
struct Position {
  double x;  // X coordinate (forward)
  double y;  // Y coordinate (left)
};

/**
 * Main application class for Romi robot velocity control.
 * The host sends the latest left and right wheel velocities in encoder
 * ticks per 25 ms sample. Firmware tracks those commands with per-wheel
 * PID controllers.
 * Odometry is integrated from encoders.
 *
 * I2C protocol: 's'=status, 'v'=velocity, 'o'=set start pose, 'r'=reset
 */
class Application {
public:
  Application();

  void init();   // Initialize hardware and reset state
  void loop();   // Main control loop (called repeatedly)

private:
  // I2C command handlers
  void getStatus();     // 's': Report robot state
  void setVelocity();   // 'v': Set left and right wheel velocity
  void setOrigin();     // 'o': Set start position and yaw
  void reset();         // 'r': Restore origin pose and stop

  char getCommand();
  void resetState();
  void stopMotors();
  void applyVelocityCommand();
  void updateBatteryCache(const unsigned long curr_time_ms);

  // Robot state
  double curr_yaw;                 // Current heading angle (radians)
  Position curr_pos;               // Current position estimate (odometry)
  double origin_yaw;               // Stored start heading (radians)
  Position origin_pos;             // Stored start position
  int16_t cmd_left;                // Commanded left wheel velocity (ticks/sample)
  int16_t cmd_right;               // Commanded right wheel velocity (ticks/sample)

  // Timing and safety watchdog
  int loop_count;                  // Total control loop iterations
  int loop_count_last_hb;          // Loops since last host communication
  int loop_halt_count;             // Max loops before safety stop
  unsigned long prev_time_ms;      // Previous loop timestamp for dt calculation
  unsigned long prev_battery_ms;   // Last battery sample timestamp
  uint16_t battery_mv;             // Cached battery voltage in millivolts

  MotorWithEncoder left_motor;     // Left wheel motor + velocity PID
  MotorWithEncoder right_motor;    // Right wheel motor + velocity PID
};
