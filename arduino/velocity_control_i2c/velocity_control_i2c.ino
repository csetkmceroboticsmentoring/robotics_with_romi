/**
 * Velocity Control Robot Firmware (I2C)
 *
 * Differential-drive velocity control for the Pololu Romi 32U4.
 * The Raspberry Pi sends the latest left and right wheel velocities in
 * encoder ticks per sample over I2C.
 * Firmware tracks those commands with per-wheel PID controllers and reports
 * odometry, heading, and battery voltage.
 */

#include "application.h"

Application app;

// Initialize application (motors, encoders, communication)
void setup() {
  app.init();
}

// Main control loop (runs at ~40Hz)
void loop() {
  app.loop();
}
