#include "application.h"
#include "cmd_response.h"

#include <Romi32U4.h>
#include <PololuRPiSlave.h>

#include <math.h>
#include <string.h>  // For memset

// I2C Slave
PololuRPiSlave<struct Data, 25> i2c_slave;

/*
Robot state (x, y, yaw) are stored as double values in meters. The avr compiler
doesn't support float, double values printf, sprint, scanf & sscanf function.
All float, double values are multiplied by 1000.0 and converted to integer for
transmission to host. Similarly host transmits pose data as integer
(multiplied by 1000). These values are converted to float, double by
dividing with 1000.0. Velocity commands are encoder ticks per 25 ms
control sample.
*/

// Control loop timing and robot physical parameters
#define DELAY_MS 25                                    // PID loop runs at 40Hz (every 25ms)
constexpr double kWheelDiameter = 0.07;                // Wheel diameter in meters
constexpr double kDistanceBetweenWheels = 0.14;        // Wheelbase width in meters
constexpr uint32_t kEncoderTicksPerRotation = 1440;    // Encoder resolution
constexpr int16_t kMaxWheelTicksPerSample = 50;        // Matches previous motor command limit
constexpr unsigned long kBatteryPeriodMs = 1000;       // Refresh cached battery voltage every 1 s

// Convert encoder ticks to linear distance traveled
double ticksToDistance(const double enc_ticks) {
  return (kWheelDiameter*M_PI/kEncoderTicksPerRotation)*enc_ticks;
}

// Convert encoder tick difference (left-right) to rotation angle
double ticksToAngle(const double enc_ticks) {
  return ticksToDistance(enc_ticks)/kDistanceBetweenWheels;
}

// Constrain value to specified range
int16_t clampTicks(const int32_t val) {
  if (val < -kMaxWheelTicksPerSample) {
    return -kMaxWheelTicksPerSample;
  }
  if (val > kMaxWheelTicksPerSample) {
    return kMaxWheelTicksPerSample;
  }
  return static_cast<int16_t>(val);
}

// Initialize motor controllers with calibrated velocity PID parameters
Application::Application()
  : curr_yaw(0.0),
    curr_pos{0.0, 0.0},
    origin_yaw(0.0),
    origin_pos{0.0, 0.0},
    cmd_left(0),
    cmd_right(0),
    prev_battery_ms(0),
    battery_mv(0),
    left_motor(MotorType::LEFT, 0.1613f, 12.9032f, 0.0f),
    right_motor(MotorType::RIGHT, 0.1613f, 12.9032f, 0.0f) {}

// Setup hardware and initialize robot state
void Application::init() {
  Romi32U4Buzzer::playNote(NOTE_C(4), 200, 15);  // Startup beep
  Serial.begin(115200);
  prev_time_ms = 0;
  loop_count_last_hb = 0;
  loop_count = 0;
  loop_halt_count = 1000/DELAY_MS;
  left_motor.setTargetVelocity(0.0f);
  right_motor.setTargetVelocity(0.0f);
  i2c_slave.init(20);
  Romi32U4Encoders::init();
  left_motor.init();
  right_motor.init();
  resetState();
  battery_mv = readBatteryMillivolts();
  prev_battery_ms = millis();
  memset(&i2c_slave.buffer, 0, sizeof(Data));
}

// Main control loop: processes commands and tracks the latest velocity command
void Application::loop() {
  // Check for I2C commands (non-blocking)
  const char cmd = getCommand();
  switch (cmd) {
    case 's':  // Get robot status
      getStatus();
      break;
    case 'v':  // Set velocity command
      setVelocity();
      break;
    case 'o':  // Set start orientation
      setOrigin();
      break;
    case 'r':  // Reset robot state
      reset();
      break;
  }

  // Rate limiting: only run control loop at fixed frequency
  unsigned long curr_time_ms = millis();
  unsigned long diff_ms = curr_time_ms - prev_time_ms;
  if (diff_ms < DELAY_MS) {
    return;
  }
  prev_time_ms = curr_time_ms;
  updateBatteryCache(curr_time_ms);

  ++loop_count;
  ++loop_count_last_hb;
  // Safety: stop motors if no heartbeat from host
  if (loop_count_last_hb > loop_halt_count) {
    cmd_left = 0;
    cmd_right = 0;
    stopMotors();
    return;
  }

  float dt = ((float)diff_ms)/1000.0f;  // Time delta in seconds
  applyVelocityCommand();

  // Run motor velocity PIDs
  int16_t v_left, pwm_left;
  left_motor.runPIDLoop(dt, v_left, pwm_left);
  int16_t v_right, pwm_right;
  right_motor.runPIDLoop(dt, v_right, pwm_right);

  // Update odometry (dead reckoning from encoder values)
  double dist = ticksToDistance((v_left + v_right)/2.0);  // Average distance
  curr_yaw += ticksToAngle(v_right - v_left);              // Differential rotation
  curr_pos.x += (dist*cos(curr_yaw));
  curr_pos.y += (dist*sin(curr_yaw));
}

void Application::applyVelocityCommand() {
  left_motor.setTargetVelocity(cmd_left);
  right_motor.setTargetVelocity(cmd_right);
}

void Application::stopMotors() {
  left_motor.setTargetVelocity(0.0f);
  right_motor.setTargetVelocity(0.0f);
  left_motor.stop();
  right_motor.stop();
}

void Application::updateBatteryCache(const unsigned long curr_time_ms) {
  if ((curr_time_ms - prev_battery_ms) >= kBatteryPeriodMs) {
    prev_battery_ms = curr_time_ms;
    battery_mv = readBatteryMillivolts();
  }
}

// Command 's': Send robot status to host (position, yaw, battery, timestamp)
void Application::getStatus() {
  loop_count_last_hb = 0;  // Reset heartbeat watchdog

  i2c_slave.buffer.resp_data.cmd = 's';
  i2c_slave.buffer.resp_data.cmd_id = i2c_slave.buffer.cmd_data.cmd_id;

  Status& status = i2c_slave.buffer.resp_data.data.status;
  status.x = static_cast<int32_t>(1000*curr_pos.x);
  status.y = static_cast<int32_t>(1000*curr_pos.y);
  status.yaw = static_cast<int32_t>(1000*curr_yaw);
  status.battery_mv = battery_mv;
  status.reserved = 0;
  status.time_stamp = static_cast<uint32_t>(prev_time_ms);
  i2c_slave.finalizeWrites();
}

// Command 'v': Store the latest velocity command. New commands replace the old one.
// Format: left(ticks/sample), right(ticks/sample)
void Application::setVelocity() {
  loop_count_last_hb = 0;  // Reset heartbeat watchdog
  cmd_left = clampTicks(i2c_slave.buffer.cmd_data.data.velocity.left);
  cmd_right = clampTicks(i2c_slave.buffer.cmd_data.data.velocity.right);

  i2c_slave.buffer.resp_data.cmd = 'v';
  i2c_slave.buffer.resp_data.cmd_id = i2c_slave.buffer.cmd_data.cmd_id;
  i2c_slave.buffer.resp_data.data.velocity.left = i2c_slave.buffer.cmd_data.data.velocity.left;
  i2c_slave.buffer.resp_data.data.velocity.right = i2c_slave.buffer.cmd_data.data.velocity.right;
  i2c_slave.finalizeWrites();
}

// Command 'o': Set and store start position and yaw. Format: x(mm), y(mm), yaw(mrad)
void Application::setOrigin() {
  loop_count_last_hb = 0;  // Reset heartbeat watchdog
  origin_pos.x = static_cast<double>(i2c_slave.buffer.cmd_data.data.origin.x)/1000.0;
  origin_pos.y = static_cast<double>(i2c_slave.buffer.cmd_data.data.origin.y)/1000.0;
  origin_yaw = static_cast<double>(i2c_slave.buffer.cmd_data.data.origin.yaw)/1000.0;
  curr_pos = origin_pos;
  curr_yaw = origin_yaw;

  i2c_slave.buffer.resp_data.cmd = 'o';
  i2c_slave.buffer.resp_data.cmd_id = i2c_slave.buffer.cmd_data.cmd_id;
  i2c_slave.buffer.resp_data.data.origin.x = i2c_slave.buffer.cmd_data.data.origin.x;
  i2c_slave.buffer.resp_data.data.origin.y = i2c_slave.buffer.cmd_data.data.origin.y;
  i2c_slave.buffer.resp_data.data.origin.yaw = i2c_slave.buffer.cmd_data.data.origin.yaw;
  i2c_slave.finalizeWrites();
}

void Application::resetState() {
  curr_pos = origin_pos;
  curr_yaw = origin_yaw;
  cmd_left = 0;
  cmd_right = 0;
  stopMotors();
}

// Command 'r': Restore stored origin pose and stop
void Application::reset() {
  loop_count_last_hb = 0;  // Reset heartbeat watchdog
  resetState();

  i2c_slave.buffer.resp_data.cmd = 'r';
  i2c_slave.buffer.resp_data.cmd_id = i2c_slave.buffer.cmd_data.cmd_id;
  i2c_slave.finalizeWrites();
}

char Application::getCommand() {
  i2c_slave.updateBuffer();
  const auto& buffer = i2c_slave.buffer;
  return (buffer.cmd_data.cmd_id == buffer.resp_data.cmd_id)?'\n':buffer.cmd_data.cmd;
}
