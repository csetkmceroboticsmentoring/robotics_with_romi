#pragma once

// Minimal gamepad reader used after Qt 6 removed the Qt Gamepad module.
class Gamepad {
public:
  Gamepad();
  ~Gamepad();

  void poll();
  bool isConnected() const;
  float axisLeftY() const;
  float axisRightX() const;

private:
  void openDevice();
  void closeDevice();

  int fd_ = -1;
  bool connected_ = false;
  float axis_left_y_ = 0.0f;
  float axis_right_x_ = 0.0f;
};
