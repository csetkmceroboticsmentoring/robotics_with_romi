#include "gamepad.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#ifdef _WIN32
#include <Xinput.h>
#pragma comment(lib, "Xinput.lib")
#else
#include <fcntl.h>
#include <linux/joystick.h>
#include <unistd.h>
#endif

namespace {
constexpr float kDeadzone = 0.08f;

float applyDeadzone(float value) {
  if (std::fabs(value) < kDeadzone) {
    return 0.0f;
  }
  return std::clamp(value, -1.0f, 1.0f);
}
}  // namespace

Gamepad::Gamepad() {
  openDevice();
}

Gamepad::~Gamepad() {
  closeDevice();
}

void Gamepad::openDevice() {
#ifdef _WIN32
  poll();
#else
  closeDevice();
  for (int i = 0; i < 4; ++i) {
    const std::string path = "/dev/input/js" + std::to_string(i);
    fd_ = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd_ >= 0) {
      connected_ = true;
      return;
    }
  }
  connected_ = false;
#endif
}

void Gamepad::closeDevice() {
#ifndef _WIN32
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
#endif
  connected_ = false;
  axis_left_y_ = 0.0f;
  axis_right_x_ = 0.0f;
}

void Gamepad::poll() {
#ifdef _WIN32
  XINPUT_STATE state;
  ZeroMemory(&state, sizeof(XINPUT_STATE));
  if (XInputGetState(0, &state) == ERROR_SUCCESS) {
    connected_ = true;
    axis_left_y_ = applyDeadzone(
        static_cast<float>(state.Gamepad.sThumbLY) /
        static_cast<float>(std::numeric_limits<short>::max()));
    axis_right_x_ = applyDeadzone(
        -static_cast<float>(state.Gamepad.sThumbRX) /
        static_cast<float>(std::numeric_limits<short>::max()));
  } else {
    connected_ = false;
    axis_left_y_ = 0.0f;
    axis_right_x_ = 0.0f;
  }
#else
  if (fd_ < 0) {
    openDevice();
    if (fd_ < 0) {
      return;
    }
  }

  js_event event;
  while (true) {
    const ssize_t n = ::read(fd_, &event, sizeof(event));
    if (n != static_cast<ssize_t>(sizeof(event))) {
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        break;
      }
      closeDevice();
      return;
    }

    const uint8_t type = event.type & ~JS_EVENT_INIT;
    if (type == JS_EVENT_AXIS) {
      const float value = static_cast<float>(event.value) / 32767.0f;
      // Linux joystick Y is negative when the stick is pushed up.
      if (event.number == 1) {
        axis_left_y_ = applyDeadzone(-value);
      } else if (event.number == 3 || event.number == 2) {
        axis_right_x_ = applyDeadzone(value);
      }
    }
  }
#endif
}

bool Gamepad::isConnected() const {
  return connected_;
}

float Gamepad::axisLeftY() const {
  return axis_left_y_;
}

float Gamepad::axisRightX() const {
  return axis_right_x_;
}
