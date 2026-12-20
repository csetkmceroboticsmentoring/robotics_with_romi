#include "i2c_slave.h"
#include "cmd_response.h"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>

#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstring>

namespace {
void logError(const char* message) {
  std::fprintf(stderr, "I2cSlave: %s\n", message);
}

void logErrno(const char* message) {
  std::fprintf(stderr, "I2cSlave: %s: %s\n", message, std::strerror(errno));
}
}  // namespace

I2cSlave::I2cSlave(const std::string& device_path, uint8_t slave_address)
  : device_path_(device_path),
    slave_address_(slave_address),
    fd_(-1),
    is_open_(false),
    cmd_id_(0) {
}

I2cSlave::~I2cSlave() {
  close();
}

bool I2cSlave::open() {
  if (is_open_) {
    return true;
  }

  fd_ = ::open(device_path_.c_str(), O_RDWR);
  if (fd_ < 0) {
    logErrno("failed to open I2C device");
    return false;
  }

  if (ioctl(fd_, I2C_SLAVE, slave_address_) < 0) {
    logErrno("failed to set I2C slave address");
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  usleep(10000);
  is_open_ = true;
  return true;
}

void I2cSlave::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  is_open_ = false;
}

bool I2cSlave::isOpen() const {
  return is_open_;
}

// Pololu write protocol: send the buffer index, then the payload bytes.
bool I2cSlave::writeAtOffset(uint8_t offset, const uint8_t* data, size_t length) {
  if (!is_open_ || fd_ < 0) {
    return false;
  }

  if (length > 16) {
    logError("I2C write truncated to 16 bytes (PololuRPiSlave limit)");
    length = 16;
  }

  uint8_t buffer[17];
  buffer[0] = offset;
  std::memcpy(&buffer[1], data, length);

  const int max_retries = 3;
  const int retry_delay_us = 1000;

  for (int attempt = 0; attempt < max_retries; ++attempt) {
    const ssize_t written = ::write(fd_, buffer, length + 1);
    if (written == static_cast<ssize_t>(length + 1)) {
      // AVR TWI needs a short pause after STOP before the next transaction.
      usleep(100);
      return true;
    }

    if (written < 0) {
      const int err = errno;
      if ((err == EIO || err == EAGAIN || err == ETIMEDOUT) && attempt < max_retries - 1) {
        usleep(retry_delay_us * (attempt + 1));
        continue;
      }
      if (attempt == max_retries - 1) {
        logErrno("I2C write error");
      }
      return false;
    }

    logError("I2C write incomplete");
    return false;
  }

  return false;
}

// Pololu read protocol: write the start index, wait, then read the bytes.
bool I2cSlave::readAtOffset(uint8_t offset, uint8_t* data, size_t length, bool log_errors) {
  if (!is_open_ || fd_ < 0) {
    return false;
  }

  const int max_retries = 3;
  const int retry_delay_us = 1000;

  ssize_t written = -1;
  for (int attempt = 0; attempt < max_retries; ++attempt) {
    written = ::write(fd_, &offset, 1);
    if (written == 1) {
      break;
    }

    if (written < 0) {
      const int err = errno;
      if ((err == EIO || err == EAGAIN || err == ETIMEDOUT) && attempt < max_retries - 1) {
        usleep(retry_delay_us * (attempt + 1));
        continue;
      }
      if (log_errors && attempt == max_retries - 1) {
        logErrno("I2C write (offset) error");
      }
      return false;
    }
  }

  if (written != 1) {
    if (log_errors) {
      logError("I2C write (offset) incomplete");
    }
    return false;
  }

  usleep(100);

  for (int attempt = 0; attempt < max_retries; ++attempt) {
    const ssize_t bytes_read = ::read(fd_, data, length);
    if (bytes_read == static_cast<ssize_t>(length)) {
      return true;
    }

    if (bytes_read < 0) {
      const int err = errno;
      if ((err == EIO || err == EAGAIN || err == ETIMEDOUT) && attempt < max_retries - 1) {
        usleep(retry_delay_us * (attempt + 1));
        continue;
      }
      if (log_errors && attempt == max_retries - 1) {
        logErrno("I2C read error");
      }
      return false;
    }

    if (log_errors && attempt == max_retries - 1) {
      logError("I2C read incomplete");
    }
    return false;
  }

  return false;
}

bool I2cSlave::sendCommand(char cmd, bool log_errors) {
  ++cmd_id_;

  CommandData cmd_data;
  std::memset(&cmd_data, 0, sizeof(cmd_data));
  cmd_data.cmd = cmd;
  cmd_data.cmd_id = cmd_id_;

  if (!writeAtOffset(0, reinterpret_cast<const uint8_t*>(&cmd_data), sizeof(CommandData))) {
    if (log_errors) {
      logError("failed to write command");
    }
    return false;
  }
  return true;
}

// Poll the shared buffer until firmware echoes the command and matching cmd_id.
bool I2cSlave::waitForResponse(char expected_cmd, Data& buffer) {
  const int timeout_us = 100000;
  const int poll_interval_us = 100;
  int elapsed_us = 0;
  int consecutive_errors = 0;
  const int max_consecutive_errors = 3;

  usleep(100);
  elapsed_us += 100;

  while (elapsed_us < timeout_us) {
    std::memset(&buffer, 0, sizeof(buffer));
    if (!readAtOffset(0, reinterpret_cast<uint8_t*>(&buffer), sizeof(Data), false)) {
      ++consecutive_errors;
      if (consecutive_errors >= max_consecutive_errors) {
        logError("too many consecutive I2C read errors");
        return false;
      }
      usleep(poll_interval_us);
      elapsed_us += poll_interval_us;
      continue;
    }

    consecutive_errors = 0;
    if (buffer.resp_data.cmd == expected_cmd && buffer.resp_data.cmd_id == cmd_id_) {
      return true;
    }

    usleep(poll_interval_us);
    elapsed_us += poll_interval_us;
  }

  logError("timeout waiting for firmware response");
  return false;
}

// 'v': latest left/right wheel command in encoder ticks per 25 ms sample.
bool I2cSlave::sendVelocityCommand(int32_t left_ticks, int32_t right_ticks) {
  ++cmd_id_;

  CommandData cmd_data;
  std::memset(&cmd_data, 0, sizeof(cmd_data));
  cmd_data.cmd = 'v';
  cmd_data.cmd_id = cmd_id_;
  cmd_data.data.velocity.left = left_ticks;
  cmd_data.data.velocity.right = right_ticks;

  if (!writeAtOffset(0, reinterpret_cast<const uint8_t*>(&cmd_data), sizeof(CommandData))) {
    logError("failed to write velocity command");
    return false;
  }

  Data response;
  return waitForResponse('v', response);
}

// 'o': set and store the start pose in millimeters and milliradians.
bool I2cSlave::sendOriginCommand(int32_t x_mm, int32_t y_mm, int32_t yaw_mrad) {
  ++cmd_id_;

  CommandData cmd_data;
  std::memset(&cmd_data, 0, sizeof(cmd_data));
  cmd_data.cmd = 'o';
  cmd_data.cmd_id = cmd_id_;
  cmd_data.data.origin.x = x_mm;
  cmd_data.data.origin.y = y_mm;
  cmd_data.data.origin.yaw = yaw_mrad;

  if (!writeAtOffset(0, reinterpret_cast<const uint8_t*>(&cmd_data), sizeof(CommandData))) {
    logError("failed to write origin command");
    return false;
  }

  Data response;
  return waitForResponse('o', response);
}

bool I2cSlave::sendResetCommand() {
  if (!sendCommand('r')) {
    return false;
  }

  Data response;
  return waitForResponse('r', response);
}

// 's': request pose, heading, cached battery voltage, and timestamp.
bool I2cSlave::getStatus(Status& status) {
  if (!sendCommand('s')) {
    logError("failed to send status command");
    return false;
  }

  Data response;
  if (!waitForResponse('s', response)) {
    return false;
  }

  status = response.resp_data.data.status;
  return true;
}
