#pragma once

#include "cmd_response.h"

#include <cstddef>
#include <cstdint>
#include <string>

/**
 * I2C communication with the Romi firmware using the PololuRPiSlave protocol.
 *
 * Write: [index byte] [data bytes...] (max 16 data bytes per transaction)
 * Read: send [index byte], then read bytes starting from that index
 *
 * Command data starts at offset 0. Response data starts after CommandData.
 */
class I2cSlave {
public:
  I2cSlave(const std::string& device_path, uint8_t slave_address);
  ~I2cSlave();

  bool isOpen() const;
  bool open();
  void close();

  bool sendVelocityCommand(int32_t left_ticks, int32_t right_ticks);
  bool sendOriginCommand(int32_t x_mm, int32_t y_mm, int32_t yaw_mrad);
  bool sendResetCommand();
  bool getStatus(Status& status);

private:
  bool writeAtOffset(uint8_t offset, const uint8_t* data, size_t length);
  bool readAtOffset(uint8_t offset, uint8_t* data, size_t length, bool log_errors = true);
  bool sendCommand(char cmd, bool log_errors = true);
  bool waitForResponse(char expected_cmd, Data& buffer);

  std::string device_path_;
  uint8_t slave_address_;
  int fd_;
  bool is_open_;
  uint8_t cmd_id_;
};
