#pragma once

#include <stdint.h>

// Pack structures to match host-side alignment (no padding)
// Note: Arduino AVR doesn't support #pragma pack, but these fields are
// arranged so they align naturally on both AVR and Linux.
// Pose values are scaled integers: meters/radians multiplied by 1000.
// Velocity values are encoder ticks per 25 ms control sample.

struct Origin {
  int32_t x;    // X position in millimeters
  int32_t y;    // Y position in millimeters
  int32_t yaw;  // Heading in milliradians
};

struct Velocity {
  int32_t left;   // Left wheel velocity in encoder ticks per sample
  int32_t right;  // Right wheel velocity in encoder ticks per sample
};

struct Status {
  int32_t x;               // Position X in millimeters
  int32_t y;               // Position Y in millimeters
  int32_t yaw;             // Heading in milliradians
  uint16_t battery_mv;     // Battery voltage in millivolts
  uint16_t reserved;       // Keep time_stamp 4-byte aligned
  uint32_t time_stamp;     // Timestamp in milliseconds
};

struct CommandData {
  char cmd;
  uint8_t cmd_id;
  union CommandUnion {
    Origin origin;
    Velocity velocity;
  } data;
};

struct ResponseData {
  char cmd;
  uint8_t cmd_id;
  union ResponseUnion {
    Origin origin;
    Velocity velocity;
    Status status;
  } data;
};

struct Data {
  CommandData cmd_data;
  ResponseData resp_data;
};
