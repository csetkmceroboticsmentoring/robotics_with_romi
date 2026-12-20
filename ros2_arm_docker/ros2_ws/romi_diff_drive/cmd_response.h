#pragma once

#include <cstdint>

// Pack structures to match Arduino alignment (no padding).
// Pose values are scaled integers: meters/radians multiplied by 1000.
// Velocity values are encoder ticks per 25 ms control sample.
#pragma pack(push, 1)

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
  int32_t x;            // Position X in millimeters
  int32_t y;            // Position Y in millimeters
  int32_t yaw;          // Heading in milliradians
  uint16_t battery_mv;  // Battery voltage in millivolts
  uint16_t reserved;    // Keep time_stamp 4-byte aligned
  uint32_t time_stamp;  // Timestamp in milliseconds
};

// Host -> firmware. cmd is 'v', 'o', 's', or 'r'.
// cmd_id increments on every command so firmware can ignore duplicates.
struct CommandData {
  char cmd;
  uint8_t cmd_id;
  union CommandUnion {
    Origin origin;
    Velocity velocity;
  } data;
};

// Firmware -> host. Firmware echoes cmd and cmd_id when the command is done.
struct ResponseData {
  char cmd;
  uint8_t cmd_id;
  union ResponseUnion {
    Origin origin;
    Velocity velocity;
    Status status;
  } data;
};

// Shared I2C buffer: command at offset 0, response immediately after.
struct Data {
  CommandData cmd_data;
  ResponseData resp_data;
};

#pragma pack(pop)

static_assert(sizeof(CommandData) == 14, "CommandData must match AVR layout");
static_assert(sizeof(Status) == 20, "Status must match AVR layout");
static_assert(sizeof(Data) == 36, "Data must match AVR layout");
