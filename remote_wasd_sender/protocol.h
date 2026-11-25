#pragma once
#include <stdint.h>

const uint32_t MAGIC=0x52425432;
enum Action : uint8_t { DRIVE, PREPARE, PICKUP, MANUAL };
enum Result : uint8_t { NO_RESULT, RUNNING, DONE, REJECTED, ABORTED };

// MANUAL packet command identifiers. Packet.left = code; Packet.right = parameter.
enum ManualCommand : int16_t {
  CMD_GRIP = 1, CMD_OPEN, CMD_ARM_FRONT, CMD_ARM_BACK, CMD_LIFT_UP, CMD_LIFT_DOWN
};
const uint8_t FLAG_PICKUP_READY = 16;

struct __attribute__((packed)) Packet {
  uint32_t magic, session, sequence, request;
  int16_t left, right;
  uint8_t action;
};

struct __attribute__((packed)) StatusPacket {
  uint32_t magic, session, request;
  uint8_t result, ready;
};

static_assert(sizeof(Packet)==21 && sizeof(StatusPacket)==14,"FOLLOW_V2 packet sizes");
