#pragma once
#include <stdint.h>

const uint32_t MAGIC=0x52425434;
enum Action : uint8_t { DRIVE, PREPARE, PICKUP, LIFT_UP, LIFT_DOWN,
  GRIP_CLOSE, GRIP_OPEN, ARM_TO_FRONT, ARM_TO_BACK,
  CAM_UP, CAM_DOWN };
enum Result : uint8_t { NO_RESULT, RUNNING, DONE, REJECTED, ABORTED };

struct __attribute__((packed)) Packet {
  uint32_t magic, session, sequence, request;
  int16_t left, right;
  uint8_t action;
};

struct __attribute__((packed)) StatusPacket {
  uint32_t magic, session, request;
  uint8_t result, ready;
  int32_t leftTicks, rightTicks;   // encoder roda (x4)
  uint16_t camUs;                  // target pulsa servo kamera
};

static_assert(sizeof(Packet)==21 && sizeof(StatusPacket)==24,"FOLLOW_V4 packet sizes");
