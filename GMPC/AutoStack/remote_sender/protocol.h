#pragma once
#include <stdint.h>

const uint32_t MAGIC=0x52425437;
enum Action : uint8_t { DRIVE, PREPARE, PICKUP, LIFT_UP, LIFT_DOWN,
  GRIP_CLOSE, GRIP_OPEN, ARM_TO_FRONT, ARM_TO_BACK,
  CAM_UP, CAM_DOWN, VELOCITY, DOOR_OPEN, DOOR_CLOSE };
enum Result : uint8_t { NO_RESULT, RUNNING, DONE, REJECTED, ABORTED };

struct __attribute__((packed)) Packet {
  uint32_t magic, session, sequence, request;
  int16_t left, right, ffLeft, ffRight;
  uint8_t action;
};

struct __attribute__((packed)) StatusPacket {
  uint32_t magic, session, request;
  uint8_t result, ready;
  int32_t leftTicks, rightTicks;   // encoder roda (x4)
  uint32_t stampMs, bootId, encoderEpoch;
  uint16_t camUs, doorUs, gripUs, armUs;  // commanded pulses, not measured angles
  int16_t pwmL, pwmR;
  uint8_t pickup, lift; // lift: 0 stop, 1 up, 2 down
};

static_assert(sizeof(Packet)==25 && sizeof(StatusPacket)==48,"FOLLOW_V7 packet sizes");
