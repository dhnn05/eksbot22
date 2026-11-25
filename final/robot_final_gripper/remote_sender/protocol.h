#pragma once
#include <stdint.h>

const uint32_t MAGIC=0x52425432;
enum Action : uint8_t { DRIVE, PREPARE, PICKUP };
enum Result : uint8_t { NO_RESULT, RUNNING, DONE, REJECTED, ABORTED };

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
