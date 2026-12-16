// Feetech STS3215 / Waveshare ST3215 serial-bus protocol, ported from servo/bench.py.
// The Bus Servo Driver HAT (A) gives the servo bus to GPIO18 (RX) / GPIO19 (TX) when its
// switch SW1 is on the ESP32 side. 1 Mbaud, half duplex; the board may echo what we send.
#pragma once
#include <Arduino.h>

namespace sts {

const uint8_t ADDR_MIN_ANGLE = 9, ADDR_MAX_ANGLE = 11, ADDR_TORQUE_ENABLE = 40, ADDR_ACCEL = 41,
              ADDR_GOAL_POS = 42, ADDR_TORQUE_LIMIT = 48, ADDR_PRESENT_POS = 56;
const uint8_t INST_PING = 1, INST_READ = 2, INST_WRITE = 3;
const int STEPS = 4096;
const double DEG_PER_STEP = 360.0 / STEPS;

static HardwareSerial &port = Serial1;

inline void begin() { port.begin(1000000, SERIAL_8N1, 18, 19); port.setTimeout(2); }

static uint8_t sent[24];
static int sentLen = 0;

inline void send(uint8_t id, uint8_t inst, const uint8_t *params, int n) {
  sent[0] = 0xFF; sent[1] = 0xFF; sent[2] = id; sent[3] = n + 2; sent[4] = inst;
  uint8_t sum = id + n + 2 + inst;
  for (int i = 0; i < n; i++) { sent[5 + i] = params[i]; sum += params[i]; }
  sent[5 + n] = ~sum;
  sentLen = 6 + n;
  while (port.available()) port.read();
  port.write(sent, sentLen);
  port.flush();
}

// Status packet from servo `id`: fills `out` with its parameters; returns -1 if none.
inline int reply(uint8_t id, uint8_t *out, int maxOut, uint32_t timeoutMs = 6) {
  uint8_t buf[64]; int len = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs && len < (int)sizeof(buf)) {
    while (port.available() && len < (int)sizeof(buf)) buf[len++] = port.read();
    int start = 0;
    if (len >= sentLen && memcmp(buf, sent, sentLen) == 0) start = sentLen;   // our own echo
    for (int i = start; i + 5 < len; i++) {
      if (buf[i] != 0xFF || buf[i + 1] != 0xFF) continue;
      uint8_t rid = buf[i + 2], ln = buf[i + 3];
      if (i + 4 + ln > len) break;
      uint8_t sum = 0;
      for (int k = i + 2; k < i + 3 + ln; k++) sum += buf[k];
      if ((uint8_t)~sum != buf[i + 3 + ln] || rid != id) continue;
      int n = ln - 2;
      for (int k = 0; k < n && k < maxOut; k++) out[k] = buf[i + 5 + k];
      return n;
    }
  }
  return -1;
}

inline bool ping(uint8_t id) { send(id, INST_PING, nullptr, 0); uint8_t d[4]; return reply(id, d, 4, 3) >= 0; }

inline bool read(uint8_t id, uint8_t addr, uint8_t n, uint8_t *out) {
  uint8_t p[2] = {addr, n};
  for (int attempt = 0; attempt < 3; attempt++) {
    send(id, INST_READ, p, 2);
    if (reply(id, out, n) >= n) return true;
  }
  return false;
}

inline bool read16(uint8_t id, uint8_t addr, uint16_t &v) {
  uint8_t d[2];
  if (!read(id, addr, 2, d)) return false;
  v = d[0] | d[1] << 8;
  return true;
}

inline bool write(uint8_t id, uint8_t addr, const uint8_t *data, int n) {
  uint8_t p[16]; p[0] = addr;
  for (int i = 0; i < n; i++) p[1 + i] = data[i];
  for (int attempt = 0; attempt < 3; attempt++) {
    send(id, INST_WRITE, p, n + 1);
    uint8_t d[4];
    if (reply(id, d, 4) >= 0) return true;
  }
  return false;
}

inline bool write8(uint8_t id, uint8_t addr, uint8_t v) { return write(id, addr, &v, 1); }
inline bool write16(uint8_t id, uint8_t addr, uint16_t v) { uint8_t d[2] = {(uint8_t)(v & 0xFF), (uint8_t)(v >> 8)}; return write(id, addr, d, 2); }

struct Status { int pos; int speed; float load; float volt; int temp; };

inline int signedBit(int v, int bit) { return (v & (1 << bit)) ? -(v & ~(1 << bit)) : v; }

inline bool status(uint8_t id, Status &s) {
  uint8_t d[8];
  if (!read(id, ADDR_PRESENT_POS, 8, d)) return false;
  s.pos = signedBit(d[0] | d[1] << 8, 15);
  s.speed = signedBit(d[2] | d[3] << 8, 15);
  s.load = signedBit(d[4] | d[5] << 8, 10) / 10.0f;
  s.volt = d[6] / 10.0f;
  s.temp = d[7];
  return true;
}

inline bool release(uint8_t id) { return write8(id, ADDR_TORQUE_ENABLE, 0); }

// Start a move: torque cap first, then goal. `steps` may be negative or past 4095 in multi-turn
// mode (sign-magnitude, bit 15 = negative).
inline bool startMove(uint8_t id, long steps, int torque, int speed) {
  uint16_t e = steps < 0 ? (uint16_t)((-steps) | 0x8000) : (uint16_t)steps;
  if (!write16(id, ADDR_TORQUE_LIMIT, torque)) return false;
  write8(id, ADDR_ACCEL, 20);
  write8(id, ADDR_TORQUE_ENABLE, 1);
  uint8_t g[6] = {(uint8_t)(e & 0xFF), (uint8_t)(e >> 8), 0, 0, (uint8_t)(speed & 0xFF), (uint8_t)(speed >> 8)};
  return write(id, ADDR_GOAL_POS, g, 6);
}

}  // namespace sts
