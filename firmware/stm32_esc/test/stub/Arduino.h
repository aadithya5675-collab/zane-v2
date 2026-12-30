// The board on a PC, only what main.cpp uses: a clock that the test moves, the pulses on the pins, both serial lines, and the two I2C chips with
// a rover behind them (yaw, tilt, lift). For test_main.cpp.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
using std::max; using std::min;
#define constrain(x, a, b) ((x) < (a) ? (a) : ((x) > (b) ? (b) : (x)))
enum { PA2, PA3, PB1, PB4, PB5, PB6, PB7, PB9, PC13, INPUT_PULLUP, OUTPUT_OPEN_DRAIN, OUTPUT, LOW = 0, HIGH = 1, TIM3 = 3, TIM4 = 4,
       MICROSEC_COMPARE_FORMAT = 0, MICROSEC_FORMAT = 0, TIMER_OUTPUT_COMPARE_PWM1 = 0 };
struct Board {
  uint32_t us = 0; int pulse[5][5] = {};                      // pulse[timer][channel]
  double yaw_rate = 0, bias = 0.02, lift = 0, enc_off = 0, nose = 0, dir = 1;     // rad/s, rad/s, encoder values, rad
  bool enc_there = true, mpu_there = true; uint8_t mpu[128] = {};
};
inline Board board;
inline uint32_t micros() { return board.us; }
inline uint32_t millis() { return board.us / 1000; }
inline void delay(uint32_t ms) { board.us += ms * 1000; }
inline void delayMicroseconds(uint32_t us) { board.us += us; }
inline void pinMode(int, int) {}
inline int digitalRead(int) { return HIGH; }
inline void digitalWrite(int, int) {}
struct HardwareTimer {
  int t; HardwareTimer(int n) : t(n) {}
  void setMode(int, int, int) {} void setOverflow(int, int) {} void resume() {}
  void setCaptureCompare(int c, int us, int) { board.pulse[t][c] = us; }
};
struct HardwareSerial {
  std::deque<uint8_t> in; std::string out;
  HardwareSerial() {} HardwareSerial(int, int) {}
  void begin(int) {} int available() { return in.size(); } int availableForWrite() { return 512; }
  int read() { int b = in.front(); in.pop_front(); return b; }
  void write(const char *s) { out += s; }
};
inline HardwareSerial Serial1;
struct TwoWire {
  int at = 0, n = 0; uint8_t b[4] = {}; std::deque<uint8_t> q;
  void end() {} void begin() {} void setSCL(int) {} void setSDA(int) {} void setClock(int) {}
  void beginTransmission(int a) { at = a; n = 0; }
  void write(int v) { b[n++] = v; }
  int endTransmission(bool = true) {
    if (at == 0x68 && !board.mpu_there || at == 0x36 && !board.enc_there) return 2;
    if (at == 0x68 && n == 2) board.mpu[b[0]] = b[1];
    return 0;
  }
  void put16(int v) { q.push_back(v >> 8 & 255); q.push_back(v & 255); }
  int requestFrom(int a, int k) {
    q.clear();
    if (a == 0x68 && !board.mpu_there || a == 0x36 && !board.enc_there) return 0;
    if (a == 0x36 && b[0] == 0x0B) { q.push_back(32); put16((int)lround(board.dir * board.lift + board.enc_off) & 4095); }
    else if (a == 0x36) q.push_back(64);
    else if (b[0] == 0x75) q.push_back(0x68);
    else if (b[0] == 0x3B) { put16(lround(-sin(board.nose) * -16384)); put16(0); put16(lround(cos(board.nose) * 16384)); put16(0); put16(0); put16(0); put16(lround((board.yaw_rate + board.bias) * 57.29578 * 65.5)); }
    else q.push_back(board.mpu[b[0]]);
    return (int)q.size() == k ? k : 0;
  }
  int read() { int v = q.front(); q.pop_front(); return v; }
};
inline TwoWire Wire;
struct Dog { bool isReset(bool) { return false; } void begin(int) {} void reload() {} };
inline Dog IWatchdog;
