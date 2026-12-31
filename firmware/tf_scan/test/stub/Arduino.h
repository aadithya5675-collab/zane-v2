// Just enough of an ESP32 for test_scan.cpp
#pragma once
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#define ESP_ARDUINO_VERSION_MAJOR 3
#define SERIAL_8N1 0
#define PI 3.14159265f
#define constrain(x, a, b) ((x) < (a) ? (a) : (x) > (b) ? (b) : (x))
const uint8_t D3 = 5, D6 = 21, D7 = 20, D10 = 10;
struct { unsigned long ms = 0; uint32_t duty = 0; } board;
inline unsigned long millis() { return board.ms; }
inline void ledcAttach(int, int, int) {}
inline void ledcWrite(int, uint32_t d) { board.duty = d; }
struct Port {
  std::deque<uint8_t> in;
  std::string out;
  void begin(long, int = 0, int = 0, int = 0) {}
  void setTxTimeoutMs(int) {}
  int available() { return in.size(); }
  int read() { int b = in.front(); in.pop_front(); return b; }
  void printf(const char *f, ...) { char s[128]; va_list a; va_start(a, f); vsnprintf(s, sizeof(s), f, a); va_end(a); out += s; }
} Serial, Serial0, Serial1;
