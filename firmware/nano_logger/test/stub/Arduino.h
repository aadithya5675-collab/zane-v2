// The Nano on a PC, only what nano_logger.ino uses: a clock that the test moves, the serial line, the INA226 and the OLED. For test_logger.cpp.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#define F(x) x
enum { LOW = 0, HIGH = 1, INPUT_PULLUP = 2, A4 = 18, A5 = 19, HEX = 16, U8G2_R0 = 0, U8X8_PIN_NONE = 255, u8g2_font_6x10_tr, u8g2_font_helvB10_tr, u8g2_font_helvR08_tr, u8g2_font_logisoso26_tn = 0, u8g2_font_9x15B_tr = 0 };
struct Board { unsigned long ms = 0; bool ina = true, button = false; double volts = 12.0, mv = 0.0; uint8_t eeprom[2] = {255, 255}; std::string screen; };
inline Board board;
inline int TWCR;
inline unsigned long millis() { return board.ms; }
inline void delay(unsigned long ms) { board.ms += ms; }
inline void delayMicroseconds(int) {}
inline void pinMode(int, int) {}
inline int digitalRead(int pin) { return pin == 2 && board.button ? LOW : HIGH; }
inline char *dtostrf(double v, int width, int prec, char *out) { sprintf(out, "%*.*f", width, prec, v); return out; }
struct Line {
  std::string out; std::deque<char> in;
  void begin(long) {} int available() { return in.size(); } char read() { char c = in.front(); in.pop_front(); return c; }
  void print(const char *s) { out += s; } void print(char c) { out += c; } void print(int v, int) { char b[12]; sprintf(b, "%X", v); out += b; }
  template <class... A> void println(A... a) { print(a...); out += '\n'; }
};
inline Line Serial;
struct TwoWire {
  int at = 0, n = 0; uint8_t reg = 0; std::deque<uint8_t> q;
  void begin() {} void setClock(long) {} void setWireTimeout(long, bool) {}
  void beginTransmission(int a) { at = a; n = 0; }
  void write(int v) { if (!n++) reg = v; }
  int endTransmission(bool = true) { return at == 0x3C || at == 0x40 && board.ina ? 0 : 2; }
  int requestFrom(uint8_t a, uint8_t) {
    if (a != 0x40 || !board.ina) return 0;
    int v = reg == 1 ? lround(board.mv / 0.0025) : reg == 2 ? lround(board.volts / 0.00125) : reg == 0xFE ? 0x5449 : 0x2260;
    q = {uint8_t(v >> 8), uint8_t(v)}; return 2;
  }
  int read() { int b = q.front(); q.pop_front(); return b; }
};
inline TwoWire Wire;
struct { uint8_t read(int i) { return board.eeprom[i]; } void update(int i, uint8_t v) { board.eeprom[i] = v; } } inline EEPROM;
struct U8G2_SSD1306_128X64_NONAME_1_HW_I2C {
  U8G2_SSD1306_128X64_NONAME_1_HW_I2C(int, int) {}
  void setI2CAddress(int) {} void begin() {} void firstPage() { board.screen = ""; } bool nextPage() { return false; } void setFont(int) {} void drawHLine(int, int, int) {} int getStrWidth(const char *s) { return 6 * (int)strlen(s); }
  void drawStr(int, int, const char *s) { board.screen += s; board.screen += '\n'; }
};
