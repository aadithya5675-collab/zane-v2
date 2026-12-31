// TF-Luna on a servo: a Seeed XIAO ESP32 (C3, S3 or C6) sweeps it and sends every distance with the angle it was measured at. No library needed.
// Wiring: TF-Luna 1 -> 5V, 3 (TXD) -> D7, 4 -> GND, 2, 5 and 6 open. Servo signal -> D3, its power from a 5 V supply of its own, all GND together.
// Data logger: its Nano's TX (D1) -> 1 k -> D10, and 2 k from D10 to GND: 5 V would kill the XIAO, this makes 3.3 V. Its GND -> GND.
// Sends over USB, 100 a second:  L,<ms>,<degrees, left +>,<cm>,<strength>, and every line of the data logger as it comes (operator 2026-12-31: one cable to the Pi)
// Keys (then Enter), kept when the power goes:  c1500 middle in us | k111 us per 10 degrees, minus if it turns the wrong way | a30 degrees to each side, 0 = stand still
//                                               t600 ms to and fro | d60 ms the servo is behind (bench/scan_check.py delay finds it)
#include <Arduino.h>
#include <Preferences.h>

const char KEY[] = "ckatd";
int v[] = {1500, 111, 30, 600, 60};
const int LEAST[] = {900, -200, 0, 300, 0}, MOST[] = {2100, 200, 60, 5000, 300};
#if ESP_ARDUINO_VERSION_MAJOR >= 3
const int OUT = D3;
#else
const int OUT = 0;                                          // the older ESP32 package counts channels instead of pins
#endif

Preferences kept;
uint16_t cm, strength;
unsigned long lastPulse = 0;

float angleAt(unsigned long ms) { return v[2] * sinf(2 * PI * (ms % v[3]) / v[3]); }

bool frame(uint8_t b) {                                     // 59 59, distance, strength, temperature (low byte first), sum
  static uint8_t f[9], n = 0;
  if (n < 2 && b != 0x59) { n = 0; return false; }
  f[n++] = b;
  if (n < 9) return false;
  n = 0;
  uint8_t sum = 0;
  for (int i = 0; i < 8; i++) sum += f[i];
  cm = f[2] | f[3] << 8;
  strength = f[4] | f[5] << 8;
  return sum == f[8];
}

void key(const char *s) {
  const char *p = s[0] ? strchr(KEY, s[0]) : nullptr;
  if (p && s[1]) {
    int i = p - KEY;
    char name[2] = {*p, 0};
    v[i] = constrain(atoi(s + 1), LEAST[i], MOST[i]);
    kept.putInt(name, v[i]);
  }
  Serial.printf("S,c=%d,k=%d,a=%d,t=%d,d=%d\n", v[0], v[1], v[2], v[3], v[4]);
}

void pass(char c) {                                         // the data logger's lines, whole ones only: a loose wire gives rubbish
  static char s[100];
  static uint8_t n = 0;
  if (c == '\n') { s[n] = 0; if (n) Serial.printf("%s\n", s); n = 0; }
  else if (c < ' ' || c > '~' || n >= sizeof(s) - 1) { if (c != '\r') n = 0; }
  else s[n++] = c;
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);                                 // nobody listening: do not wait
#endif
  Serial0.begin(115200, SERIAL_8N1, D10, -1);               // before Serial1: this port's own pins are D7 and D6
  Serial1.begin(115200, SERIAL_8N1, D7, D6);
  kept.begin("scan");
  for (int i = 0; i < 5; i++) { char name[2] = {KEY[i], 0}; v[i] = kept.getInt(name, v[i]); }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(OUT, 50, 14);
#else
  ledcSetup(OUT, 50, 14);
  ledcAttachPin(D3, OUT);
#endif
}

void loop() {
  static char line[12];
  static uint8_t n = 0;
  unsigned long ms = millis();
  if (ms - lastPulse >= 10) {
    lastPulse = ms;
    float us = v[0] + angleAt(ms) * v[1] / 10.0f;
    ledcWrite(OUT, (uint32_t)(constrain(us, 600.0f, 2400.0f) * 16384 / 20000));
  }
  while (Serial1.available())
    if (frame(Serial1.read())) Serial.printf("L,%lu,%.1f,%u,%u\n", ms, angleAt(ms - v[4]), cm, strength);
  while (Serial0.available()) pass(Serial0.read());
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { line[n] = 0; if (n) key(line); n = 0; }
    else if (n < sizeof(line) - 1) line[n++] = c;
  }
}
