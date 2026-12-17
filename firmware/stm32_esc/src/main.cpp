// ESC pulses for the rover drive, commanded by the Pi over USART1 (PLAN_2026-12-17 section B).
// Pi -> STM32: "$<right_us>,<left_us>*<XX>\n", XX = XOR of the chars between '$' and '*', 2 hex digits.
//              Sent on every command and at least every 100 ms by esc_driver (output: serial).
// STM32 -> Pi: "#<right_us>,<left_us>,<failsafe 0|1>\n" at 5 Hz (what is really on the pins).
// Safety: neutral at power-up (set before anything else), neutral if no valid frame for 300 ms,
// no resume after a failsafe until one neutral frame, hard clamp, independent watchdog (hung code resets to neutral).
#include <Arduino.h>
#include <IWatchdog.h>

static const uint32_t NEUTRAL = 1500;
static const uint32_t CLAMP_LO = 1250, CLAMP_HI = 1750;   // today: forward 1322 us, pivots 1264 / 1736 us
static const uint32_t TIMEOUT_MS = 300;

HardwareTimer pwm(TIM3);          // CH1 = PB4 (right ESC channel), CH2 = PB5 (left)
HardwareSerial link(PA10, PA9);   // RX from Pi pin 8 (TX), TX to Pi pin 10 (RX)

uint32_t right_us = NEUTRAL, left_us = NEUTRAL, last_ok = 0, last_status = 0;
bool failsafe = true;             // start in failsafe: wait for a neutral frame
char line[32];
uint8_t len = 0;

void out(uint32_t r, uint32_t l) {
  right_us = r; left_us = l;
  pwm.setCaptureCompare(1, r, MICROSEC_COMPARE_FORMAT);
  pwm.setCaptureCompare(2, l, MICROSEC_COMPARE_FORMAT);
}

int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// "$1322,1322*XX" -> true and the two values if the frame is well formed and the checksum matches.
bool parse(const char *s, uint8_t n, uint32_t &r, uint32_t &l) {
  if (n < 6 || s[0] != '$') return false;
  const char *star = (const char *)memchr(s, '*', n);
  if (!star || star + 3 > s + n) return false;
  uint8_t x = 0;
  for (const char *p = s + 1; p < star; p++) x ^= (uint8_t)*p;
  int h = hexval(star[1]), lo = hexval(star[2]);
  if (h < 0 || lo < 0 || x != (uint8_t)(h * 16 + lo)) return false;
  char *end;
  long a = strtol(s + 1, &end, 10);
  if (*end != ',') return false;
  long b = strtol(end + 1, &end, 10);
  if (end != star || a < 1000 || a > 2000 || b < 1000 || b > 2000) return false;
  r = (uint32_t)a; l = (uint32_t)b;
  return true;
}

void setup() {
  pwm.setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PB4);
  pwm.setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PB5);
  pwm.setOverflow(20000, MICROSEC_FORMAT);   // 50 Hz
  out(NEUTRAL, NEUTRAL);
  pwm.resume();
  pinMode(PC13, OUTPUT);                      // on-board LED, active low
  link.begin(115200);
  IWatchdog.begin(1000000);                   // 1 s
}

void loop() {
  uint32_t now = millis();
  while (link.available()) {
    char c = (char)link.read();
    if (c == '$') len = 0;                    // resync on every frame start
    if (c == '\n' || c == '\r') {
      uint32_t r, l;
      if (parse(line, len, r, l)) {
        bool neutral = (r == NEUTRAL && l == NEUTRAL);
        if (!failsafe || neutral) {           // after a failsafe, only a neutral frame re-arms
          failsafe = false;
          out(constrain(r, CLAMP_LO, CLAMP_HI), constrain(l, CLAMP_LO, CLAMP_HI));
          last_ok = now;
        }
      }
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    } else {
      len = 0;                                // overlong line: drop it
    }
  }
  if (!failsafe && now - last_ok > TIMEOUT_MS) {
    failsafe = true;
    out(NEUTRAL, NEUTRAL);
  }
  if (now - last_status >= 200) {
    last_status = now;
    link.printf("#%lu,%lu,%d\n", (unsigned long)right_us, (unsigned long)left_us, failsafe ? 1 : 0);
  }
  digitalWrite(PC13, failsafe ? ((now / 100) % 2) : LOW);   // fast blink = failsafe, steady on = driving
  IWatchdog.reload();
}
