// STM32F401 Black Pill: rover low-level controller (operator 2026-12-17). Based on the operator's race-bot code
// (receiver -> ESC with gyro yaw correction), extended with modes, a yaw-rate PID, the Pi link and two servos.
//
// The transmitter is the commander: CH6 (3-position switch) selects the mode, read from the FlySky i-BUS receiver.
//   OFF  (~1000 us, also the transmitter failsafe): ESC neutral, servos released (no pulses).
//   AUTO (~1500):   the Pi commands drive and servos; this board executes them with the PID and acks each one.
//   MANUAL (~2000): receiver sticks drive with the gyro yaw-rate PID (always on, operator 2026-12-17); CH3/CH4 move
//                   the lift/tilt servos. Pi drive/servo commands are refused (acked NOTAUTO).
//   Receiver lost (no valid i-BUS frame for RX_TIMEOUT_MS) or CH6 out of range = OFF.
//   NOTE: the FS-iA6B keeps sending its last channels when the TRANSMITTER is lost; set the transmitter's failsafe
//   (FS-i6: System setup > Failsafe) with CH6 at OFF so a lost link means OFF here.
//
// Pins (docs/STM32_WIRING.md, operator 2026-12-17):
//   i-BUS in PA3 (USART2 RX) | Pi: PA9 TX -> Pi GPIO15 RX, PA10 RX <- Pi GPIO14 TX (USART1, 115200)
//   MPU6050 I2C1 PB6 SCL / PB7 SDA (0x68) | ESC right PB0 (TIM3 CH3), left PB1 (TIM3 CH4)
//   tilt servo PB4 (TIM3 CH1), lift servo PB5 (TIM3 CH2). ESC forward = below 1500 us on this rover.
//
// Pi -> STM32 (ASCII line, '*XX' = XOR of the chars between '$' and '*'):
//   $C,<seq>,<mode>,<effort_us>,<arg>*XX   drive: S stop | D drive forward effort_us at yaw rate arg mrad/s (+ left;
//                                           0 = hold the heading it had when the rate went to 0) | P pivot at
//                                           effort_us, direction sign(arg). Send >= 10 Hz (keep-alive).
//   $V,<seq>,<tilt_us>,<lift_us>*XX        servos: 500..2500 us, 0 = release (no pulses)
//   $K,<seq>,<kp_head>,<kff>,<kp>,<ki>,<i_max>,<w_max>*XX   yaw PID gains (us per rad/s; w_max rad/s)
// STM32 -> Pi:
//   #A,<seq>,<result>*XX                   ack for each command: OK | NOTAUTO | FAILSAFE | BAD
//   #M,<ms>,<mode>,<rx>,<fs>,<right_us>,<left_us>,<tilt_us>,<lift_us>,<yaw_mrad>,<flags>*XX   10 Hz + on mode change
//   #R,<ms>,<ch1>,...,<ch6>*XX             10 Hz: receiver channels in us (0 = receiver lost), for checking the transmitter
//        mode O/M/A, rx 1 = receiver frames ok, fs 1 = Pi link failsafe, flags: 1 gyro calibrated, 2 I2C error,
//        4 steering saturated, 8 the last reset was the watchdog
//
// Safety: ESC neutral and servos released before anything else; any doubt -> neutral. Pi link failsafe 300 ms in AUTO
// (re-armed only by a stop command), receiver timeout, hard pulse clamps, I2C hang recovery, 0.5 s watchdog.
#include <Arduino.h>
#include <IWatchdog.h>
#include <Wire.h>

// ---------------- configuration ----------------
static const int NEUTRAL = 1500;
static const int ESC_MAX_OFFSET = 300;         // us from neutral, hard clamp on the drive
static const float FWD_SIGN = -1.0f;           // forward effort -> pulse below 1500 on this rover's ESC wiring
static const int SERVO_MIN = 500, SERVO_MAX = 2500;
static const uint32_t RX_TIMEOUT_MS = 100;     // i-BUS frames every ~7 ms
static const uint32_t MANUAL_ENTER_MS = 25, AUTO_ENTER_MS = 50;   // switch must settle this long (OFF is immediate)
static const uint32_t PI_TIMEOUT_MS = 300;
static const uint32_t LOOP_US = 5000;          // 200 Hz
static const float GYRO_Z_SIGN = 1.0f;         // + = left turn; verify by hand after flashing (status yaw rises on a left turn)
static const uint8_t MPU_ADDR = 0x68;

// receiver channels (0-based i-BUS index; CH1 = 0), operator 2026-12-17: CH1 steer, CH2 throttle, CH3 lift, CH4 tilt,
// CH6 mode. The gyro is always on (no assist switch).
static const int CH_STEER = 0, CH_THROTTLE = 1, CH_LIFT = 2, CH_TILT = 3, CH_MODE = 5;
static const int STICK_DEADZONE = 15;          // us around 1500
static const float MANUAL_SCALE = 0.6f;        // full stick (500 us) -> 300 us offset
static const float MANUAL_W_MAX = 2.0f;        // rad/s for full steer stick

// ---------------- hardware ----------------
HardwareTimer pwm(TIM3);                       // CH1 PB4 tilt, CH2 PB5 lift, CH3 PB0 ESC right, CH4 PB1 ESC left
HardwareSerial &pi = Serial1;                  // USART1 RX PA10 / TX PA9 (the core's own instance)
HardwareSerial rx(PA3, PA2);                   // USART2: i-BUS on PA3 (PA2 = its TX, unused, left unconnected)

// ---------------- state ----------------
enum Mode { M_OFF = 'O', M_MANUAL = 'M', M_AUTO = 'A' };
char mode = M_OFF, mode_candidate = M_OFF;
uint32_t candidate_since = 0;
bool watchdog_reset = false;
uint16_t ch[14];
uint32_t last_rx_ms = 0;
bool rx_ok = false;

// Pi drive command
char pi_drive = 'S';
int pi_effort = 0;
float pi_arg = 0.0f;
uint32_t last_pi_ms = 0;
bool pi_failsafe = true;                       // start failed-safe: a stop command arms it
int pi_tilt = 0, pi_lift = 0;                  // 0 = released

// yaw control
float kp_head = 2.0f, kff = 75.0f, kp = 45.0f, ki = 25.0f, i_max = 120.0f, w_max = 1.2f;
float gz = 0.0f, bias_z = 0.0f, yaw = 0.0f, i_term = 0.0f, heading_ref = 0.0f;
bool holding = false, calibrated = false, i2c_error = false, saturated = false;
uint32_t moving_ms = 0;

int out_right = NEUTRAL, out_left = NEUTRAL, out_tilt = 0, out_lift = 0;

// ---------------- outputs ----------------
void set_channel(int c, int us) {              // us == 0 -> no pulses
  pwm.setCaptureCompare(c, us, MICROSEC_COMPARE_FORMAT);
}
void write_esc(float right_off, float left_off) {   // forward offsets in us (+ forward)
  out_right = constrain(NEUTRAL + (int)lroundf(FWD_SIGN * right_off), NEUTRAL - ESC_MAX_OFFSET, NEUTRAL + ESC_MAX_OFFSET);
  out_left = constrain(NEUTRAL + (int)lroundf(FWD_SIGN * left_off), NEUTRAL - ESC_MAX_OFFSET, NEUTRAL + ESC_MAX_OFFSET);
  set_channel(3, out_right);
  set_channel(4, out_left);
}
void write_servos(int tilt, int lift) {
  out_tilt = tilt ? constrain(tilt, SERVO_MIN, SERVO_MAX) : 0;
  out_lift = lift ? constrain(lift, SERVO_MIN, SERVO_MAX) : 0;
  set_channel(1, out_tilt);
  set_channel(2, out_lift);
}
void all_safe() { write_esc(0, 0); write_servos(0, 0); }

// ---------------- MPU6050 ----------------
void i2c_recover() {                           // a reset mid-read can leave the MPU holding SDA low
  Wire.end();
  pinMode(PB7, INPUT_PULLUP);
  pinMode(PB6, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9 && digitalRead(PB7) == LOW; i++) {
    digitalWrite(PB6, LOW); delayMicroseconds(5); digitalWrite(PB6, HIGH); delayMicroseconds(5);
  }
  Wire.setSCL(PB6); Wire.setSDA(PB7);
  Wire.begin();
  Wire.setClock(400000);
}
bool mpu_write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool mpu_init() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x75);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU_ADDR, 1) != 1 || Wire.read() != 0x68) return false;
  return mpu_write(0x6B, 0x00)                 // wake, internal clock (v1: CLKSEL=1 hung the chip)
      && mpu_write(0x19, 4)                    // 200 Hz
      && mpu_write(0x1A, 3)                    // DLPF 44 Hz (motor vibration)
      && mpu_write(0x1B, 1 << 3)               // +-500 deg/s, 65.5 LSB per deg/s
      && mpu_write(0x1C, 0);                   // +-2 g
}
bool gyro_z_raw(float &z) {                    // rad/s, no bias removed
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU_ADDR, 2) != 2) return false;
  int16_t h = Wire.read();
  int16_t v = (int16_t)((h << 8) | Wire.read());
  z = v * ((3.14159265f / 180.0f) / 65.5f) * GYRO_Z_SIGN;
  return true;
}
void calibrate_gyro() {                        // 3 s still at power-up (ESC arms at neutral meanwhile)
  for (int attempt = 0; attempt < 5 && !calibrated; attempt++) {
    double s = 0, s2 = 0; int n = 0;
    for (int i = 0; i < 700; i++) {
      float z;
      IWatchdog.reload();
      if (gyro_z_raw(z) && i >= 100) { s += z; s2 += z * z; n++; }
      delay(5);
    }
    if (n < 400) { i2c_recover(); mpu_init(); continue; }
    double m = s / n, sd = sqrt(fmax(0.0, s2 / n - m * m));
    if (sd < 0.5 * 3.14159265 / 180.0) { bias_z = (float)m; calibrated = true; }   // < 0.5 deg/s: standing still
  }
}

// ---------------- i-BUS (FlySky) ----------------
// 32-byte frame: 0x20 0x40, 14 channels little-endian, checksum = 0xFFFF - sum(bytes 0..29), little-endian.
uint8_t ib[32];
uint8_t ib_len = 0;
uint32_t ib_last_us = 0;
void read_ibus() {
  while (rx.available()) {
    uint8_t b = (uint8_t)rx.read();
    uint32_t t = micros();
    if (ib_len > 0 && t - ib_last_us > 1500) ib_len = 0;   // > 1.5 ms gap = a new frame starts (frames are 7 ms apart)
    ib_last_us = t;
    if (ib_len == 0 && b != 0x20) continue;
    if (ib_len == 1 && b != 0x40) { ib_len = (b == 0x20) ? 1 : 0; continue; }
    ib[ib_len++] = b;
    if (ib_len < 32) continue;
    ib_len = 0;
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++) sum -= ib[i];
    if (sum != (uint16_t)(ib[30] | (ib[31] << 8))) continue;      // bad frame: drop
    uint16_t v[14];
    bool sane = true;
    for (int i = 0; i < 14; i++) {
      v[i] = ib[2 + 2 * i] | (ib[3 + 2 * i] << 8);
      if (i <= CH_MODE && (v[i] < 800 || v[i] > 2200)) sane = false;   // channels we use must be real pulses
    }
    if (!sane) continue;
    memcpy(ch, v, sizeof ch);
    last_rx_ms = millis();
  }
}

// ---------------- Pi link ----------------
uint8_t xor_sum(const char *a, const char *b) { uint8_t x = 0; for (; a < b; a++) x ^= (uint8_t)*a; return x; }
void send(const char *body) {
  char buf[128];
  snprintf(buf, sizeof buf, "#%s*%02X\n", body, xor_sum(body, body + strlen(body)));
  pi.write(buf);
}
void ack(long seq, const char *res) { char b[40]; snprintf(b, sizeof b, "A,%ld,%s", seq, res); send(b); }
int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}
bool next_long(char *&p, long &v) {            // ",<int>" -> v
  if (*p != ',') return false;
  char *e; v = strtol(p + 1, &e, 10);
  if (e == p + 1) return false;
  p = e; return true;
}
void handle_pi(char *s, uint8_t n) {
  if (n < 5 || s[0] != '$') return;
  char *star = (char *)memchr(s, '*', n);
  if (!star || star + 3 > s + n) return;
  int h = hexval(star[1]), l = hexval(star[2]);
  if (h < 0 || l < 0 || xor_sum(s + 1, star) != (uint8_t)(h * 16 + l)) return;   // corrupt: ignore silently
  *star = '\0';
  char *p = s + 2;
  long seq;
  if (!next_long(p, seq)) return;
  switch (s[1]) {
    case 'C': {
      if (*p != ',' || !strchr("SDP", p[1]) || p[2] != ',') { ack(seq, "BAD"); return; }
      char m = p[1]; p += 2;
      long eff, a;
      if (!next_long(p, eff) || !next_long(p, a) || *p || eff < 0 || eff > ESC_MAX_OFFSET) { ack(seq, "BAD"); return; }
      if (mode != M_AUTO) { ack(seq, "NOTAUTO"); return; }
      if (pi_failsafe && m != 'S') { ack(seq, "FAILSAFE"); return; }   // re-arm only with a stop
      pi_failsafe = false;
      if (m != pi_drive || (m == 'D' && (a == 0) != (pi_arg == 0.0f))) i_term = 0.0f;
      pi_drive = m; pi_effort = (int)eff; pi_arg = a / 1000.0f;
      last_pi_ms = millis();
      ack(seq, "OK");
      return;
    }
    case 'V': {
      long t, li;
      if (!next_long(p, t) || !next_long(p, li) || *p || t < 0 || t > SERVO_MAX || li < 0 || li > SERVO_MAX) {
        ack(seq, "BAD"); return;
      }
      if (mode != M_AUTO) { ack(seq, "NOTAUTO"); return; }
      pi_tilt = (int)t; pi_lift = (int)li;
      ack(seq, "OK");
      return;
    }
    case 'K': {
      float v[6];
      for (int i = 0; i < 6; i++) {
        if (*p != ',') { ack(seq, "BAD"); return; }
        char *e; v[i] = strtof(p + 1, &e);
        if (e == p + 1) { ack(seq, "BAD"); return; }
        p = e;
      }
      if (*p || v[5] <= 0) { ack(seq, "BAD"); return; }
      kp_head = v[0]; kff = v[1]; kp = v[2]; ki = v[3]; i_max = v[4]; w_max = v[5];
      ack(seq, "OK");
      return;
    }
    default:
      ack(seq, "BAD");
  }
}
char line[96];
uint8_t line_len = 0;
void read_pi() {
  while (pi.available()) {
    char c = (char)pi.read();
    if (c == '$') line_len = 0;
    if (c == '\n' || c == '\r') { line[line_len] = '\0'; handle_pi(line, line_len); line_len = 0; }
    else if (line_len < sizeof(line) - 1) line[line_len++] = c;
    else line_len = 0;                          // too long: drop
  }
}

void last_status_now(uint32_t now);

// ---------------- control ----------------
float wrap_pi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }

// yaw-rate PID (+ heading hold when w_target == 0 and hold allowed). Returns the steering offset (+ = turn left).
float steer_pid(float w_target, bool hold, float limit, float dt) {
  if (hold) {
    if (!holding) { heading_ref = yaw; holding = true; }
    w_target = constrain(kp_head * wrap_pi(heading_ref - yaw), -w_max, w_max);
  } else {
    holding = false;
  }
  float e = w_target - gz;
  float s = kff * w_target + kp * e + i_term;
  saturated = fabsf(s) > limit;
  if (saturated) s = constrain(s, -limit, limit);
  else i_term = constrain(i_term + ki * e * dt, -i_max, i_max);     // no integration while saturated
  return s;
}

int stick(int c) {                              // receiver channel -> -500..500 us with deadzone
  int v = constrain((int)ch[c], 1000, 2000) - 1500;
  return abs(v) < STICK_DEADZONE ? 0 : v;
}

void run_manual(float dt) {
  float fwd = stick(CH_THROTTLE) * MANUAL_SCALE;
  float st = stick(CH_STEER);                   // stick right = +
  // the stick sets a yaw rate and the PID holds it; centred steer while driving holds the heading
  float w = -st / 500.0f * MANUAL_W_MAX;        // right stick -> negative (clockwise) yaw rate
  float steer = (fwd == 0.0f && st == 0) ? 0.0f : steer_pid(w, st == 0, ESC_MAX_OFFSET, dt);
  if (fwd == 0.0f && st == 0) { holding = false; i_term = 0.0f; }   // sticks centred: stand still
  // steering priority: shrink forward so neither side passes the clamp
  float room = ESC_MAX_OFFSET - fabsf(steer);
  fwd = constrain(fwd, -room, room);
  write_esc(fwd + steer, fwd - steer);         // + steer = left turn: right side faster
  write_servos(ch[CH_TILT], ch[CH_LIFT]);
}

void run_auto(float dt) {
  if (pi_failsafe || pi_drive == 'S') {
    holding = false; i_term = 0.0f;
    write_esc(0, 0);
  } else if (pi_drive == 'P') {                // turn on the spot, open loop at the Pi's effort
    holding = false; i_term = 0.0f;
    float d = pi_arg >= 0 ? 1.0f : -1.0f;      // + = left: right side forward, left side back
    write_esc(d * pi_effort, -d * pi_effort);
  } else {                                     // 'D': forward, never a wheel backward
    float steer = steer_pid(pi_arg, pi_arg == 0.0f, (float)pi_effort, dt);
    write_esc(pi_effort + steer, pi_effort - steer);
  }
  write_servos(pi_tilt, pi_lift);              // held through a Pi failsafe: a lifted load must not drop; OFF releases
}

void update_mode(uint32_t now) {
  rx_ok = now - last_rx_ms < RX_TIMEOUT_MS;
  char want;
  uint16_t v = ch[CH_MODE];
  if (!rx_ok || v < 1250) want = M_OFF;
  else if (v > 1750) want = M_MANUAL;           // operator 2026-12-17: middle = AUTO, high = MANUAL
  else if (v >= 1300 && v <= 1700) want = M_AUTO;
  else want = (mode == M_OFF) ? M_OFF : mode;      // between bands: keep the current mode (hysteresis)
  if (want != mode_candidate) { mode_candidate = want; candidate_since = now; }
  uint32_t need = want == M_OFF ? 0 : (want == M_AUTO ? AUTO_ENTER_MS : MANUAL_ENTER_MS);   // OFF at once
  if (want != mode && now - candidate_since >= need) {
    char prev = mode;
    mode = want;
    i_term = 0.0f; holding = false;
    pi_failsafe = true; pi_drive = 'S';         // entering/leaving AUTO: wait for a fresh stop from the Pi
    if (mode == M_AUTO && prev == M_MANUAL) { pi_tilt = out_tilt; pi_lift = out_lift; }   // hold the servos
    else { pi_tilt = pi_lift = 0; }
    last_status_now(now);
  }
}

// ---------------- status ----------------
uint32_t last_status = 0;
void last_status_now(uint32_t now) {
  last_status = now;
  int flags = (calibrated ? 1 : 0) | (i2c_error ? 2 : 0) | (saturated ? 4 : 0) | (watchdog_reset ? 8 : 0);
  char b[110];
  snprintf(b, sizeof b, "M,%lu,%c,%d,%d,%d,%d,%d,%d,%ld,%d", (unsigned long)now, mode, rx_ok ? 1 : 0,
           pi_failsafe ? 1 : 0, out_right, out_left, out_tilt, out_lift, lroundf(yaw * 1000), flags);
  send(b);
}

// ---------------- main ----------------
uint32_t next_loop = 0;

void setup() {
  pwm.setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PB4);
  pwm.setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PB5);
  pwm.setMode(3, TIMER_OUTPUT_COMPARE_PWM1, PB0);
  pwm.setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB1);
  pwm.setOverflow(20000, MICROSEC_FORMAT);     // 50 Hz
  all_safe();                                  // neutral / released before anything else
  pwm.resume();
  pinMode(PC13, OUTPUT);
  pi.begin(115200);
  rx.begin(115200);
  watchdog_reset = IWatchdog.isReset(true);
  IWatchdog.begin(500000);
  i2c_recover();
  i2c_error = !mpu_init();
  calibrate_gyro();
  for (int i = 0; i < 14; i++) ch[i] = 1500;
  ch[CH_MODE] = 1000;
  next_loop = micros();
}

void loop() {
  read_ibus();
  read_pi();
  uint32_t now_us = micros();
  if ((int32_t)(now_us - next_loop) < 0) return;
  next_loop += LOOP_US;
  if ((int32_t)(now_us - next_loop) > 50000) next_loop = now_us + LOOP_US;   // fell far behind: resync
  const float dt = LOOP_US * 1e-6f;
  uint32_t now = millis();

  float z;
  if (gyro_z_raw(z)) {
    i2c_error = false;
    gz = z - bias_z;
    bool moving = out_right != NEUTRAL || out_left != NEUTRAL;
    if (moving) moving_ms = now;
    if (!moving && now - moving_ms > 500 && fabsf(gz) < 1.5f * 3.14159265f / 180.0f) bias_z += 0.005f * gz;  // parked
    else yaw += gz * dt;
  } else {
    i2c_error = true;
    gz = 0.0f;                                 // no gyro this tick: feed-forward only
    i2c_recover(); mpu_init();
  }

  update_mode(now);
  if (mode == M_AUTO && !pi_failsafe && now - last_pi_ms > PI_TIMEOUT_MS) { pi_failsafe = true; pi_drive = 'S'; }

  if (mode == M_MANUAL) run_manual(dt);
  else if (mode == M_AUTO) run_auto(dt);
  else { holding = false; i_term = 0.0f; all_safe(); }

  if (now - last_status >= 100) {
    last_status_now(now);
    char b[80];
    if (rx_ok) snprintf(b, sizeof b, "R,%lu,%u,%u,%u,%u,%u,%u", (unsigned long)now, ch[0], ch[1], ch[2], ch[3], ch[4], ch[5]);
    else snprintf(b, sizeof b, "R,%lu,0,0,0,0,0,0", (unsigned long)now);
    send(b);
  }
  // LED: off = OFF, slow blink = MANUAL, fast blink = AUTO (active low)
  digitalWrite(PC13, mode == M_OFF ? HIGH : ((now / (mode == M_MANUAL ? 500 : 100)) % 2));
  IWatchdog.reload();
}
