// STM32F401 Black Pill: low-level worker for the rover drive (operator 2026-12-17).
// The Pi plans and sends every command; this board only drives the ESC and reads the MPU6050:
//   - ESC pulses on PB4 (right channel) / PB5 (left), TIM3 hardware PWM at 50 Hz, forward = below 1500 us.
//   - MPU6050 on I2C1 PB6 (SCL) / PB7 (SDA), read at 200 Hz; bias calibrated at boot while the ESC arms at neutral.
//   - Heading/yaw-rate PID (cascade: heading P -> yaw-rate FF + PI) keeps the rover on the line the Pi asked for.
// Research: docs/research/agy_stm32_pid_protocol_speed_2026-12-17.md. Protocol: docs/STM32_PROTOCOL.md.
//
// Pi -> STM32 (ASCII, XOR checksum of the chars between '$' and '*', 2 hex digits):
//   $C,<seq>,<mode>,<effort_us>,<arg>*XX   at >= 10 Hz
//        mode S stop | H hold heading arg (mrad) | R yaw rate arg (mrad/s, + = left) | P pivot, direction = sign(arg)
//        effort_us: forward pulse offset (H, R) or pivot pulse offset (P), 0..MAX_OFFSET
//   $K,<kp_head>,<kff_rate>,<kp_rate>,<ki_rate>,<i_max>,<w_max>*XX   gains (rate in us per rad/s, w_max rad/s)
//   $Z*XX   yaw := 0 (heading reference)
// STM32 -> Pi:
//   #I,<ms>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<yaw>*XX   50 Hz: gyro mrad/s (bias removed), accel mm/s^2, yaw mrad
//   #S,<ms>,<seq>,<mode>,<right_us>,<left_us>,<flags>*XX   10 Hz: flags 1 failsafe, 2 gyro calibrated, 4 I2C error,
//                                                          8 steering saturated
// Safety: neutral before anything else at power-up, neutral if no valid $C for 300 ms (then only an S command
// re-arms), hard pulse clamp, drive modes never run a wheel backward, I2C hang recovery, 0.5 s independent watchdog.
#include <Arduino.h>
#include <IWatchdog.h>
#include <Wire.h>

static const int NEUTRAL = 1500;
static const int MAX_OFFSET = 300;          // us from neutral, hard clamp (today: drive 178, pivot 236)
static const uint32_t CMD_TIMEOUT_MS = 300;
static const uint32_t LOOP_US = 5000;       // 200 Hz control loop
static const float GYRO_Z_SIGN = 1.0f;      // + = left turn reads positive (verified on the Pi 2026-12-17); re-check here
static const uint8_t MPU_ADDR = 0x68;

HardwareTimer pwm(TIM3);                    // CH1 = PB4 right, CH2 = PB5 left
HardwareSerial link(PA10, PA9);             // RX <- Pi pin 8 (TX), TX -> Pi pin 10 (RX)

// gains: defaults from the research table; the Pi sends its own with $K at start
float kp_head = 2.0f, kff_rate = 75.0f, kp_rate = 45.0f, ki_rate = 25.0f, i_max = 120.0f, w_max = 1.2f;

char mode = 'S';
int effort = 0;
float arg = 0.0f;
uint16_t seq = 0;
uint32_t last_cmd_ms = 0;
bool failsafe = true;                       // start failed-safe: wait for an S command
bool calibrated = false, i2c_error = false, saturated = false;
int right_us = NEUTRAL, left_us = NEUTRAL;

float gx = 0, gy = 0, gz = 0, ax = 0, ay = 0, az = 0;   // rad/s (bias removed), m/s^2
float bias[3] = {0, 0, 0};
float yaw = 0.0f, i_term = 0.0f, heading_ref = 0.0f;
char prev_mode = 'S';
uint32_t stopped_since = 0;

// ---------- ESC ----------
void out(int r, int l) {
  right_us = constrain(r, NEUTRAL - MAX_OFFSET, NEUTRAL + MAX_OFFSET);
  left_us = constrain(l, NEUTRAL - MAX_OFFSET, NEUTRAL + MAX_OFFSET);
  pwm.setCaptureCompare(1, right_us, MICROSEC_COMPARE_FORMAT);
  pwm.setCaptureCompare(2, left_us, MICROSEC_COMPARE_FORMAT);
}
// forward offsets (us, >= 0 forward) -> pulses; forward is below neutral on this ESC wiring
void drive_offsets(float r_off, float l_off) { out(NEUTRAL - (int)lroundf(r_off), NEUTRAL - (int)lroundf(l_off)); }

// ---------- MPU6050 ----------
void i2c_recover() {                        // a reset mid-read can leave the MPU_ADDR holding SDA low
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
  return mpu_write(0x6B, 0x00)      // wake, internal clock (v1: CLKSEL=1 hung the chip)
      && mpu_write(0x19, 4)          // 1 kHz / (1 + 4) = 200 Hz
      && mpu_write(0x1A, 3)          // DLPF 44 Hz against motor vibration
      && mpu_write(0x1B, 1 << 3)     // gyro +-500 deg/s, 65.5 LSB per deg/s
      && mpu_write(0x1C, 0);         // accel +-2 g, 16384 LSB per g
}

bool mpu_read(float raw[6]) {        // gyro rad/s (no bias removal), accel m/s^2
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { int16_t h = Wire.read(); v[i] = (int16_t)((h << 8) | Wire.read()); }
  const float A = 9.80665f / 16384.0f, G = (3.14159265f / 180.0f) / 65.5f;
  raw[0] = v[4] * G; raw[1] = v[5] * G; raw[2] = v[6] * G * GYRO_Z_SIGN;
  raw[3] = v[0] * A; raw[4] = v[1] * A; raw[5] = v[2] * A;
  return true;
}

// 3 s at standstill (the ESC arms at neutral meanwhile); retried while the rover is moved or the bus fails
void calibrate_bias() {
  for (int attempt = 0; attempt < 5 && !calibrated; attempt++) {
    double s[3] = {0, 0, 0}, sz2 = 0; int n = 0;
    for (int i = 0; i < 700; i++) {
      float raw[6];
      IWatchdog.reload();
      if (mpu_read(raw) && i >= 100) { for (int k = 0; k < 3; k++) s[k] += raw[k]; sz2 += raw[2] * raw[2]; n++; }
      delay(5);
    }
    if (n < 400) { i2c_recover(); mpu_init(); continue; }
    double mz = s[2] / n, sd = sqrt(fmax(0.0, sz2 / n - mz * mz));
    if (sd < 0.5 * 3.14159265 / 180.0) {      // < 0.5 deg/s: standing still
      for (int k = 0; k < 3; k++) bias[k] = s[k] / n;
      calibrated = true;
    }
  }
}

// ---------- protocol ----------
uint8_t xor_sum(const char *a, const char *b) { uint8_t x = 0; for (; a < b; a++) x ^= (uint8_t)*a; return x; }

void send(const char *body) {        // body without '#'; adds checksum
  char buf[128];
  snprintf(buf, sizeof buf, "#%s*%02X\n", body, xor_sum(body, body + strlen(body)));
  link.write(buf);
}

int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void handle(char *s, uint8_t n) {    // s = "$....*XX", n = length
  if (n < 5 || s[0] != '$') return;
  char *star = (char *)memchr(s, '*', n);
  if (!star || star + 3 > s + n) return;
  int h = hexval(star[1]), l = hexval(star[2]);
  if (h < 0 || l < 0 || xor_sum(s + 1, star) != (uint8_t)(h * 16 + l)) return;
  *star = '\0';
  char *p = s + 1;
  if (p[0] == 'C' && p[1] == ',') {
    char *e; long q = strtol(p + 2, &e, 10); if (*e != ',') return;
    char m = e[1]; if (e[2] != ',') return;
    long eff = strtol(e + 3, &e, 10); if (*e != ',') return;
    long a = strtol(e + 1, &e, 10); if (*e != '\0') return;
    if (!strchr("SHRP", m) || eff < 0 || eff > MAX_OFFSET) return;
    if (failsafe && m != 'S') return;  // after a failsafe only a stop re-arms (no sudden resume)
    failsafe = false;
    seq = (uint16_t)q; mode = m; effort = (int)eff; arg = a / 1000.0f;
    last_cmd_ms = millis();
  } else if (p[0] == 'K' && p[1] == ',') {
    float v[6]; char *e = p + 1;
    for (int i = 0; i < 6; i++) { if (*e != ',') return; v[i] = strtof(e + 1, &e); }
    if (*e != '\0') return;
    kp_head = v[0]; kff_rate = v[1]; kp_rate = v[2]; ki_rate = v[3]; i_max = v[4]; w_max = v[5];
  } else if (p[0] == 'Z' && p[1] == '\0') {
    yaw = 0.0f; heading_ref = 0.0f;
  }
}

// ---------- control ----------
float wrap_pi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }

void control(float dt) {
  char m = failsafe ? 'S' : mode;
  if (m != prev_mode) { i_term = 0.0f; if (m == 'H') heading_ref = arg; prev_mode = m; }
  saturated = false;
  if (m == 'S') { out(NEUTRAL, NEUTRAL); return; }
  if (m == 'P') {                    // turn on the spot, open loop at the offset the Pi chose
    float d = arg >= 0 ? 1.0f : -1.0f;           // + = left: right side forward, left side back
    drive_offsets(d * effort, -d * effort);
    return;
  }
  // H or R: forward effort plus a steering correction from the cascade
  float w_ref;
  if (m == 'H') { heading_ref = arg; w_ref = constrain(kp_head * wrap_pi(heading_ref - yaw), -w_max, w_max); }
  else w_ref = constrain(arg, -w_max, w_max);
  float e = w_ref - gz;
  float steer = kff_rate * w_ref + kp_rate * e + i_term;
  float lim = (float)effort;                     // never more than the forward effort: no wheel runs backward
  if (steer > lim || steer < -lim) {
    saturated = true;
    steer = constrain(steer, -lim, lim);
  } else {
    i_term = constrain(i_term + ki_rate * e * dt, -i_max, i_max);   // integrate only when not saturated
  }
  drive_offsets(effort + steer, effort - steer); // + steer = turn left: right side faster
}

// ---------- main ----------
char line[96];
uint8_t len = 0;
uint32_t next_loop = 0, last_imu = 0, last_status = 0;

void setup() {
  pwm.setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PB4);
  pwm.setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PB5);
  pwm.setOverflow(20000, MICROSEC_FORMAT);   // 50 Hz
  out(NEUTRAL, NEUTRAL);                     // neutral before anything else
  pwm.resume();
  pinMode(PC13, OUTPUT);
  link.begin(115200);
  IWatchdog.begin(500000);
  i2c_recover();
  i2c_error = !mpu_init();
  calibrate_bias();
  next_loop = micros();
}

void loop() {
  while (link.available()) {
    char c = (char)link.read();
    if (c == '$') len = 0;
    if (c == '\n' || c == '\r') { line[len] = '\0'; handle(line, len); len = 0; }
    else if (len < sizeof(line) - 1) line[len++] = c;
    else len = 0;
  }
  uint32_t now_us = micros();
  if ((int32_t)(now_us - next_loop) < 0) return;
  next_loop += LOOP_US;
  if ((int32_t)(now_us - next_loop) > 50000) next_loop = now_us + LOOP_US;   // fell far behind: resync
  const float dt = LOOP_US * 1e-6f;
  uint32_t now = millis();

  float raw[6];
  if (mpu_read(raw)) {
    i2c_error = false;
    gx = raw[0] - bias[0]; gy = raw[1] - bias[1]; gz = raw[2] - bias[2];
    ax = raw[3]; ay = raw[4]; az = raw[5];
    bool still = (failsafe || mode == 'S') && now - stopped_since > 500;
    if (still && fabsf(gz) < 1.5f * 3.14159265f / 180.0f) {
      bias[2] += 0.005f * gz;                    // track slow bias drift while parked; yaw frozen
    } else {
      yaw += gz * dt;
    }
  } else {
    i2c_error = true;
    gz = 0.0f;                                   // no gyro: steer on feed-forward only this tick
    i2c_recover(); mpu_init();
  }
  if (!(failsafe || mode == 'S')) stopped_since = now;

  if (!failsafe && now - last_cmd_ms > CMD_TIMEOUT_MS) failsafe = true;
  control(dt);

  if (now - last_imu >= 20) {                    // 50 Hz
    last_imu = now;
    char b[110];
    snprintf(b, sizeof b, "I,%lu,%d,%d,%d,%d,%d,%d,%ld", (unsigned long)now,
             (int)lroundf(gx * 1000), (int)lroundf(gy * 1000), (int)lroundf(gz * 1000),
             (int)lroundf(ax * 1000), (int)lroundf(ay * 1000), (int)lroundf(az * 1000), lroundf(yaw * 1000));
    send(b);
  }
  if (now - last_status >= 100) {                // 10 Hz
    last_status = now;
    int flags = (failsafe ? 1 : 0) | (calibrated ? 2 : 0) | (i2c_error ? 4 : 0) | (saturated ? 8 : 0);
    char b[80];
    snprintf(b, sizeof b, "S,%lu,%u,%c,%d,%d,%d", (unsigned long)now, seq, failsafe ? 'S' : mode,
             right_us, left_us, flags);
    send(b);
  }
  digitalWrite(PC13, failsafe ? ((now / 100) % 2) : LOW);   // fast blink = failsafe, steady = driving
  IWatchdog.reload();
}
