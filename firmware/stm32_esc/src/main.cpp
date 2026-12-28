// STM32F401 Black Pill: rover low-level controller (operator 2026-12-17). Based on the operator's race-bot code
// (receiver -> ESC with gyro yaw correction), extended with modes, a yaw-rate PID, the Pi link and two servos.
//
// The transmitter is the commander: CH6 (3-position switch) selects the mode, read from the FlySky i-BUS receiver.
//   OFF  (~1000 us, also the transmitter failsafe): no action at all whatever the other channels say: ESC neutral,
//                   servos released (no pulses), Pi refused.
//   MANUAL (~1500): only the receiver: sticks drive with the gyro yaw-rate PID (always on); CH3 tilt, CH5 lift.
//                   Pi drive/servo commands are refused (acked NOTAUTO).
//   AUTO (~2000):   the board tells the Pi (#E,<ms>,A) and then does what the Pi commands, with the PID; each
//                   command is acked.
//   Receiver lost (no valid i-BUS frame for RX_TIMEOUT_MS) or CH6 out of range = OFF.
//   NOTE: the FS-iA6B keeps sending its last channels when the TRANSMITTER is lost; set the transmitter's failsafe
//   (FS-i6: System setup > Failsafe) with CH6 at OFF so a lost link means OFF here.
//
// Pins (docs/STM32_WIRING.md, operator 2026-12-17):
//   i-BUS in PA3 (USART2 RX) | Pi: PA9 TX -> Pi GPIO15 RX, PA10 RX <- Pi GPIO14 TX (USART1, 115200)
//   MPU6050 I2C1 PB6 SCL / PB7 SDA (0x68) | ESC left PB9 (TIM4 CH4; PB0 died 2026-12-25), right PB1 (TIM3 CH4)
//   lift encoder AS5600 on the same I2C1 (0x36, operator 2026-12-25; the lift's servo board is gone); the lift motor's
//   signal on PB5 runs until the encoder shows the wanted angle (lift.h). MANUAL: CH5; AUTO: the bucket routines and $V.
//   tilt servo PB4 (TIM3 CH1), lift PB5 (TIM3 CH2) (swapped by the operator 2026-12-25). ESC forward = above 1500 us (2026-12-26).
//
// Pi -> STM32 (ASCII line, '*XX' = XOR of the chars between '$' and '*'):
//   $C,<seq>,<mode>,<effort_us>,<arg>*XX   drive: S stop | D drive forward effort_us at yaw rate arg mrad/s (+ left;
//                                           0 = hold the heading it had when the rate went to 0) | B same backward
//                                           (operator 2026-12-17 test sequence) | P pivot at
//                                           effort_us, direction sign(arg). Send >= 10 Hz (keep-alive).
//   $V,<seq>,<tilt_us>,<lift_us>*XX        servos: 500..2500 us, 0 = release (no pulses)
//   $K,<seq>,<kp_head>,<kff>,<kp>,<ki>,<i_max>,<w_max>*XX   yaw PID gains (us per rad/s; w_max rad/s)
//   $T,<seq>,<id>,<effort_us>,<angle_mrad>*XX   turn on the spot by angle (+ left) at effort_us, measured with the
//                                           gyro; stops by itself and reports #D. Repeat the same id as keep-alive
//                                           (a repeat after it finished re-sends the report). A $C cancels it.
//   $X,<seq>,<id>,<E|D>*XX                 bucket routine (operator 2026-12-22): E excavate | D dump, run here with its
//                                           own servo moves and drive; repeat the same id as keep-alive (a repeat after
//                                           it finished re-sends the report). A $C or $T cancels it; $V is refused (BUSY).
// STM32 -> Pi:
//   #A,<seq>,<result>*XX                   ack for each command: OK | NOTAUTO | FAILSAFE | BAD
//   #D,<id>,<result>,<turned_mrad>*XX       turn finished: OK (reached; measured 0.3 s after stopping, so the coast is
//                                           included) | TIMEOUT (did not get there: stuck) | ABORT (cancelled, mode
//                                           change or Pi silent). Sent 3 times.
//   #X,<id>,<result>,<tilt_us>,<lift_us>*XX bucket routine finished: OK | ABORT (cancelled, mode change or Pi silent);
//                                           the servos are held at the pulses given. Sent 3 times.
//   #M,<ms>,<mode>,<rx>,<fs>,<right_us>,<left_us>,<tilt_us>,<lift_us>,<yaw_mrad>,<flags>*XX   10 Hz + on mode change
//   #R,<ms>,<ch1>,...,<ch6>*XX             10 Hz: receiver channels in us (0 = receiver lost), for checking the transmitter
//   #L,<ms>,<raw>,<status>,<agc>,<enc_errors>,<mpu_errors>,<lift_pulse>,<lift_stuck>,<lift_deg>*XX   10 Hz: lift encoder AS5600: raw angle 0..4095 (-1 = no
//                                           answer), status 32 magnet seen | 16 too weak | 8 too strong, agc gain, failed
//                                           reads of the encoder and of the MPU since start (same I2C bus)
//   #G,<ms>,<nose_up_mrad>,<left_up_mrad>*XX   20 Hz: how the rover stands (operator 2026-12-28), from the Madgwick filter: angle of the board's
//                                           x axis and of its y axis above the horizontal
//   #E,<ms>,<mode>*XX                       on every mode change, sent 3 times (O off, M manual, A auto: Pi takes over)
//        mode O/M/A, rx 1 = receiver frames ok, fs 1 = Pi link failsafe, flags: 1 gyro calibrated, 2 I2C error,
//        4 steering saturated, 8 the last reset was the watchdog, 16 MPU configuration was found wrong and re-applied
//        since the last status, 32 gyro bias being re-measured (rover must stand still a moment)
//
// Safety: ESC neutral and servos released before anything else; any doubt -> neutral. Pi link failsafe 300 ms in AUTO
// (re-armed only by a stop command), receiver timeout, hard pulse clamps, I2C hang recovery, 0.5 s watchdog.
#include <Arduino.h>
#include <IWatchdog.h>
#include <Wire.h>
#include "lift.h"

// ---------------- configuration ----------------
static const int NEUTRAL = 1500;
static const int ESC_MAX_OFFSET = 300;         // us from neutral, hard clamp on the drive
static const float FWD_SIGN = 1.0f;            // forward effort -> pulse above 1500 (operator 2026-12-26: it drove backwards)
static const int SERVO_MIN = 500, SERVO_MAX = 2500;
static const uint32_t RX_TIMEOUT_MS = 100;     // i-BUS frames every ~7 ms
static const uint32_t MANUAL_ENTER_MS = 25, AUTO_ENTER_MS = 50;   // switch must settle this long (OFF is immediate)
static const uint32_t PI_TIMEOUT_MS = 300;
static const uint32_t LOOP_US = 5000;          // 200 Hz
static const uint8_t MPU_ADDR = 0x68;

// receiver channels (0-based i-BUS index; CH1 = 0), operator 2026-12-22: CH1 steer, CH2 throttle, CH3 tilt, CH5 lift,
// CH6 mode; CH4 not used. The gyro is always on (no assist switch).
static const int CH_STEER = 0, CH_THROTTLE = 1, CH_TILT = 2, CH_LIFT = 4, CH_MODE = 5;
static const int STICK_DEADZONE = 5;           // us around 1500 (operator 2026-12-17)
static const float MANUAL_SCALE = 0.6f;        // full stick (500 us) -> 300 us offset
static const float MANUAL_W_MAX = 2.0f;        // rad/s for full steer stick

// ---------------- hardware ----------------
HardwareTimer pwm(TIM3);                       // CH1 PB4 tilt, CH2 PB5 lift, CH4 PB1 ESC right
HardwareTimer pwm_right(TIM4);                 // CH4 PB9 ESC left
HardwareSerial &pi = Serial1;                  // USART1 RX PA10 / TX PA9 (the core's own instance)
HardwareSerial rx(PA3, PA2);                   // USART2: i-BUS on PA3 (PA2 = its TX, unused, left unconnected)

// ---------------- state ----------------
enum Mode { M_OFF = 'O', M_MANUAL = 'M', M_AUTO = 'A' };
char mode = M_OFF, mode_candidate = M_OFF;
uint32_t candidate_since = 0;
bool watchdog_reset = false;
bool mpu_fixed = false, rebias = false;        // config found wrong and re-applied / bias must be re-measured
uint32_t last_mpu_check = 0;
float rebias_sum[3] = {0, 0, 0};
int rebias_n = 0;
uint16_t ch[14];
uint32_t last_rx_ms = 0;
bool rx_ok = false;

// Pi drive command
char pi_drive = 'S';
int pi_effort = 0;
float pi_arg = 0.0f;
uint32_t last_pi_ms = 0;
// turn by angle (operator 2026-12-19: the Pi asks for an angle, this board turns it with the gyro and reports done)
static const float TURN_LEAD_S = 0.06f;        // stop this early (x the turn rate): the rover coasts a little
long turn_id = -1;
bool turn_active = false, turn_settling = false;
float turn_target = 0.0f, turn_start_yaw = 0.0f;
uint32_t turn_start_ms = 0, turn_stop_ms = 0;
char turn_last[48] = "";                       // last #D body, re-sent if the Pi repeats a finished id
void finish_turn(const char *result);
// bucket routines (operator 2026-12-22): the v1 EXCAVATE / DUMP sequence (zane_v1 rover-core bucket_routines.py, tuned
// on sand 2026-12-09) with the v2 poses the operator set by transmitter 2026-12-22. Pulses in us; drive offsets + forward.
static const float B_US_PER_DEG = 2000.0f / 270.0f;   // the v1 degree values: 270 deg servo over 500..2500 us
static const int B_IDLE_T = 1137, B_IDLE_L = 900 + 2 * LIFT_TOP;    // idle / carry pose, lift at the top (lift: operator 2026-12-28, tilt 2026-12-27)
static const int B_DIG_T = 1110, B_DIG_L = 900;       // excavate entry pose, lift 0 deg
static const int B_DUMP_T = 2100, B_DUMP_L = 900 + 2 * 172;    // dump pose, lift 172 deg, below idle (operator 2026-12-28, 20 mm pulley)
static const int B_DIG_END_T = B_DIG_T - (int)(20 * B_US_PER_DEG + 0.5f);   // v1: curls 20 deg while scooping (less us = curl, more = tip since 2026-12-26)
static const int B_TILT_MIN = 902;             // lowest tilt the operator has driven; the shake stays above it
static const float B_SHAKE_US = 30 * B_US_PER_DEG, B_SHAKE_HZ = 2.5f;      // v1: tilt shake +-30 deg at 2.5 Hz
static const float B_MOVE_US_S = 60 * B_US_PER_DEG;   // v1: 60 deg/s repositioning moves
static const int B_ENTRY_US = -95, B_SCOOP_US = -150, B_DUMP_US = 95;   // v1 -0.12 / -1.2 / +0.12 m/s: 95 is the least
                                                                         // that moves; scoop 300 -> 150 (operator, arena 2026-12-22)
static const uint32_t B_ENTRY_MS = 3000, B_SCOOP_MS = 9000, B_DUMP_HOLD_MS = 1000, B_DUMP_MS = 4000;
struct BSeg { uint32_t ms; int t0, l0, t1, l1, drive; bool shake; };
BSeg bseg[6];
int bseg_n = 0, bseg_i = 0;
uint32_t bseg_start = 0;
long bucket_id = -1;
bool bucket_active = false;
char bucket_last[40] = "";                     // last #X body, re-sent if the Pi repeats a finished id
void finish_bucket(const char *result);
void start_bucket(long id, char routine);
bool pi_failsafe = true;                       // start failed-safe: a stop command arms it
int pi_tilt = 0, pi_lift = 0;                  // 0 = released

// yaw control
float kp_head = 2.0f, kff = 75.0f, kp = 45.0f, ki = 25.0f, i_max = 120.0f, w_max = 1.2f;
float gz = 0.0f, yaw = 0.0f, i_term = 0.0f, heading_ref = 0.0f;   // gz = earth yaw rate, yaw unwrapped (rad)
float yaw_prev_wrapped = 0.0f;
uint32_t last_imu_us = 0;
bool holding = false, calibrated = false, i2c_error = false, saturated = false;
uint32_t moving_ms = 0;

Lift lift_ctl;
#define LIFT_ZERO_RAW 96                       // what the encoder reads at lift 0 = excavate (operator 2026-12-28, 20 mm pulley). Taken with a weak magnet that
                                               // has moved since: measure dig, dump and idle again (bench/lift_pose.py)
static const float LIFT_ZERO = LIFT_ZERO_RAW * 360.0f / 4096;
int lift_sig = 0;                              // pulse on PB5, 0 = none
extern int enc_raw, enc_status;
int out_right = NEUTRAL, out_left = NEUTRAL, out_tilt = 0, out_lift = 0;

// ---------------- outputs ----------------
void set_channel(int c, int us) {              // us == 0 -> no pulses
  if (c == 3) pwm_right.setCaptureCompare(4, us, MICROSEC_COMPARE_FORMAT);   // left ESC: TIM4 CH4
  else pwm.setCaptureCompare(c, us, MICROSEC_COMPARE_FORMAT);
}
void write_esc(float right_off, float left_off) {   // forward offsets in us (+ forward)
  out_right = constrain(NEUTRAL + (int)lroundf(FWD_SIGN * right_off), NEUTRAL - ESC_MAX_OFFSET, NEUTRAL + ESC_MAX_OFFSET);
  out_left = constrain(NEUTRAL + (int)lroundf(FWD_SIGN * left_off), NEUTRAL - ESC_MAX_OFFSET, NEUTRAL + ESC_MAX_OFFSET);
  set_channel(4, out_right);                   // 2026-12-26: turning was right while forward was reversed, so the ESC on PB1
  set_channel(3, out_left);                    // drives the right side and the one on PB9 the left
}
void write_servos(int tilt, int lift) {
  out_tilt = tilt ? constrain(tilt, SERVO_MIN, SERVO_MAX) : 0;
  out_lift = lift ? constrain(lift, SERVO_MIN, SERVO_MAX) : 0;
  lift_sig = lift_ctl.step(out_lift, fmodf(LIFT_ZERO + 360.0f - enc_raw * (360.0f / 4096), 360.0f), enc_raw >= 0 && (enc_status & 32), millis());
  if (lift_sig) lift_sig = 2 * NEUTRAL - lift_sig;   // motor turns the other way (operator 2026-12-26); the angle above is counted that way too
  set_channel(2, lift_sig);
  set_channel(1, out_tilt);
}
int lift_now_us() { return constrain(900 + (int)lroundf((lift_ctl.pos - lift_ctl.low) * 2), 900, 1800); }   // the command that is where the lift stands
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
bool mpu_read_reg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU_ADDR, 1) != 1) return false;
  val = Wire.read();
  return true;
}
// 2026-12-19: the yaw once read exactly 2x the real rotation = the gyro at its power-on default (+-250 deg/s) read as
// +-500. So the configuration is written, read back and checked, and re-checked every second in the loop.
static const uint8_t GYRO_CFG = 1 << 3;          // +-500 deg/s, 65.5 LSB per deg/s
bool mpu_config_ok() {
  uint8_t pwr, gyro;
  return mpu_read_reg(0x6B, pwr) && mpu_read_reg(0x1B, gyro) && !(pwr & 0x40) && (gyro & 0x18) == GYRO_CFG;
}
bool mpu_init() {
  uint8_t who;
  if (!mpu_read_reg(0x75, who)) return false;
  if (who != 0x68 && who != 0x70 && who != 0x72 && who != 0x98) return false;   // genuine + common clone IDs
  if (!(mpu_write(0x6B, 0x00)                  // wake, internal clock (v1: CLKSEL=1 hung the chip)
        && mpu_write(0x19, 4)                  // 200 Hz
        && mpu_write(0x1A, 3)                  // DLPF 44 Hz (motor vibration)
        && mpu_write(0x1B, GYRO_CFG)
        && mpu_write(0x1C, 0))) return false;  // +-2 g
  uint8_t dlpf, accel;
  return mpu_config_ok() && mpu_read_reg(0x1A, dlpf) && (dlpf & 0x07) == 3 && mpu_read_reg(0x1C, accel) && (accel & 0x18) == 0;
}
// MPU6050 burst read: gyro rad/s and accel in g, body frame x forward, y left, z up (board flat, z up: verified
// on the Pi 2026-12-17, left turn = +z). If the board is ever mounted upside down set MOUNT_FLIP: it negates y and z
// together on both sensors (negating only z would make a left-handed frame).
static const bool MOUNT_FLIP = false;
bool imu_read(float g[3], float a[3]) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { int16_t h = Wire.read(); v[i] = (int16_t)((h << 8) | Wire.read()); }
  const float G = (3.14159265f / 180.0f) / 65.5f, A = 1.0f / 16384.0f;
  const float f = MOUNT_FLIP ? -1.0f : 1.0f;
  a[0] = v[0] * A; a[1] = f * v[1] * A; a[2] = f * v[2] * A;
  g[0] = v[4] * G; g[1] = f * v[5] * G; g[2] = f * v[6] * G;
  return true;
}

// ---------------- AS5600 lift encoder ----------------
static const uint8_t ENC_ADDR = 0x36;
int enc_raw = -1, enc_status = 0, enc_agc = 0;
uint32_t enc_errors = 0, mpu_errors = 0, enc_next_ms = 0;
bool enc_read_regs(uint8_t reg, uint8_t *b, int n) {
  Wire.beginTransmission(ENC_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)ENC_ADDR, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
void enc_read(uint32_t now) {                  // 100 Hz; a missing encoder is asked only 5x a second, so the gyro keeps its time
  if ((int32_t)(now - enc_next_ms) < 0) return;
  uint8_t b[3], g;
  bool ok = enc_read_regs(0x0B, b, 3) && enc_read_regs(0x1A, &g, 1);   // status, raw angle high / low; gain
  if (ok) { enc_status = b[0] & 0x38; enc_raw = ((b[1] & 0x0F) << 8) | b[2]; enc_agc = g; }
  else { enc_raw = -1; enc_status = enc_agc = 0; enc_errors++; }
  enc_next_ms = now + (ok ? 10 : 200);
}

// Madgwick 6-axis filter (Madgwick 2010, IMU update; rad/s, accel any unit). beta 0.033 = the paper's 6-axis value,
// low for a vibrating rover. 6-axis: the accelerometer corrects roll/pitch only; yaw is tilt-compensated gyro.
static const float MADGWICK_BETA = 0.033f;
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
void madgwick(float gx, float gy, float gz_, float ax, float ay, float az, float dt) {
  float qd0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz_);
  float qd1 = 0.5f * (q0 * gx + q2 * gz_ - q3 * gy);
  float qd2 = 0.5f * (q0 * gy - q1 * gz_ + q3 * gx);
  float qd3 = 0.5f * (q0 * gz_ + q1 * gy - q2 * gx);
  float an = ax * ax + ay * ay + az * az;
  if (an > 0.0f) {
    float r = 1.0f / sqrtf(an);
    ax *= r; ay *= r; az *= r;
    float _2q0 = 2 * q0, _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3, _4q0 = 4 * q0, _4q1 = 4 * q1, _4q2 = 4 * q2;
    float _8q1 = 8 * q1, _8q2 = 8 * q2, q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay;
    float sn = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (sn > 0.0f) {
      r = 1.0f / sqrtf(sn);
      qd0 -= MADGWICK_BETA * s0 * r; qd1 -= MADGWICK_BETA * s1 * r;
      qd2 -= MADGWICK_BETA * s2 * r; qd3 -= MADGWICK_BETA * s3 * r;
    }
  }
  q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
  float r = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= r; q1 *= r; q2 *= r; q3 *= r;
}
float quat_yaw() { return atan2f(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)); }
// yaw rate about the vertical (earth z) from the body rates: right on slopes, where body z is tilted
float earth_yaw_rate(float gx, float gy, float gz_) {
  return 2 * (q1 * q3 - q0 * q2) * gx + 2 * (q2 * q3 + q0 * q1) * gy + (1 - 2 * (q1 * q1 + q2 * q2)) * gz_;
}

float nose_up() { return asinf(constrain(2 * (q1 * q3 - q0 * q2), -1.0f, 1.0f)); }   // rad: earth z of the body x axis, of the body y axis
float left_up() { return asinf(constrain(2 * (q2 * q3 + q0 * q1), -1.0f, 1.0f)); }

float bias[3] = {0, 0, 0};
// 3 s still at power-up (the ESC arms at neutral meanwhile): gyro bias on all axes, filter started level from the
// accelerometer. Retried if the rover moved (gyro spread > 0.5 deg/s or |a| not ~1 g).
void calibrate_gyro() {
  for (int attempt = 0; attempt < 5 && !calibrated; attempt++) {
    double sg[3] = {0, 0, 0}, sa[3] = {0, 0, 0}, s2 = 0; int n = 0;
    for (int i = 0; i < 700; i++) {
      float g[3], a[3];
      IWatchdog.reload();
      if (imu_read(g, a) && i >= 100) {
        for (int k = 0; k < 3; k++) { sg[k] += g[k]; sa[k] += a[k]; }
        s2 += g[2] * g[2]; n++;
      }
      delay(5);
    }
    if (n < 400) { i2c_recover(); mpu_init(); continue; }
    double mz = sg[2] / n, sd = sqrt(fmax(0.0, s2 / n - mz * mz));
    double ax = sa[0] / n, ay = sa[1] / n, az = sa[2] / n, an = sqrt(ax * ax + ay * ay + az * az);
    if (sd < 0.5 * 3.14159265 / 180.0 && an > 0.9 && an < 1.1) {
      for (int k = 0; k < 3; k++) bias[k] = (float)(sg[k] / n);
      float roll = atan2f(ay, az), pitch = atan2f(-ax, sqrtf(ay * ay + az * az));   // start level from gravity
      float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
      q0 = cr * cp; q1 = sr * cp; q2 = cr * sp; q3 = -sr * sp;
      calibrated = true;
    }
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
    case 'T': {
      long id, eff, a;
      if (!next_long(p, id) || !next_long(p, eff) || !next_long(p, a) || *p || eff < 0 || eff > ESC_MAX_OFFSET
          || a == 0 || a > 6284 || a < -6284) { ack(seq, "BAD"); return; }
      if (mode != M_AUTO) { ack(seq, "NOTAUTO"); return; }
      if (pi_failsafe) { ack(seq, "FAILSAFE"); return; }                // a stop must re-arm first
      last_pi_ms = millis();
      if (id == turn_id) {                                              // keep-alive for the same turn
        if (!turn_active && turn_last[0]) send(turn_last);            // finished: report again
        ack(seq, "OK");
        return;
      }
      if (turn_active) finish_turn("ABORT");                         // a new turn replaces the old one
      if (bucket_active) finish_bucket("ABORT");
      turn_id = id; turn_target = a / 1000.0f; turn_start_yaw = yaw; turn_start_ms = millis();
      turn_active = true; turn_settling = false; turn_last[0] = '\0';
      pi_drive = 'T'; pi_effort = (int)eff; holding = false; i_term = 0.0f;
      ack(seq, "OK");
      return;
    }
    case 'C': {
      if (*p != ',' || !strchr("SDBP", p[1]) || p[2] != ',') { ack(seq, "BAD"); return; }
      char m = p[1]; p += 2;
      long eff, a;
      if (!next_long(p, eff) || !next_long(p, a) || *p || eff < 0 || eff > ESC_MAX_OFFSET) { ack(seq, "BAD"); return; }
      if (mode != M_AUTO) { ack(seq, "NOTAUTO"); return; }
      if (pi_failsafe && m != 'S') { ack(seq, "FAILSAFE"); return; }   // re-arm only with a stop
      pi_failsafe = false;
      if (turn_active) finish_turn("ABORT");                         // any drive command cancels a turn
      if (bucket_active) finish_bucket("ABORT");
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
      if (bucket_active) { ack(seq, "BUSY"); return; }                  // the routine owns the servos
      pi_tilt = (int)t; pi_lift = (int)li;
      ack(seq, "OK");
      return;
    }
    case 'X': {
      long id;
      if (!next_long(p, id) || p[0] != ',' || (p[1] != 'E' && p[1] != 'D') || p[2]) { ack(seq, "BAD"); return; }
      if (mode != M_AUTO) { ack(seq, "NOTAUTO"); return; }
      if (pi_failsafe) { ack(seq, "FAILSAFE"); return; }                // a stop must re-arm first
      last_pi_ms = millis();
      if (id == bucket_id) {                                            // keep-alive for the same routine
        if (!bucket_active && bucket_last[0]) send(bucket_last);      // finished: report again
        ack(seq, "OK");
        return;
      }
      if (turn_active) finish_turn("ABORT");
      if (bucket_active) finish_bucket("ABORT");
      start_bucket(id, p[1]);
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

void finish_turn(const char *result) {
  snprintf(turn_last, sizeof turn_last, "D,%ld,%s,%ld", turn_id, result, lroundf((yaw - turn_start_yaw) * 1000));
  for (int i = 0; i < 3; i++) send(turn_last);
  turn_active = turn_settling = false;
  pi_drive = 'S';
}

void run_turn(uint32_t now) {
  float dir = turn_target >= 0 ? 1.0f : -1.0f;
  float remaining = fabsf(turn_target) - (yaw - turn_start_yaw) * dir;   // still to go in the asked direction
  if (turn_settling) {                         // stopped: let it coast, then report what it really turned
    write_esc(0, 0);
    if (now - turn_stop_ms >= 300) finish_turn("OK");
  } else if (remaining <= fabsf(gz) * TURN_LEAD_S) {
    write_esc(0, 0);
    turn_settling = true; turn_stop_ms = now;
  } else if (now - turn_start_ms > 1500 + (uint32_t)(fabsf(turn_target) / 0.3f * 1000)) {   // < 0.3 rad/s: stuck
    write_esc(0, 0);
    finish_turn("TIMEOUT");
  } else {
    write_esc(dir * pi_effort, -dir * pi_effort);   // + = left: right side forward, left side back
  }
}

void bseg_move(int &t, int &l, int t1, int l1) {   // both servos arrive together at the move speed (v1 _move)
  int span = max(abs(t1 - t), abs(l1 - l));
  bseg[bseg_n++] = {max((uint32_t)50, (uint32_t)(span * 1000.0f / B_MOVE_US_S)), t, l, t1, l1, 0, false};
  t = t1; l = l1;
}

void start_bucket(long id, char routine) {
  int t = out_tilt ? out_tilt : B_IDLE_T, l = out_lift ? out_lift : lift_now_us();   // shortcut: released tilt = assume idle
  bseg_n = 0;
  if (routine == 'E') {
    bseg_move(t, l, B_DIG_T, l);                                  // tilt to the dig angle first
    bseg_move(t, l, B_DIG_T, B_DIG_L);                            // then the arms down
    bseg[bseg_n++] = {B_ENTRY_MS, t, l, t, l, B_ENTRY_US, false};           // slow entry, backward
    bseg[bseg_n++] = {B_SCOOP_MS, t, l, B_DIG_END_T, l, B_SCOOP_US, true};  // scoop backward, shaking
    t = B_DIG_END_T;
    bseg_move(t, l, B_IDLE_T, B_IDLE_L);                          // home: both together; idle is less curled than the
                                                                  // scoop end now, so tilt first would tip the load out
  } else {
    bseg_move(t, l, B_IDLE_T, B_IDLE_L);
    bseg_move(t, l, t, B_DUMP_L);                                 // arms to the dump height, then tip
    bseg_move(t, l, B_DUMP_T, l);
    bseg[bseg_n++] = {B_DUMP_HOLD_MS, t, l, t, l, 0, false};
    bseg[bseg_n++] = {B_DUMP_MS, t, l, t, l, B_DUMP_US, false};   // drive forward, still tipped
    bseg_move(t, l, B_IDLE_T, B_IDLE_L);
  }
  bucket_id = id; bucket_active = true; bucket_last[0] = '\0';
  bseg_i = 0; bseg_start = millis();
  pi_drive = 'X'; holding = false; i_term = 0.0f;
}

void finish_bucket(const char *result) {
  snprintf(bucket_last, sizeof bucket_last, "X,%ld,%s,%d,%d", bucket_id, result, pi_tilt, pi_lift);
  for (int i = 0; i < 3; i++) send(bucket_last);
  bucket_active = false;
  if (pi_drive == 'X') pi_drive = 'S';         // a $C / $T that cancelled it keeps its own drive
}

void run_bucket(float dt, uint32_t now) {
  uint32_t el = now - bseg_start;
  while (bseg_i < bseg_n && el >= bseg[bseg_i].ms) { el -= bseg[bseg_i].ms; bseg_start += bseg[bseg_i].ms; bseg_i++; }
  if (bseg_i >= bseg_n) {
    write_esc(0, 0); holding = false; i_term = 0.0f;
    pi_tilt = bseg[bseg_n - 1].t1; pi_lift = bseg[bseg_n - 1].l1;
    finish_bucket("OK");
    return;
  }
  const BSeg &s = bseg[bseg_i];
  float f = (float)el / s.ms;
  float t = s.t0 + (s.t1 - s.t0) * f, l = s.l0 + (s.l1 - s.l0) * f;
  if (s.shake) t += B_SHAKE_US * sinf(6.2831853f * B_SHAKE_HZ * el * 0.001f);
  pi_tilt = constrain((int)lroundf(t), B_TILT_MIN, SERVO_MAX);
  pi_lift = constrain((int)lroundf(l), SERVO_MIN, SERVO_MAX);
  if (s.drive) {                               // straight, holding the heading like D / B
    float steer = steer_pid(0.0f, true, (float)abs(s.drive), dt);
    write_esc(s.drive + steer, s.drive - steer);
  } else {
    holding = false; i_term = 0.0f;
    write_esc(0, 0);
  }
}

void run_auto(float dt, uint32_t now) {
  if (turn_active && (pi_failsafe || pi_drive != 'T')) finish_turn("ABORT");
  if (bucket_active && (pi_failsafe || pi_drive != 'X')) finish_bucket("ABORT");
  if (pi_failsafe || pi_drive == 'S') {
    holding = false; i_term = 0.0f;
    write_esc(0, 0);
  } else if (pi_drive == 'T') {
    holding = false; i_term = 0.0f;
    run_turn(now);
  } else if (pi_drive == 'X') {
    run_bucket(dt, now);
  } else if (pi_drive == 'P') {                // turn on the spot, open loop at the Pi's effort
    holding = false; i_term = 0.0f;
    float d = pi_arg >= 0 ? 1.0f : -1.0f;      // + = left: right side forward, left side back
    write_esc(d * pi_effort, -d * pi_effort);
  } else {                                     // 'D' forward / 'B' backward: no wheel ever turns the other way
    float dir = pi_drive == 'B' ? -1.0f : 1.0f;
    float steer = steer_pid(pi_arg, pi_arg == 0.0f, (float)pi_effort, dt);   // + steer = turn left either way
    write_esc(dir * pi_effort + steer, dir * pi_effort - steer);
  }
  write_servos(pi_tilt, pi_lift);              // held through a Pi failsafe: a lifted load must not drop; OFF releases
}

void update_mode(uint32_t now) {
  rx_ok = now - last_rx_ms < RX_TIMEOUT_MS;
  char want;
  uint16_t v = ch[CH_MODE];
  if (!rx_ok || v < 1250) want = M_OFF;
  else if (v > 1750) want = M_AUTO;             // operator 2026-12-17 (final): middle = MANUAL, high = AUTO
  else if (v >= 1300 && v <= 1700) want = M_MANUAL;
  else want = (mode == M_OFF) ? M_OFF : mode;      // between bands: keep the current mode (hysteresis)
  if (want != mode_candidate) { mode_candidate = want; candidate_since = now; }
  uint32_t need = want == M_OFF ? 0 : (want == M_AUTO ? AUTO_ENTER_MS : MANUAL_ENTER_MS);   // OFF at once
  if (want != mode && now - candidate_since >= need) {
    char prev = mode;
    mode = want;
    i_term = 0.0f; holding = false;
    if (turn_active) finish_turn("ABORT");
    if (bucket_active) finish_bucket("ABORT");
    pi_failsafe = true; pi_drive = 'S';         // entering/leaving AUTO: wait for a fresh stop from the Pi
    if (mode == M_AUTO && prev == M_MANUAL) { pi_tilt = out_tilt; pi_lift = out_lift; }   // hold the servos
    else { pi_tilt = pi_lift = 0; }
    char e[24];
    snprintf(e, sizeof e, "E,%lu,%c", (unsigned long)now, mode);
    for (int i = 0; i < 3; i++) send(e);        // tell the Pi at once (A = autonomy starts)
    last_status_now(now);
  }
}

// ---------------- status ----------------
uint32_t last_status = 0;
void last_status_now(uint32_t now) {
  last_status = now;
  int flags = (calibrated ? 1 : 0) | (i2c_error ? 2 : 0) | (saturated ? 4 : 0) | (watchdog_reset ? 8 : 0)
            | (mpu_fixed ? 16 : 0) | (rebias ? 32 : 0);
  mpu_fixed = false;                             // reported once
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
  pwm_right.setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB9);
  pwm.setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB1);
  pwm.setOverflow(20000, MICROSEC_FORMAT);     // 50 Hz
  pwm_right.setOverflow(20000, MICROSEC_FORMAT);
  all_safe();                                  // neutral / released before anything else
  pwm.resume();
  pwm_right.resume();
  pinMode(PC13, OUTPUT);
  pi.begin(115200);
  rx.begin(115200);
  watchdog_reset = IWatchdog.isReset(true);
  IWatchdog.begin(500000);
  i2c_recover();
  i2c_error = !mpu_init();
  calibrate_gyro();
  if (!calibrated) { rebias = true; rebias_n = 0; }   // 2026-12-22: boot calibration failed (rover moved): retry on the
                                                      // first 1 s standing still instead of running uncalibrated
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

  float g[3], a[3];
  if (now - last_mpu_check >= 1000) {            // configuration still right? (a reset MPU reads 2x on the gyro)
    last_mpu_check = now;
    if (!mpu_config_ok()) {
      mpu_init();
      mpu_fixed = true;
      rebias = true;                             // the old bias was measured at the wrong scale
      rebias_n = 0;
    }
  }
  if (imu_read(g, a)) {
    i2c_error = false;
    float imu_dt = last_imu_us ? constrain((now_us - last_imu_us) * 1e-6f, 0.001f, 0.02f) : dt;   // real interval
    last_imu_us = now_us;
    bool moving = out_right != NEUTRAL || out_left != NEUTRAL;
    if (moving) moving_ms = now;
    if (rebias) {                                // re-measure the bias: 1 s standing still (outputs neutral)
      float an0 = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      if (!moving && now - moving_ms > 500 && fabsf(an0 - 1.0f) < 0.1f) {
        for (int k = 0; k < 3; k++) rebias_sum[k] = (rebias_n ? rebias_sum[k] : 0.0f) + g[k];
        if (++rebias_n >= 200) {
          for (int k = 0; k < 3; k++) bias[k] = rebias_sum[k] / rebias_n;
          rebias = false;
          calibrated = true;
        }
      } else {
        rebias_n = 0;
      }
    }
    for (int k = 0; k < 3; k++) g[k] -= bias[k];
    if (rebias && !moving) g[0] = g[1] = g[2] = 0.0f;   // old bias is wrong: hold the heading until re-measured
    float gmax = fmaxf(fabsf(g[0]), fmaxf(fabsf(g[1]), fabsf(g[2])));
    float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    bool parked = !moving && now - moving_ms > 500 && gmax < 1.5f * 3.14159265f / 180.0f && fabsf(an - 1.0f) < 0.1f;
    if (parked) {                              // track slow bias drift; filter sees no rotation, so the heading holds
      for (int k = 0; k < 3; k++) bias[k] += 0.005f * g[k];
      g[0] = g[1] = g[2] = 0.0f;
    }
    madgwick(g[0], g[1], g[2], a[0], a[1], a[2], imu_dt);
    gz = earth_yaw_rate(g[0], g[1], g[2]);
    float w = quat_yaw();
    yaw += wrap_pi(w - yaw_prev_wrapped);      // unwrap: multi-turn heading for the hold loop
    yaw_prev_wrapped = w;
  } else {
    i2c_error = true;
    mpu_errors++;
    gz = 0.0f;                                 // no gyro this tick: feed-forward only
    i2c_recover(); mpu_init();
  }

  enc_read(now);                               // after the gyro: that one always goes first

  update_mode(now);
  if (mode == M_AUTO && !pi_failsafe && now - last_pi_ms > PI_TIMEOUT_MS) { pi_failsafe = true; pi_drive = 'S'; }

  if (mode == M_MANUAL) run_manual(dt);
  else if (mode == M_AUTO) run_auto(dt, now);
  else { holding = false; i_term = 0.0f; all_safe(); }

  static uint32_t last_tilt = 0;
  if (now - last_tilt >= 50) {
    last_tilt = now;
    char b[48];
    snprintf(b, sizeof b, "G,%lu,%ld,%ld", (unsigned long)now, lroundf(nose_up() * 1000), lroundf(left_up() * 1000));
    send(b);
  }
  if (now - last_status >= 100) {
    last_status_now(now);
    char b[80];
    if (rx_ok) snprintf(b, sizeof b, "R,%lu,%u,%u,%u,%u,%u,%u", (unsigned long)now, ch[0], ch[1], ch[2], ch[3], ch[4], ch[5]);
    else snprintf(b, sizeof b, "R,%lu,0,0,0,0,0,0", (unsigned long)now);
    send(b);
    snprintf(b, sizeof b, "L,%lu,%d,%d,%d,%lu,%lu,%d,%d,%d", (unsigned long)now, enc_raw, enc_status, enc_agc,
             (unsigned long)enc_errors, (unsigned long)mpu_errors, lift_sig, lift_ctl.fault ? 1 : 0, (int)lroundf(lift_ctl.pos));
    send(b);
  }
  // LED: off = OFF, slow blink = MANUAL, fast blink = AUTO (active low)
  digitalWrite(PC13, mode == M_OFF ? HIGH : ((now / (mode == M_MANUAL ? 500 : 100)) % 2));
  IWatchdog.reload();
}
