// Made by bench/dashboard.py out of bench/dashboard.json: change it in the dashboard, not here.
#pragma once
#define LIFT_TOP (3200)        // the lift's encoder value, counted on past 0 and 4095: its fixed ends, by hand and in AUTO
#define LIFT_LOW (0)
#define LIFT_ZERO 1160        // what the encoder itself says where the lift is 0
#define LIFT_DIR (-1)         // -1: counts the other way round than the encoder, so that arm up = more
#define ESC_MAX 300           // us: never more drive power
static const float LIFT_JUMP = 228.0f, LIFT_DEADBAND = 20.0f;      // counts: more between two readings is a jump, only the stop signal to the motor; this near to its goal it stands
// transmitter: which channel does what, 0 = CH1, -1 = none; a sign of -1 turns it round; the tilt servo's pulse at the ends of its stick
static const int CH_STEER = 0, CH_THROTTLE = 1, CH_LIFT = 2, CH_TILT = 4, CH_MODE = 5, CH_DIG = -1, CH_DUMP = -1, CH_GYRO = -1;
static const int STEER_SIGN = 1, THROTTLE_SIGN = 1, LIFT_SIGN = -1, TILT_FROM = 1000, TILT_TO = 2000;
static const int STICK_DEADZONE = 5, LIFT_DEADZONE = 100;                // us round the middle
static const bool LIFT_FREE = false;           // by hand without ends, to set the mechanism again; AUTO keeps them
static const char MODE_LOW = 'O', MODE_MID = 'M', MODE_HIGH = 'A';     // O off, M by hand, A autonomy
static const int IDLE_TILT = 2100, IDLE_LIFT = 2847;   // us, encoder value
static const float MOVE_DEG_S = 60.0f;             // steps without a time: degrees of the tilt servo per second
static const float TURN_LEAD_S = 0.06f, MANUAL_SCALE = 0.6f, MANUAL_W_MAX = 2.0f, LIFT_SHARE = 0.5f;
struct Step { int tilt, lift, drive, ms; float shake_deg, shake_hz; };   // us, encoder value, us (+ forward), ms (0 = as long as the move needs)
static const int DUMP_RISE = 50;             // counts: every dump of an AUTO run this much higher than the one before, up to LIFT_TOP
static const int STAY = -999999, MAX_STEPS = 24;
static const Step DIG[] = {
  {1847, STAY, 0, 100, 0.0f, 0.0f},         // Tilt to the dig angle
  {1847, 100, 0, 1400, 0.0f, 0.0f},         // Arms down
  {1800, STAY, -120, 2000, 5.0f, 3.0f},     // Slow entry, backward
  {STAY, STAY, -180, 8000, 50.0f, 2.0f},    // Scoop backward, shaking
  {2100, STAY, 0, 4000, 0.0f, 0.0f},        // Back to idle
  {2100, 2847, 0, 3000, 0.0f, 0.0f},        // back to idle
};
static const Step DUMP[] = {
  {2100, 2847, 0, 100, 0.0f, 0.0f},         // Start from idle
  {1090, 2847, 0, 2000, 0.0f, 0.0f},        // Dump start
  {901, 2847, 0, 3000, 5.0f, 3.0f},         // Dump end
  {901, 2847, 180, 1500, 5.0f, 3.0f},       // Drive away, still tipped
  {2100, 2847, 0, 2000, 0.0f, 0.0f},        // Back to idle
};
