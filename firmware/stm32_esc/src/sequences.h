// Made by bench/dashboard.py out of bench/dashboard.json: change it in the dashboard, not here.
#pragma once
#define LIFT_TOP 0          // deg from the dig start: the highest and the lowest place it goes to, never driven further
#define LIFT_LOW (-273)
#define LIFT_ZERO_RAW 1001    // what the encoder reads at lift 0 = dig start
#define ESC_MAX 300           // us: never more drive power
static const float LIFT_JUMP = 20.0f;               // deg between two readings of the lift's encoder: more is a jump, no signal to the motor
// transmitter: which channel does what, 0 = CH1, -1 = none; a sign of -1 turns it round; the tilt servo's pulse at the ends of its stick
static const int CH_STEER = 0, CH_THROTTLE = 1, CH_LIFT = 2, CH_TILT = 4, CH_MODE = 5, CH_DIG = -1, CH_DUMP = -1, CH_GYRO = -1;
static const int STEER_SIGN = 1, THROTTLE_SIGN = 1, LIFT_SIGN = 1, TILT_FROM = 1000, TILT_TO = 2000;
static const int STICK_DEADZONE = 5, LIFT_DEADZONE = 100;                // us round the middle
static const char MODE_LOW = 'O', MODE_MID = 'M', MODE_HIGH = 'A';     // O off, M by hand, A autonomy
static const int IDLE_TILT = 2100, IDLE_LIFT = -268;   // us, deg
static const float MOVE_DEG_S = 60.0f;             // steps without a time: degrees of the tilt servo per second
static const float TURN_LEAD_S = 0.06f, MANUAL_SCALE = 0.6f, MANUAL_W_MAX = 2.0f, LIFT_SHARE = 0.5f;
struct Step { int tilt, lift, drive, ms; float shake_deg, shake_hz; };   // us, deg, us (+ forward), ms (0 = as long as the move needs)
static const int STAY = -9999, MAX_STEPS = 24;
static const Step DIG[] = {
  {1560, STAY, 0, 100, 0.0f, 0.0f},         // Tilt to the dig angle
  {1560, 0, 0, 1400, 0.0f, 0.0f},           // Arms down
  {STAY, STAY, -110, 4000, 0.0f, 0.0f},     // Slow entry, backward
  {STAY, STAY, -140, 8000, 0.0f, 0.0f},     // Scoop backward, shaking
  {STAY, -268, 0, 3000, 0.0f, 0.0f},        // Back to idle
  {2100, STAY, 0, 3000, 0.0f, 0.0f},        // back to idle
};
static const Step DUMP[] = {
  {2100, -268, 0, 100, 0.0f, 0.0f},         // Start from idle
  {1090, -202, 0, 2000, 0.0f, 0.0f},        // Dump start
  {965, -273, 0, 3000, 5.0f, 3.0f},         // Dump end
  {965, -273, 95, 2000, 5.0f, 3.0f},        // Forward, still tipped
  {2100, -268, 0, 2000, 0.0f, 0.0f},        // Back to idle
};
