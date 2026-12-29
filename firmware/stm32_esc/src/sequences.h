// Made by bench/dashboard.py out of bench/dashboard.json: change it in the dashboard, not here.
#pragma once
#define LIFT_TOP 335          // deg from the dig start up to the highest place it goes to, never driven further
#define LIFT_ZERO_RAW 3412    // what the encoder reads at lift 0 = dig start
static const int IDLE_TILT = 1930, IDLE_LIFT = 314;   // us, deg
static const float MOVE_DEG_S = 60.0f;             // steps without a time: degrees of the tilt servo per second
static const float TURN_LEAD_S = 0.06f, MANUAL_SCALE = 0.6f, MANUAL_W_MAX = 2.0f;
struct Step { int tilt, lift, drive, ms; float shake_deg, shake_hz; };   // us, deg, us (+ forward), ms (0 = as long as the move needs)
static const int STAY = -1, MAX_STEPS = 24;
static const Step DIG[] = {
  {1973, STAY, 0, 100, 0.0f, 0.0f},         // Tilt to the dig angle
  {1973, 0, 0, 1400, 0.0f, 0.0f},           // Arms down
  {STAY, STAY, -110, 4000, 2.0f, 4.0f},     // Slow entry, backward
  {STAY, STAY, -140, 8000, 20.0f, 3.0f},    // Scoop backward, shaking
  {1930, 314, 0, 3000, 0.0f, 0.0f},         // Back to idle
};
static const Step DUMP[] = {
  {1930, 314, 0, 100, 0.0f, 0.0f},          // Start from idle
  {1047, 335, 0, 2000, 0.0f, 0.0f},         // Dump start
  {1046, 251, 0, 3000, 5.0f, 3.0f},         // Dump end
  {1046, 251, 95, 2000, 5.0f, 3.0f},        // Forward, still tipped
  {1930, 314, 0, 2000, 0.0f, 0.0f},         // Back to idle
};
