// Lift motor on one servo-type signal (1500 us = stop, above = angle up, recorded 2026-12-25), driven until the AS5600
// shows the wanted angle (operator 2026-12-25). Command 900 us (CH5) = 0 deg = LIFT_ZERO, 2 us per deg up to LIFT_TOP; more stays there.
// The travel fits into one turn (operator 2026-12-28), so a start needs no memory: the encoder angle is taken as the one within half a turn of
// the middle of the travel (-21..339 deg). Outside that at power-on it is a turn off; while powered it counts on past the ends.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#ifndef LIFT_TOP
#include "sequences.h"   // LIFT_TOP: deg from excavate up to the highest pose (20 mm pulley)
#endif

// MANUAL (operator 2026-12-28): the lift motor's pulse from the stick (us from its middle, up +), + = arms up. Nothing within 100 us of the middle (the stick does not
// spring back) and nothing before it has been there once (free): the transmitter is switched on with it down.
inline int lift_by_stick(int v, bool &free) {
  if (abs(v) < 100) free = true;
  return free && abs(v) >= 100 ? v / 2 : 0;
}

struct Lift {
  static const int STOP = 1500, MAX_OFF = 500;   // us, full speed (operator 2026-12-25)
  static constexpr float KP = 5, KD = 0.6f, KF = 0.4f, START = 50;   // us per deg, us per deg/s of the lift, of the
                                               // stick, us to get it moving (fitted to three recordings: 30 ms dead time, no motion below ~45 us)
  float top = LIFT_TOP, low = 0;               // deg, never driven outside: idle and excavate
  float mid = LIFT_TOP / 2.0f;                             // a start takes the turn nearest to this, the middle of the travel
  bool seen = false, following = false;        // pos and prev are real; want is real
  bool driving = false, fault = false;         // fault: 0.5 s of signal without movement, or 60 deg the wrong way
  int dir = 0, fault_cmd = 0;                  // (motor wires swapped); cleared by moving the command
  float want = 0, want_vel = 0;                // stick angle and its speed, smoothed over ~50 ms
  float prev = 0, pos = 0, moved = 0, best = 0, vel = 0;   // vel deg/s, smoothed over ~25 ms
  uint32_t t0 = 0, last = 0;

  int step(int cmd, float deg, bool enc_ok, uint32_t now) {   // returns the pulse, 0 = no signal
    if (enc_ok) {
      if (!seen) { seen = true; prev = deg; pos = deg + 360 * roundf((mid - deg) / 360); }
      float step_deg = remainderf(deg - prev, 360.0f);
      if (now != last) vel += 0.2f * (step_deg * 1000.0f / (now - last) - vel);
      pos += step_deg; prev = deg;
      if (driving) moved += dir * step_deg;
    }
    uint32_t dt = now - last;
    last = now;
    if (!cmd) { driving = fault = following = false; return 0; }
    if (!enc_ok) { driving = false; return STOP; }
    cmd = cmd < 900 ? 900 : cmd > 1800 ? 1800 : cmd;
    float target = fminf(low + (cmd - 900) * 0.5f, top);
    if (!following) { following = true; want = target; want_vel = 0; }
    if (dt) want_vel += 0.1f * ((target - want) * 1000.0f / dt - want_vel);
    want = target;
    if (fault && abs(cmd - fault_cmd) <= 30) return STOP;
    fault = false;
    float err = target - pos, a = fabsf(err);
    if (driving ? a < 2 && fabsf(vel) < 20 : a < 4) { driving = false; return STOP; }
    int d = err > 0 ? 1 : -1;
    if (!driving || d != dir) { driving = true; dir = d; moved = best = 0; t0 = now; }
    if (moved > best + 2) { best = moved; t0 = now; }
    if (now - t0 > 500 || moved < -60) { fault = a >= 4; fault_cmd = cmd; driving = false; return STOP; }   // < 4 deg: near enough
    float u = KP * err + KF * want_vel - KD * vel + START * d * (a < 3 ? a / 3 : 1);   // follows the stick, brakes with the speed
    if ((pos >= top && u > 0) || (pos <= low && u < 0)) return STOP;
    return STOP + (int)(u > MAX_OFF ? MAX_OFF : u < -MAX_OFF ? -MAX_OFF : u);
  }
};
