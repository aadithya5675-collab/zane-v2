// Lift motor on one servo-type signal (1500 us = stop, above = angle up, recorded 2026-12-25), driven until the AS5600
// shows the wanted value (operator 2026-12-25). Everything here is the encoder's own number (operator 2026-12-30, no degrees): 0..4095 in one turn, counted
// on past the ends: -1 is one before 0, 4096 one after 4095. So it is always known which way round a pose is.
// When the encoder's reading jumps (operator 2026-12-29) the motor gets no goal (main.cpp sends the stop signal): at once, and until the reading has jumped back.
// The travel fits into one turn (operator 2026-12-28), so a start needs no memory: the reading is taken as the one within half a turn (2048) of
// the middle of the travel. Outside that at power-on it is a turn off; while powered it counts on past the ends.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#ifndef LIFT_TOP
#include "sequences.h"   // LIFT_TOP, LIFT_LOW: the highest and the lowest value of the steps
#endif
#ifndef LIFT_LOW
#define LIFT_LOW 0
#endif

// MANUAL (operator 2026-12-28): the lift motor's pulse from the stick (us from its middle, up +), + = arms up. Nothing within `dead` us of the middle (the stick does not
// spring back) and nothing before it has been there once (free): the transmitter is switched on with it down.
inline int lift_by_stick(int v, bool &free, int dead = 100, float share = 0.5f) {
  if (abs(v) < dead || !v) free = true;
  return free && abs(v) >= dead ? (int)(v * share) : 0;
}

struct Lift {
  static const int STOP = 1500, MAX_OFF = 500;   // us, full speed (operator 2026-12-25)
  static constexpr float TURN = 4096;
  static constexpr float KP = 0.44f, KD = 0.053f, KF = 0.035f, START = 50;   // us per count, us per count/s of the lift, of the
                                               // command, us to get it moving (fitted to three recordings: 30 ms dead time, no motion below ~45 us)
  float top = LIFT_TOP, low = LIFT_LOW;               // never driven outside
  float dead = 20;                             // counts: this near to where it must be, the motor stands (operator 2026-12-30)
  float mid = (LIFT_TOP + LIFT_LOW) / 2.0f;                             // a start takes the turn nearest to this, the middle of the travel
  bool seen = false, following = false;        // pos and prev are real; want is real
  bool driving = false, fault = false;         // fault: 0.5 s of signal without movement, or 680 counts the wrong way
  int dir = 0, fault_cmd = 0;                  // (motor wires swapped); cleared by moving the command, or tried again, harder, when the weight has pulled
  float fault_err = 0;                         // the lift another dead band away (not beyond 680: that is no weight)
  float want = 0, want_vel = 0;                // the command and its speed, smoothed over ~50 ms
  float prev = 0, pos = 0, moved = 0, best = 0, vel = 0;   // vel counts/s, smoothed over ~25 ms
  uint32_t t0 = 0, last = 0;
  float jump = 228;                            // counts between two readings (10 ms): more is the encoder, not the lift (it does 70); 0.4 of it while it stands, up to 5 times it after a gap
  static constexpr float NEAR = 57;            // counts: a reading this near to where the lift must be is right again
  float off = 0, stride = 0;                   // sum of the jumps; pos + off is always what the encoder says; stride: its last step without a jump
  bool jumped = false, lost = false;           // lost: still wrong after 1 s
  int jumps = 0;                               // since power-on
  uint32_t ok_ms = 0, ran = 0, jump_ms = 0, back_ms = 0;      // the last reading, the last signal to the motor, the first jump, the newest one

  void trust() {                               // OFF and MANUAL: what the encoder says now is where the lift is
    if (jumped) pos += remainderf(off, TURN);
    off = 0; jumped = lost = false;
  }

  int step(int cmd, float raw, bool enc_ok, uint32_t now) {   // cmd: the value to go to, 0 = none; returns the pulse, 0 = no signal
    if (enc_ok) {
      if (!seen) { seen = true; prev = raw; ok_ms = now; pos = raw + TURN * roundf((mid - raw) / TURN); }
      uint32_t gap = now - ok_ms;
      bool stood = (int32_t)(ok_ms - ran) > 300;                       // at the last reading
      float step_raw = remainderf(raw - prev, TURN), went = stood ? 0 : stride;      // went: about what the lift itself did meanwhile
      float lim = jump * (stood ? 0.4f : fminf(fmaxf(gap / 10.0f, 1), 5));
      prev = raw; ok_ms = now;
      if (fabsf(step_raw) > lim || (jumped && (step_raw < fminf(went, 0) - NEAR || step_raw > fmaxf(went, 0) + NEAR))) {      // jumped: a step back is one too, slowing down is not
        if (!jumped) { jumped = true; jumps++; jump_ms = now; }
        off += step_raw - went; pos += went; back_ms = now;
      } else {
        if (gap) vel += 0.2f * (step_raw * 1000.0f / gap - vel);
        pos += step_raw;
        if (step_raw != 0) stride = step_raw;
        if (driving) moved += dir * step_raw;
      }
      if (jumped && fabsf(remainderf(off, TURN)) <= NEAR && now - back_ms >= 50) trust();     // it jumped back: go on
    }
    if (jumped && now - jump_ms > 1000) lost = true;
    uint32_t dt = now - last;
    last = now;
    if (!cmd) { driving = fault = following = false; return 0; }
    if (jumped) { driving = following = false; return 0; }
    if (!enc_ok) { driving = false; return STOP; }
    float target = fmaxf(fminf(cmd, top), low);
    if (!following) { following = true; want = target; want_vel = 0; }
    if (dt) want_vel += 0.1f * ((target - want) * 1000.0f / dt - want_vel);
    want = target;
    float err = target - pos, a = fabsf(err);
    if (fault && abs(cmd - fault_cmd) <= 170 && (a < fault_err + dead || a > 680)) return STOP;
    fault = false;
    if (a <= dead && (!driving || fabsf(vel) < 228)) { driving = false; return STOP; }
    int d = err > 0 ? 1 : -1;
    if (!driving || d != dir) { driving = true; dir = d; moved = best = 0; t0 = now; }
    if (moved > best + 23) { best = moved; t0 = now; }
    if (now - t0 > 500 || moved < -680) { fault = a > dead; fault_cmd = cmd; fault_err = a; driving = false; return STOP; }
    float u = KP * err + KF * want_vel - KD * vel + START * d * (a < dead ? a / dead : 1);   // follows the command, brakes with the speed
    if ((pos >= top && u > 0) || (pos <= low && u < 0)) return STOP;
    ran = now;
    return STOP + (int)(u > MAX_OFF ? MAX_OFF : u < -MAX_OFF ? -MAX_OFF : u);
  }
};
