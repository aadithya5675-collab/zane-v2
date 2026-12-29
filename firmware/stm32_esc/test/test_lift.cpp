// g++ -o /tmp/tl firmware/stm32_esc/test/test_lift.cpp && /tmp/tl      and again with -DLIFT_TOP=344 (the pulley before 2026-12-28)
#undef NDEBUG
#include <utility>
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include "../src/lift.h"
struct Sim {   // motor with 0.1 s lag, encoder at 100 Hz, control at 200 Hz
  Lift l; double deg, v = 0; int wire; double full, lo = -1e9, hi = 1e9; uint32_t t = 0; double enc; int us = 0, every = 10; bool ok = true; double lag = 100; int dead = 0, zone = 0;   // ms, us
  double off = 0;                                                                                // the encoder says this much too much
  int q[16] = {};
  Sim(double d, int w, double f) : deg(d), wire(w), full(f), enc(d) { l.top = 450; l.low = 0; l.mid = (float)d; }
  void run(int cmd, double s) {
    for (int i = 0; i < s * 200; i++, t += 5) {
      if (t % every == 0) enc = fmod(fmod(deg + off, 360) + 360, 360);
      us = l.step(cmd, (float)enc, ok, t);
      q[t / 5 % 16] = us; int us_d = q[(t / 5 + 16 - dead / 5) % 16];
      double u = us_d ? us_d - 1500 : 0;
      u = fabs(u) <= zone ? 0 : (u > 0 ? u - zone : u + zone) / 500;
      v += (wire * u * full - v) * 5 / lag; deg += v * 0.005;
      if (deg < lo) { deg = lo; v = 0; } if (deg > hi) { deg = hi; v = 0; }
    }
  }
  double err(int cmd) { return fabs(remainder((fmin(cmd, 1800) - 900) * 0.5 - deg, 360)); }
};
int main() {
  for (int wire : {1}) for (double full : {60., 200., 600., 750., 900.}) for (double lag : {50., 100., 150.}) for (int cmd : {1000, 1250, 1794, 1950, 2000}) {
    Sim s(286, wire, full); s.lag = lag; s.every = 20; s.run(cmd, 25);
    assert(s.l.jumps == 0);                                                                         // fast is not a jump
    if (s.err(cmd) > 5 || s.us != 1500) { printf("wire %d full %.0f lag %.0f cmd %d err %.1f us %d\n", wire, full, lag, cmd, s.err(cmd), s.us); return 1; }
  }
  { Sim s(350, 1, 200); s.l.mid = -10; s.run(1050, 5); assert(fabs(s.deg - 435) < 5); }                 // through zero, short way
  { Sim s(286, 1, 200); s.hi = 300; s.run(1800, 5); assert(s.l.fault && s.us == 1500);           // end stop: gives up
    s.run(1450, 5); assert(!s.l.fault && s.err(1450) < 5); }                                    // a new command works again
  { Sim s(286, 1, 200); s.run(1800, 0.3); s.ok = false; s.run(1800, 0.1); assert(s.us == 1500); } // encoder lost: stop
  { Sim s(286, 1, 200); s.ok = false; s.run(1800, 0.1); s.deg = 200; s.ok = true; s.run(1400, 4); assert(s.err(1400) < 5); }  // back after a loss
  { Sim s(286, 1, 200); s.run(0, 1); assert(s.us == 0 && s.deg == 286); }                         // OFF: no signal
  { Sim s(0, 1, 750); s.lag = 70; s.run(900, 1); s.run(1800, 2); assert(fabs(s.deg - 450) < 5);     // stick flicked end to end:
    s.run(0, 1); s.run(1800, 1); assert(fabs(s.deg - 450) < 5);                                   // OFF keeps the turn
    s.run(900, 2); assert(fabs(s.deg) < 5); }                                                    // full turn, and back
  for (int cmd : {1050, 1250, 1500, 1800}) {                                                       // motor wires swapped: stops
    Sim s(200, -1, 750); s.lag = 70; s.run(cmd, 5); assert(s.l.fault && s.us == 1500 && s.v < 1 && fabs(s.deg - 200) < 200); }
  for (int dead : {0, 15, 30, 45}) for (int zone : {0, 35, 48}) for (double full : {600., 750., 900.}) {                         // real motor (recorded
    Sim s(359, 1, full); s.lag = 40; s.dead = dead; s.zone = zone; s.run(1800, 0.5); s.run(1000, 3); double lo = 1e9, hi = -1e9;   // 2026-12-25): must stand still
    for (int i = 0; i < 400; i++) { s.run(1000, 0.005); lo = fmin(lo, s.deg); hi = fmax(hi, s.deg); }
    if (hi - lo > 0.5 || s.err(1000) > 5 || s.l.fault) { printf("shakes: dead %d full %.0f swing %.1f err %.1f\n", dead, full, hi - lo, s.err(1000)); return 1; } }
  for (double at : {-2., 2., 275., 434.}) {                                                        // switched on in a pose: right turn, no move
    Sim s(at, 1, 750); s.lag = 70; s.run(0, 0.5); s.run(900 + (int)(fmax(at, 0) * 2), 2); assert(fabs(s.deg - at) < 5); }
  for (double at = (LIFT_TOP + LIFT_LOW) / 2 - 179; at <= (LIFT_TOP + LIFT_LOW) / 2 + 179; at += 1) {                                                       // started anywhere in the travel: the right turn
    Sim s(at, 1, 750); s.l = Lift(); s.run(0, 0.1); assert(fabs(s.l.pos - at) < 0.6); }
  for (double j : {30., -45., 100., 179.}) for (double go : {0., 0.25}) {                          // the encoder jumps while the lift stands, or on its way up,
    Sim s(286, 1, 750); s.lag = 70; s.run(1472, 2); assert(s.us == 1500);                          // and stays wrong: no signal at once and for good
    if (go) { s.run(1800, go); assert(s.us > 1500); }
    s.off = j; s.run(1800, 0.02); assert(s.us == 0 && s.l.jumped && !s.l.lost);
    double at = s.deg; for (int i = 0; i < 600; i++) { s.run(i / 100 % 2 ? 900 : 1800, 0.005); assert(s.us == 0); }
    assert(s.l.lost && s.l.jumps == 1 && fabs(s.deg - at) < (go ? 60 : 1));
    s.l.trust(); assert(!s.l.jumped && fabs(remainder(s.l.pos - s.deg - j, 360)) < 1);               // OFF or MANUAL: its word counts again
    s.off = 0; s.l.trust(); s.run(0, 0.02); s.l.trust(); s.run(1400, 4); assert(s.err(1400) < 5); }
  for (double j : {30., 120., -170.}) for (double go : {0., 0.25}) for (double secs : {0.02, 0.4}) {  // one wrong reading, or some: a short stop, then on to the goal
    Sim s(200, 1, 750); s.lag = 70; s.run(1300, 2); if (go) s.run(1800, go);
    s.off = j; s.run(1800, secs); assert(s.us == 0); s.off = 0; s.run(1800, 3); assert(s.us == 1500 && s.err(1800) < 5 && s.l.jumps == 1 && !s.l.jumped); }
  { Lift l; l.top = 450; l.low = 0; l.mid = 100; float a = 100; uint32_t t = 1000;                  // 24 deg in one reading where it does 6: stays 18 wrong, so no signal
    for (int i = 0; i < 20; i++, t += 10) assert(l.step(1800, a += 6, true, t) > 1500);
    a += 24; for (int i = 0; i < 110; i++, t += 10) assert(l.step(1800, a, true, t) == 0);
    assert(l.lost && l.jumps == 1); }
  { Lift l; l.top = 450; l.low = 0; l.mid = 100; float a = 100; uint32_t t = 1000;                  // jumped, and then the lift only stops: that is not the way back
    for (int i = 0; i < 20; i++, t += 10) l.step(1800, a += 8, true, t);
    a += 24; for (int i = 0; i < 220; i++, t += 5) { if (i == 2 || i == 4) a += 1; assert(l.step(1800, a, true, t) == 0); }
    assert(l.lost && l.jumps == 1); }
  { Lift l; l.top = 450; l.low = 0; l.mid = 100; float a = 100; uint32_t t = 1000;                  // the same, but the next reading is right again
    for (int i = 0; i < 20; i++, t += 10) l.step(1800, a += 6, true, t);
    assert(l.step(1800, a + 24, true, t) == 0); a += 10; for (int i = 0; i < 8; i++) l.step(1800, a, true, t += 10);
    assert(!l.jumped && l.jumps == 1 && l.step(1800, a, true, t += 10) > 1500 && fabsf(l.pos - a) < 1); }
  { Sim s(286, 1, 750); s.lag = 70; s.run(1472, 2); s.ok = false; s.run(1472, 0.2); s.off = 100; s.ok = true; s.run(1472, 0.02);       // it stood, one reading failed, the next is far off
    assert(s.us == 0 && s.l.jumped); }
  { Sim s(200, 1, 750); s.lag = 70; s.run(1300, 2); s.run(1800, 0.2); s.ok = false; s.run(1800, 0.2); s.ok = true; s.run(1800, 3);    // no reading for 0.2 s on its way: no jump
    assert(s.l.jumps == 0 && s.err(1800) < 5); }
  { Sim s(200, 1, 750); s.lag = 70; s.run(1300, 2); s.off = 60; s.run(1800, 0.02); s.ok = false; s.run(1800, 1.2); assert(s.l.lost && s.us == 0); }     // jumped, then gone
  { Sim s(0, 1, 750); s.l.mid = 0; s.run(900, 1); for (int i = 0; i < 400; i++) { s.off = i % 3 - 1; s.run(900, 0.005); } assert(s.l.jumps == 0); }   // noise at 0/360
  const double T = LIFT_TOP, L = LIFT_LOW; const double W = fmax(1, (T - L) / 273); const int C = 900 + 2 * (LIFT_TOP - LIFT_LOW);           // W: a longer way takes longer
  for (double at : {T, T + 0.7, T + 3, L, L - 0.7, L - 3., (T + L) / 2}) for (double full : {200., 750., 900.}) {       // never driven past an end
    Sim s(at, 1, full); s.l = Lift(); s.l.mid = (float)at; s.lag = 70; double hi = -1e9, lo = 1e9;
    for (int cmd : {1800, C, 900, 2000, 1400, 900, 1800, 901, C}) for (int i = 0; i < 600 * W; i++) { s.run(cmd, 0.005); hi = fmax(hi, s.deg); lo = fmin(lo, s.deg); }
    printf("start %.1f full %.0f: %.1f to %.1f, ends %.1f\n", at, full, lo, hi, s.deg);
    assert(hi < fmax(at, T) + 6 && lo > fmin(at, L) - 6 && fabs(s.deg - T) < 6);
    s.run(900, 4 * W); assert(fabs(s.deg - L) < 6); }
#if LIFT_TOP == 344
  { Lift l; l.step(0, 4059 * 360.0f / 4096 - 141 * 360.0f / 4096, true, 5); assert(fabsf(l.pos - 344.4f) < 0.5f);    // recorded 2026-12-28: raw 141 = idle
    int down = l.step(900, 4059 * 360.0f / 4096 - 141 * 360.0f / 4096, true, 10); assert(down < 1500); }             // to excavate: down
#endif
#if LIFT_TOP == 318
  for (auto [raw, deg] : {std::pair<int, float>{3083, 0}, {2605, 318}, {1420, 213.8f}}) {          // recorded 2026-12-28 22:17-22:22: dig start, idle, dump end
    Lift l; float a = fmodf(raw * (360.0f / 4096) + 360.0f - 3083 * 360.0f / 4096, 360.0f);
    l.step(0, a, true, 5); assert(fabsf(l.pos - deg) < 0.5f);
    if (deg > 0) assert(l.step(900, a, true, 10) < 1500); else assert(l.step(900 + 2 * 318, a, true, 10) > 1500); }   // down: below 1500, up: above
#endif
  { bool free = false;                                                                             // MANUAL: the stick starts at the bottom, nothing moves
    assert(lift_by_stick(-500, free) == 0 && lift_by_stick(500, free) == 0 && !free);              // before it has been in the middle
    assert(lift_by_stick(60, free) == 0 && free && lift_by_stick(500, free) == 250 && lift_by_stick(-500, free) == -250 && lift_by_stick(-99, free) == 0);
    free = false; assert(lift_by_stick(300, free, 0) == 0 && lift_by_stick(0, free, 0) == 0 && free && lift_by_stick(1, free, 0, 1) == 1); }      // no dead band at all
  puts("lift ok");
}
