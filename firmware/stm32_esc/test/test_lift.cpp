// g++ -o /tmp/tl firmware/stm32_esc/test/test_lift.cpp && /tmp/tl      and again with other ends: -DLIFT_TOP=3900 "-DLIFT_LOW=(-20)"
// Positions are encoder values, 4096 to a turn, speeds are values per second.
#undef NDEBUG
#include <algorithm>
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include "../src/lift.h"
using std::max;
struct Sim {   // motor with 0.1 s lag, encoder at 100 Hz, control at 200 Hz
  Lift l; double at, v = 0; int wire; double full, lo = -1e9, hi = 1e9; uint32_t t = 0; double enc; int us = 0, every = 10; bool ok = true; double lag = 100; int dead = 0, zone = 0;   // ms, us
  double load = 0;                                                                               // us the motor needs only to carry the weight; standing, it sinks 60/s
  double off = 0;                                                                                // the encoder says this much too much
  int q[16] = {};
  Sim(double d, int w, double f) : at(d), wire(w), full(f), enc(d) { l.top = 5120; l.low = 0; l.mid = (float)d; }
  void run(int cmd, double s) {
    for (int i = 0; i < s * 200; i++, t += 5) {
      if (t % every == 0) enc = fmod(fmod(round(at + off), 4096) + 4096, 4096);
      us = l.step(cmd, (float)enc, ok, t);
      q[t / 5 % 16] = us; int us_d = q[(t / 5 + 16 - dead / 5) % 16];
      double u = us_d ? us_d - 1500 : 0;
      if (load && fabs(u) > zone) u = u > 0 ? fmax(u - load, zone) : u - load;
      u = fabs(u) <= zone ? 0 : (u > 0 ? u - zone : u + zone) / 500; if (load && !u) at -= 0.3;
      v += (wire * u * full - v) * 5 / lag; at += v * 0.005;
      if (at < lo) { at = lo; v = 0; } if (at > hi) { at = hi; v = 0; }
    }
  }
  double err(int cmd) { return fabs(remainder(fmin(cmd, 5120) - at, 4096)); }
};
int main() {
  for (int wire : {1}) for (double full : {683., 2276., 6827., 8533., 10240.}) for (double lag : {50., 100., 150.}) for (int cmd : {569, 1991, 5086, 5120, 5120}) {
    Sim s(3254, wire, full); s.lag = lag; s.every = 20; s.run(cmd, 25);
    assert(s.l.jumps == 0);                                                                         // fast is not a jump
    if (s.err(cmd) > 25 || s.us != 1500) { printf("wire %d full %.0f lag %.0f cmd %d err %.1f us %d\n", wire, full, lag, cmd, s.err(cmd), s.us); return 1; }
  }
  { Sim s(3982, 1, 2276); s.l.mid = -114; s.run(853, 5); assert(fabs(s.at - 4949) < 25); }                 // through zero, short way
  { Sim s(3254, 1, 2276); s.hi = 3413; s.run(5120, 5); assert(s.l.fault && s.us == 1500);           // end stop: gives up
    s.run(3129, 5); assert(!s.l.fault && s.err(3129) < 25); }                                    // a new command works again
  { Sim s(3254, 1, 2276); s.run(5120, 0.3); s.ok = false; s.run(5120, 0.1); assert(s.us == 1500); } // encoder lost: stop
  { Sim s(3254, 1, 2276); s.ok = false; s.run(5120, 0.1); s.at = 2276; s.ok = true; s.run(2844, 4); assert(s.err(2844) < 25); }  // back after a loss
  { Sim s(3254, 1, 2276); s.run(0, 1); assert(s.us == 0 && s.at == 3254); }                         // OFF: no signal
  { Sim s(0, 1, 8533); s.lag = 70; s.run(1, 1); s.run(5120, 2); assert(fabs(s.at - 5120) < 25);     // stick flicked end to end:
    s.run(0, 1); s.run(5120, 1); assert(fabs(s.at - 5120) < 25);                                   // OFF keeps the turn
    s.run(1, 2); assert(fabs(s.at) < 25); }                                                    // full turn, and back
  for (int cmd : {853, 1991, 3413, 5120}) {                                                       // motor wires swapped: stops
    Sim s(2276, -1, 8533); s.lag = 70; s.run(cmd, 5); assert(s.l.fault && s.us == 1500 && s.v < 12 && fabs(s.at - 2276) < 2276); }
  for (int dead : {0, 15, 30, 45}) for (int zone : {30, 35, 48}) for (double full : {6827., 8533., 10240.}) {                         // real motor (recorded
    Sim s(4085, 1, full); s.lag = 40; s.dead = dead; s.zone = zone; s.run(5120, 0.5); s.run(569, 3); double lo = 1e9, hi = -1e9;   // 2026-12-25: none below ~45 us): must stand still. With less than ~30 the dead band of 20 is too narrow and it swings
    for (int i = 0; i < 400; i++) { s.run(569, 0.005); lo = fmin(lo, s.at); hi = fmax(hi, s.at); }
    if (hi - lo > 6 || s.err(569) > 25 || s.l.fault) { printf("shakes: dead %d full %.0f swing %.1f err %.1f\n", dead, full, hi - lo, s.err(569)); return 1; } }
  for (double at : {-15., 15., 3129., 4938.}) {                                                        // switched on in a pose: right turn, no move
    Sim s(at, 1, 8533); s.lag = 70; s.run(0, 0.5); s.run(max(1, (int)at), 2); assert(fabs(s.at - at) < 25); }
  for (double at = (LIFT_TOP + LIFT_LOW) / 2 - 2040; at <= (LIFT_TOP + LIFT_LOW) / 2 + 2040; at += 7) {                                                       // started anywhere in the travel: the right turn
    Sim s(at, 1, 8533); s.l = Lift(); s.run(0, 0.1); assert(fabs(s.l.pos - at) < 1.1); }
  for (double j : {341., -512., 1138., 2037.}) for (double go : {0., 0.25}) {                          // the encoder jumps while the lift stands, or on its way up,
    Sim s(3254, 1, 8533); s.lag = 70; s.run(3254, 2); assert(s.us == 1500);                          // and stays wrong: no signal at once and for good
    if (go) { s.run(5120, go); assert(s.us > 1500); }
    s.off = j; s.run(5120, 0.02); assert(s.us == 0 && s.l.jumped && !s.l.lost);
    double at = s.at; for (int i = 0; i < 600; i++) { s.run(i / 100 % 2 ? 1 : 5120, 0.005); assert(s.us == 0); }
    assert(s.l.lost && s.l.jumps == 1 && fabs(s.at - at) < (go ? 683 : 11));
    s.l.trust(); assert(!s.l.jumped && fabs(remainder(s.l.pos - s.at - j, 4096)) < 11);               // OFF or MANUAL: its word counts again
    s.off = 0; s.l.trust(); s.run(0, 0.02); s.l.trust(); s.run(2844, 4); assert(s.err(2844) < 25); }
  for (double j : {341., 1365., -1934.}) for (double go : {0., 0.25}) for (double secs : {0.02, 0.4}) {  // one wrong reading, or some: a short stop, then on to the goal
    Sim s(2276, 1, 8533); s.lag = 70; s.run(2276, 2); if (go) s.run(5120, go);
    s.off = j; s.run(5120, secs); assert(s.us == 0); s.off = 0; s.run(5120, 3); assert(s.us == 1500 && s.err(5120) < 25 && s.l.jumps == 1 && !s.l.jumped); }
  { Lift l; l.top = 5120; l.low = 0; l.mid = 1138; float a = 1138; uint32_t t = 1000;                  // 273 in one reading where it does 68: stays 205 wrong, so no signal
    for (int i = 0; i < 20; i++, t += 10) assert(l.step(5120, a += 68, true, t) > 1500);
    a += 273; for (int i = 0; i < 110; i++, t += 10) assert(l.step(5120, a, true, t) == 0);
    assert(l.lost && l.jumps == 1); }
  { Lift l; l.top = 5120; l.low = 0; l.mid = 1138; float a = 1138; uint32_t t = 1000;                  // jumped, and then the lift only stops: that is not the way back
    for (int i = 0; i < 20; i++, t += 10) l.step(5120, a += 91, true, t);
    a += 273; for (int i = 0; i < 220; i++, t += 5) { if (i == 2 || i == 4) a += 11; assert(l.step(5120, a, true, t) == 0); }
    assert(l.lost && l.jumps == 1); }
  { Lift l; l.top = 5120; l.low = 0; l.mid = 1138; float a = 1138; uint32_t t = 1000;                  // the same, but the next reading is right again
    for (int i = 0; i < 20; i++, t += 10) l.step(5120, a += 68, true, t);
    assert(l.step(5120, a + 273, true, t) == 0); a += 114; for (int i = 0; i < 8; i++) l.step(5120, a, true, t += 10);
    assert(!l.jumped && l.jumps == 1 && l.step(5120, a, true, t += 10) > 1500 && fabsf(l.pos - a) < 11); }
  { Sim s(3254, 1, 8533); s.lag = 70; s.run(3254, 2); s.ok = false; s.run(3254, 0.2); s.off = 1138; s.ok = true; s.run(3254, 0.02);       // it stood, one reading failed, the next is far off
    assert(s.us == 0 && s.l.jumped); }
  { Sim s(2276, 1, 8533); s.lag = 70; s.run(2276, 2); s.run(5120, 0.2); s.ok = false; s.run(5120, 0.2); s.ok = true; s.run(5120, 3);    // no reading for 0.2 s on its way: no jump
    assert(s.l.jumps == 0 && s.err(5120) < 25); }
  { Sim s(2276, 1, 8533); s.lag = 70; s.run(2276, 2); s.off = 683; s.run(5120, 0.02); s.ok = false; s.run(5120, 1.2); assert(s.l.lost && s.us == 0); }     // jumped, then gone
  { Sim s(0, 1, 8533); s.l.mid = 0; s.run(1, 1); for (int i = 0; i < 400; i++) { s.off = (i % 3 - 1) * 11; s.run(1, 0.005); } assert(s.l.jumps == 0); }   // noise at 0/360
  { Sim s(0, 1, 8533); s.l = Lift(); s.l.top = 1001; s.l.low = -2105; s.l.mid = -552; s.at = 1001; s.lag = 70; s.run(0, 0.1);     // the travel goes through 0 (30 December):
    double hi = -1e9; for (int i = 0; i < 600; i++) { s.run(-2048, 0.005); hi = fmax(hi, s.at); }                             // down from 1001 to 2048, never up to it
    assert(fabs(s.at + 2048) < 25 && hi < 1010 && !s.l.fault); s.run(1001, 3); assert(fabs(s.at - 1001) < 25);
    s.run(1, 3); assert(fabs(s.at) < 25); }
  for (int off : {0, 15, 19, -19, 21, 40, -40}) {                                                 // the dead band: within 20 the motor stands, beyond it goes there
    Sim s(1138, 1, 8533); s.lag = 40; s.zone = 45; s.dead = 30; s.run(0, 0.1); s.run(1138 + off, 0.05);
    assert((s.us != 1500) == (abs(off) > 20)); s.run(1138 + off, 2); assert(s.us == 1500 && !s.l.fault && s.err(1138 + off) < 21); }
  { Sim s(1138, 1, 8533); s.lag = 40; s.l.dead = 100; s.run(0, 0.1); s.run(1138 + 90, 1); assert(s.at == 1138); }                 // another one from the dashboard
  const double T = LIFT_TOP, L = LIFT_LOW; const double W = fmax(1, (T - L) / 3106);           // W: a longer way takes longer
  auto to = [](double v) { return v ? (int)v : 1; };
  for (double at : {T, T + 8, T + 34, L, L - 8, L - 34, (T + L) / 2}) for (double full : {2276., 8533., 10240.}) {       // never driven past an end
    Sim s(at, 1, full); s.l = Lift(); s.l.mid = (float)at; s.lag = 70; double hi = -1e9, lo = 1e9;
    for (int cmd : {to(T + 3000), to(T), to(L), to(T + 9000), to((T + 2 * L) / 3), to(L), to(T + 1), to(L - 500), to(T)}) for (int i = 0; i < 600 * W; i++) { s.run(cmd, 0.005); hi = fmax(hi, s.at); lo = fmin(lo, s.at); }
    printf("start %.0f full %.0f: %.0f to %.0f, ends %.0f\n", at, full, lo, hi, s.at);
    assert(hi < fmax(at, T) + 68 && lo > fmin(at, L) - 68 && fabs(s.at - T) < 25);
    s.run(to(L), 4 * W); assert(fabs(s.at - L) < 25); }
  { bool free = false;                                                                             // MANUAL: the stick starts at the bottom, nothing moves
    assert(lift_by_stick(-500, free) == 0 && lift_by_stick(500, free) == 0 && !free);              // before it has been in the middle
    assert(lift_by_stick(60, free) == 0 && free && lift_by_stick(500, free) == 250 && lift_by_stick(-500, free) == -250 && lift_by_stick(-99, free) == 0);
    free = false; assert(lift_by_stick(300, free, 0) == 0 && lift_by_stick(0, free, 0) == 0 && free && lift_by_stick(1, free, 0, 1) == 1); }      // no dead band at all
  for (double load : {10., 40., 80.}) {                                                             // a heavy arm sinks: held, also where the first push is too weak
    Sim s(2000, 1, 8533); s.lag = 40; s.zone = 45; s.dead = 30; s.load = load; s.run(2000, 1); double lo = 1e9;
    for (int i = 0; i < 6000; i++) { s.run(2000, 0.005); lo = fmin(lo, s.at); }
    printf("load %.0f us: sinks at most %.0f\n", load, 2000 - lo); assert(lo > 2000 - 60 - 3 * load); }
  puts("lift ok");
}
