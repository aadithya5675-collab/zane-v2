// g++ -o /tmp/tl firmware/stm32_esc/test/test_lift.cpp && /tmp/tl
#undef NDEBUG
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include "../src/lift.h"
struct Sim {   // motor with 0.1 s lag, encoder at 50 Hz, control at 200 Hz
  Lift l; double deg, v = 0; int wire; double full, lo = -1e9, hi = 1e9; uint32_t t = 0; double enc; int us = 0; bool ok = true; double lag = 100; int dead = 0, zone = 0;   // ms, us
  int q[16] = {};
  Sim(double d, int w, double f) : deg(d), wire(w), full(f), enc(d) {}
  void run(int cmd, double s) {
    for (int i = 0; i < s * 200; i++, t += 5) {
      if (t % 20 == 0) enc = fmod(fmod(deg, 360) + 360, 360);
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
    Sim s(286, wire, full); s.lag = lag; s.run(cmd, 25);
    if (s.err(cmd) > 5 || s.us != 1500) { printf("wire %d full %.0f lag %.0f cmd %d err %.1f us %d\n", wire, full, lag, cmd, s.err(cmd), s.us); return 1; }
  }
  { Sim s(350, 1, 200); s.run(1050, 5); assert(fabs(s.deg - 435) < 5); }                 // through zero, short way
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
  puts("lift ok");
}
