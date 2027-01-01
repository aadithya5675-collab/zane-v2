"""Print the bucket routine timeline from main.cpp's own code (compiled natively with g++, e.g. in WSL).
    python firmware/stm32_esc/test/bucket_timeline.py   (needs g++ on PATH; on Windows run it inside WSL)"""
import os
import subprocess
import sys
import tempfile

here = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(here, '..', 'src', 'main.cpp'), encoding='utf-8').read()
consts = src[src.index('static const float B_US_PER_DEG'):src.index('void start_bucket(long id, char routine);')]
funcs = src[src.index('void start_bucket(long id, char routine) {'):src.index('void run_auto(float dt')]
harness = f'#include "{os.path.join(here, "..", "src", "lift.h")}"\n' + r'''
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <algorithm>
#include <cstring>
using std::max; using std::min;
static const int SERVO_MIN = 500, SERVO_MAX = 2500;
template<class T> T constrain(T v, T a, T b) { return v < a ? a : (v > b ? b : v); }
uint32_t fake_ms = 0; uint32_t millis() { return fake_ms; }
int out_tilt = 0, out_lift = 0, pi_tilt = 0, pi_lift = 0; char pi_drive = 'S'; bool holding = false; float i_term = 0; struct { bool lost = false; } lift_ctl;
float last_r = 0; char sent[64] = "";
void write_esc(float r, float) { last_r = r; }
float steer_pid(float, bool, float, float) { return 0.0f; }
void send(const char *b) { snprintf(sent, sizeof sent, "%s", b); }
''' + consts + 'int lift_cmd(float raw) { int v = (int)lroundf(raw); return v ? v : 1; }\nint lift_now() { return B_IDLE_L; }\n' + funcs + r'''
int main() {
  int bad = 0;
  for (char r : {'E', 'D'}) {
    out_tilt = B_IDLE_T; out_lift = B_IDLE_L; fake_ms = 1000; sent[0] = 0;
    start_bucket(7, r);
    int last_seg = -1;
    printf("== %c\n", r);
    while (bucket_active && fake_ms < 4000000) {
      run_bucket(0.005f, fake_ms);
      if (pi_tilt < SERVO_MIN || pi_tilt > SERVO_MAX || !pi_lift || (pi_lift != 1 && (pi_lift < LIFT_LOW || pi_lift > LIFT_TOP))) bad++;
      if (bseg_i != last_seg && bucket_active) {
        printf("  t=%6.2f s: tilt %d lift %d drive %+.0f\n", (fake_ms - 1000) / 1000.0, pi_tilt, pi_lift, last_r);
        last_seg = bseg_i;
      }
      fake_ms += 5;
    }
    printf("  done %.2f s: %s\n", (fake_ms - 1005) / 1000.0, sent);
    if (last_r != 0 || bucket_active || bseg_n > MAX_STEPS) bad++;                        // ends stopped
    if (pi_tilt != B_IDLE_T || pi_lift != B_IDLE_L) printf("  note: does not end in the idle pose\n");
  }
  return bad != 0;
}
'''
with tempfile.TemporaryDirectory() as d:
    c, exe = os.path.join(d, 'h.cpp'), os.path.join(d, 'h')
    open(c, 'w').write(harness)
    subprocess.run(['g++', '-std=c++17', '-Wall', '-o', exe, c], check=True)
    sys.exit(subprocess.run([exe]).returncode)
