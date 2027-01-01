// The whole board program on a PC, with a rover behind it (stub/Arduino.h):   g++ -std=c++17 -I firmware/stm32_esc/test/stub -o /tmp/tm firmware/stm32_esc/test/test_main.cpp && /tmp/tm
// With its own values in place of sequences.h: whatever is set in the dashboard, this checks the program.
#undef NDEBUG
#include <assert.h>
#define LIFT_TOP 1001
#define LIFT_LOW (-2105)
#define LIFT_ZERO 1391
#ifndef LIFT_DIR
#define LIFT_DIR 1                                                // and once with -DLIFT_DIR=-1
#endif
#define ESC_MAX 300
static const float LIFT_JUMP = 228, LIFT_DEADBAND = 20, MOVE_DEG_S = 60, TURN_LEAD_S = 0.06f, MANUAL_SCALE = 0.6f, MANUAL_W_MAX = 2, LIFT_SHARE = 0.5f;
static const int T_DIG = 7, T_DUMP = 8, T_GYRO = 9;               // CH8, CH9, CH10 as keys
static const int CH_STEER = 0, CH_THROTTLE = 1, CH_LIFT = 2, CH_TILT = 4, CH_MODE = 5, CH_DIG = T_DIG, CH_DUMP = T_DUMP, CH_GYRO = T_GYRO;
static const int STEER_SIGN = 1, THROTTLE_SIGN = 1, LIFT_SIGN = -1, TILT_FROM = 2500, TILT_TO = 500, STICK_DEADZONE = 5, LIFT_DEADZONE = 100;
static bool LIFT_FREE = false;
static const char MODE_LOW = 'O', MODE_MID = 'M', MODE_HIGH = 'A';
static const int IDLE_TILT = 2100, IDLE_LIFT = -2048, STAY = -999999, MAX_STEPS = 24;
struct Step { int tilt, lift, drive, ms; float shake_deg, shake_hz; };
static const Step DIG[] = {{1560, STAY, 0, 100, 0, 0}, {1560, 1001, 0, 1400, 0, 0}, {STAY, STAY, -110, 4000, 0, 0}, {STAY, IDLE_LIFT, 0, 3000, 0, 0}, {IDLE_TILT, STAY, 0, 0, 0, 0}};
static const int DUMP_RISE = 50;
static const Step DUMP[] = {{1090, -1297, 0, 2000, 0, 0}, {965, -2105, 95, 2000, 5, 3}, {IDLE_TILT, IDLE_LIFT, 0, 2000, 0, 0}};
#include "../src/main.cpp"

uint16_t c[14]; bool rx_on = true; double lag = 0, sag = 0;       // sag: counts per ms the weight pulls the lift down
void frame() {                                                    // one from the receiver
  uint8_t f[32] = {0x20, 0x40}; uint16_t s = 0xFFFF;
  for (int k = 0; k < 14; k++) { f[2 + 2 * k] = c[k] & 255; f[3 + 2 * k] = c[k] >> 8; }
  for (int k = 0; k < 30; k++) s -= f[k];
  f[30] = s & 255; f[31] = s >> 8;
  for (uint8_t b : f) rx.in.push_back(b);
}
void run(int ms, const char *keep = nullptr) {                    // keep: a command repeated every 50 ms, as the Pi does
  static long seq = 0;
  for (int i = 0; i < ms; i++) {
    if (rx_on && millis() % 7 == 0) frame();
    if (keep && i % 50 == 0) {
      char b[80], t[90]; snprintf(b, sizeof b, "%c,%ld%s", keep[0], ++seq, keep + 1);
      snprintf(t, sizeof t, "$%s*%02X\n", b, xor_sum(b, b + strlen(b))); for (char *p = t; *p; p++) pi.in.push_back(*p);
    }
    for (int k = 0; k < 4; k++) { board.us += 250; loop(); }
    double r = out_right - 1500, l = out_left - 1500, m = lift_sig ? lift_sig - 1500 : 0;
    board.yaw_rate += ((r - l) / 200 - board.yaw_rate) * 0.01;
    lag += ((fabs(m) < 40 ? 0 : m * 1.2) - lag) * 0.015; board.lift += board.dir * lag * 0.0114 - sag;
  }
}
std::string last(const char *what) {                              // the newest line that starts with what
  size_t i = pi.out.rfind(std::string("#") + what); return i == std::string::npos ? "" : pi.out.substr(i, pi.out.find('\n', i) - i);
}
double field(const char *k) { std::string s = last("S,"); size_t i = s.find(std::string(",") + k + "="); assert(i != std::string::npos); return atof(s.c_str() + i + strlen(k) + 2); }
double near(double a, double b, double tol) { return fabs(a - b) <= tol; }

int main() {
  board.enc_off = LIFT_ZERO; board.dir = LIFT_DIR; board.lift = IDLE_LIFT; board.nose = 0.1;
  for (auto &v : c) v = 1500;
  c[CH_MODE] = c[T_DIG] = c[T_DUMP] = c[T_GYRO] = 1000;
  // the receiver is lost while the board starts: the old stick positions still waiting in the buffer do nothing
  c[CH_MODE] = 1500; c[CH_THROTTLE] = 2000; frame(); frame(); rx_on = false;
  setup(); for (int i = 0; i < 300; i++) { run(1); assert(mode == 'O' && !rx_ok && out_right == 1500); }
  c[CH_MODE] = 1000; c[CH_THROTTLE] = 1500; rx_on = true; run(2500);
  assert(calibrated && mode == 'O' && out_right == 1500 && !out_tilt && !lift_sig);
  // once a second a line that says it all, with a right checksum and in one piece
  std::string s = last("S,"); size_t star = s.find('*');
  assert(star != std::string::npos && star < 300 && strtol(s.c_str() + star + 1, 0, 16) == xor_sum(s.c_str() + 1, s.c_str() + star));
  assert(near(field("nose"), 5.7, 0.2) && near(field("lift"), IDLE_LIFT, 1) && field("raw") == 2048 && field("zero") == 1391 && field("raw") >= 0 && field("magnet") == 64 && field("rx") == 1 && near(field("bias"), 1.15, 0.1));
  { int n = 0; for (size_t i = 0; (i = pi.out.find("#S,", i)) != std::string::npos; i++) n++; assert(n >= 2 && n <= 7); }
  { pi.out.clear(); run(1000); int k = 0;
    for (size_t i = 0; (i = pi.out.find("#T,", i)) != std::string::npos; i++) k++;
    assert(k >= 45 && k <= 51 && near(atof(last("T,").c_str() + last("T,").find(',', 3) + 1), field("nose") * 17.45, 2)); }
  c[12] = 1777; run(300); assert(last("R,").find(",1777,") != std::string::npos); c[12] = 1500;

  // by hand: the tilt's own range, the turned lift stick, only after it has been moved
  c[CH_MODE] = 1500; c[CH_TILT] = 1250; c[CH_LIFT] = 1000; run(300);
  assert(mode == 'M' && out_tilt == 2000 && lift_sig == 1500);
  const int UP = LIFT_DIR > 0 ? 1000 : 2000;
  c[CH_LIFT] = 1500; run(50); c[CH_LIFT] = UP; run(100); assert(lift_sig == 1500 + 250 * LIFT_DIR); c[CH_LIFT] = 1500; run(1000);
  c[CH_THROTTLE] = 2000; run(300); assert(out_right > 1700 && out_left > 1700); c[CH_THROTTLE] = 1500; run(200); assert(out_right == 1500);

  // the gyro starts from 0 by a key, by a command, and when AUTO begins; the yaw for the Pi counts on
  c[CH_STEER] = 1000; run(1500); c[CH_STEER] = 1500; run(1200);
  double turned = yaw; assert(turned > 1 && near(field("yaw"), turned * 57.3, 1.5));
  c[T_GYRO] = 2000; run(1300); assert(near(field("yaw"), 0, 0.3) && near(yaw, turned, 0.01) && field("resets") == 1); c[T_GYRO] = 1000;
  board.bias = 0.05; run(700, "Z"); run(3000); assert(field("resets") >= 2 && near(bias[2], 0.05, 0.002) && near(yaw, turned, 0.1));       // it drifts until the new bias is known
  int n = resets; c[CH_MODE] = 2000; run(200); assert(mode == 'A' && resets == n + 1);
  run(200, "C,S,0,0"); run(1000, "C,D,200,0"); n = resets; run(100, "C,D,200,0"); run(60, "Z"); assert(resets == n && last("A,").find("BUSY") != std::string::npos);     // not while the Pi drives

  // dig from the Pi: done, bucket back in idle
  run(200, "C,S,0,0"); run(40000, "X,55,E"); assert(last("X,").find("X,55,OK") != std::string::npos && near(board.lift, IDLE_LIFT, 25));
  // the arm rocks the rover while it digs: that is a turn, not the gyro's zero (30 December: it went from 0.06 to -0.03 deg/s in a dig and stayed there)
  { int ms = 0; run(200, "C,S,0,0"); while (out_right > 1450 && ms++ < 30000) run(1, ms % 50 == 1 ? "X,54,E" : nullptr);          // it backs up,
    while (out_right != 1500 && ms++ < 30000) run(1, ms % 50 == 1 ? "X,54,E" : nullptr);                                         // then the lift comes up
    run(800, "X,54,E"); double y = yaw, z = bias[2]; board.bias += 0.01; run(1500, "X,54,E"); board.bias -= 0.01;
    assert(bucket_active && near(bias[2], z, 0.0002) && near(yaw - y, 0.015, 0.002)); run(20000, "X,54,E"); assert(last("X,").find("X,54,OK") != std::string::npos); }
  // and where it only stands, a second of rocking moves it by a tenth of that at most
  { run(3000, "C,S,0,0"); double z = bias[2]; board.bias += 0.01; run(1000, "C,S,0,0"); board.bias -= 0.01; assert(near(bias[2], z, 0.0011)); run(3000, "C,S,0,0"); }
  // the largest tilt since the last line: at 0.4 m/s the nose is in a crater for less than a second
  assert(near(field("most"), 5.7, 0.3)); board.nose = 0.3; run(2500, "C,S,0,0"); board.nose = 0.1; { double top = 0; for (int i = 0; i < 20; i++) { run(500, "C,S,0,0"); top = fmax(top, field("most")); } assert(top > 8 && near(field("most"), 5.7, 0.6)); }
  // AUTO from OFF: no goal from the Pi yet: the lift is held where it stands (2026-12-30: silence let it run up by itself); OFF is silent
  { uint16_t was = c[CH_MODE]; c[CH_MODE] = 1000; run(300); assert(mode == 'O' && !lift_sig); c[CH_MODE] = was; run(300, "V,58,0,0"); assert(mode == 'A' && near(out_lift, board.lift, 25) && lift_sig == 1500); }
  // the encoder jumps on the way: only the stop signal to the lift, but every other step of the dig and of the dump after it (operator 2026-12-30)
  board.enc_off = LIFT_ZERO; run(200, "C,S,0,0");
  { int ms = 0; while (abs(lift_sig - 1500) < 100 && ms++ < 30000) run(1, ms % 50 == 1 ? "X,56,E" : nullptr); assert(ms < 30000); }
  board.enc_off = LIFT_ZERO + 683; run(30, "X,56,E"); assert(lift_sig == 1500 && field("jumps") == 0);
  run(1200, "X,56,E"); assert(bucket_active && lift_ctl.lost && lift_sig == 1500 && field("jumps") == 1 && field("stuck") == 2);
  double at = board.lift;
  { int ms = 0; while (out_right > 1450 && ms++ < 30000) run(1, ms % 50 == 1 ? "X,56,E" : nullptr); assert(ms < 30000 && lift_sig == 1500); }        // it still backs up
  run(40000, "X,56,E"); assert(last("X,").find("X,56,JUMP") != std::string::npos && lift_sig == 1500 && out_right == 1500 && out_tilt == IDLE_TILT && near(board.lift, at, 6));
  run(200, "C,S,0,0"); run(300, "C,D,200,0"); assert(out_right > 1550); run(200, "C,S,0,0");      // and drives on
  { int ms = 0; while (out_tilt > 1000 && ms++ < 30000) run(1, ms % 50 == 1 ? "X,57,D" : nullptr); assert(ms < 30000); }                          // it still tips
  run(40000, "X,57,D"); assert(last("X,").find("X,57,JUMP") != std::string::npos && out_tilt == IDLE_TILT && lift_sig == 1500 && near(board.lift, at, 6));
  board.enc_off = LIFT_ZERO; run(8000, "C,S,0,0"); assert(!lift_ctl.jumped && near(board.lift, IDLE_LIFT, 25));       // right again: the lift goes where it belongs
  // every dump of a run 50 higher, up to the upper end; the arm goes up while the bucket tips; idle stays idle (operator 2026-12-31)
  { auto top = [&](const char *k) { int hi = -99999; run(100, "C,S,0,0"); for (int i = 0; i < 12000; i++) { run(1, i % 50 ? nullptr : k); if (bucket_active && out_tilt < 1100) hi = std::max(hi, pi_lift); }
      assert(!bucket_active && near(board.lift, IDLE_LIFT, 25)); return hi; };
    c[CH_MODE] = 1500; run(4000); c[CH_MODE] = 2000; run(500); assert(dumps == 0);
    int a = top("X,71,D"), b = top("X,72,D"); assert(b == a + 50 && dumps == 2);
    run(100, "C,S,0,0"); run(1000, "X,73,D"); assert(bucket_active && abs(out_tilt - (IDLE_TILT + 1090) / 2) < 40 && near(pi_lift, (IDLE_LIFT - 1297 + 150) / 2, 60)); run(12000, "X,73,D"); assert(dumps == 3);      // half way both
    rx_on = false; run(20000); rx_on = true; run(700); assert(mode == 'A' && dumps == 3);                                       // a short radio gap is the same run
    run(100, "C,S,0,0"); run(500, "X,74,D"); run(60, "C,S,0,0"); assert(!bucket_active && dumps == 3);                         // cut off: the next is not higher
    // the way back to idle goes on while the Pi drives: done for the Pi before it, slowly, not in one jump; AUTO off ends it
    { int ms = 0; run(100, "C,S,0,0"); while ((bucket_active || !ms) && ms < 20000) run(1, ms++ % 50 ? nullptr : "X,76,D"); int from = out_tilt, k = dumps;
      assert(ms < 20000 && home_ms && last("X,").find("X,76,OK,2100") != std::string::npos && from < 1000);
      int was = out_tilt; for (int i = 0; i < 1000; i++) { run(1, i % 50 == 0 ? "C,D,200,0" : i % 50 == 25 ? "V,2100,-2048" : nullptr); assert(out_tilt - was < 20 && out_tilt >= was); was = out_tilt; }
      assert(out_right > 1550 && was > from + 300 && was < 2000); run(1500, "V,2100,-2048"); assert(!home_ms && out_tilt == 2100 && dumps == k); dumps--; }
    run(5000, "V,1500,1"); dumps = 1000; assert(top("X,75,D") <= LIFT_TOP && dumps == 1001);
    c[CH_MODE] = 1500; run(4000); assert(dumps == 0); c[CH_MODE] = 2000; run(500); run(5000, "C,S,0,0"); }
  board.enc_there = false; run(40000, "X,58,E"); assert(last("X,").find("X,58,") != std::string::npos && !bucket_active && out_tilt == IDLE_TILT); board.enc_there = true; run(300, "C,S,0,0");
  // the Pi was silent: a lift command that comes late is refused until a stop came
  run(2000); { int was = pi_lift; assert(pi_failsafe); run(60, "V,1500,900"); assert(last("A,").find("FAILSAFE") != std::string::npos && pi_lift == was); }
  run(100, "C,S,0,0"); run(60, "V,1500,-1000"); assert(pi_lift == -1000); run(60, "V,1500,1000000"); assert(last("A,").find("BAD") != std::string::npos && pi_lift == -1000);
  c[CH_MODE] = 1000; run(300);

  // dig on a key, by hand: up = runs, down = stops; a key that is up when MANUAL begins does nothing
  c[T_DIG] = 2000; c[CH_MODE] = 1500; run(500); assert(mode == 'M' && !bucket_active);
  c[T_DIG] = 1000; run(100); c[T_DIG] = 2000; run(300); assert(bucket_active);
  c[T_DIG] = 1000; run(100); assert(!bucket_active && out_right == 1500 && last("X,").find("ABORT") != std::string::npos);
  c[T_DIG] = 2000; run(300); c[T_DUMP] = 2000; run(300); assert(bucket_active); c[T_DIG] = 1000; run(100); assert(!bucket_active && out_right == 1500);     // the other key does not keep it running
  run(1000); assert(!bucket_active); c[T_DUMP] = 1000; run(100);
  c[T_DIG] = 2000; c[CH_MODE] = 1000; run(100); c[CH_MODE] = 1500; run(100); c[T_DIG] = 0; run(50); c[T_DIG] = 2000; run(300); assert(mode == 'M' && !bucket_active);     // no pulse is not "down"
  c[T_DIG] = 1000; run(100);
  c[T_DUMP] = 2000; run(60000); assert(!bucket_active && last("X,").find("X,-2,OK") != std::string::npos && near(board.lift, IDLE_LIFT, 25) && out_right == 1500);
  c[T_DUMP] = 1000; run(100); assert(out_tilt == 2000);

  // by hand it stops at both ends and comes back from them; without the encoder it stands; after a new start it stands at the same number
  for (int i = 0; i < 2; i++) for (int to : {UP, 3000 - UP}) {
    double hi = -1e9, lo = 1e9; c[CH_LIFT] = to; for (int k = 0; k < 20000; k++) { run(1); hi = fmax(hi, board.lift); lo = fmin(lo, board.lift); }
    assert(hi < LIFT_TOP + 30 && lo > LIFT_LOW - 75 && near(board.lift, to == UP ? LIFT_TOP : LIFT_LOW, 40) && lift_sig == 1500); }
  c[CH_LIFT] = UP; run(200); board.enc_there = false; run(400); assert(lift_sig == 1500); board.enc_there = true; run(300); assert(lift_sig != 1500); c[CH_LIFT] = 1500; run(1000);
  LIFT_FREE = true; c[CH_LIFT] = UP; run(4000); assert(board.lift > LIFT_TOP + 500 && lift_sig == 1500 + 250 * LIFT_DIR); c[CH_LIFT] = 1500; run(1000);
  { double at = board.lift; run(2000); assert(near(board.lift, at, 2) && lift_sig == 1500); LIFT_FREE = false; }                // no ends: the middle is stop, as before
  // with ends the stick's place is the lift's place, also with a weight on it; never faster than half
  const double MID = (LIFT_TOP + LIFT_LOW) / 2.0, HALF = (LIFT_TOP - LIFT_LOW) / 2.0;
  board.lift = MID; lift_ctl = Lift(); lift_ctl.jump = LIFT_JUMP; held = 0; c[CH_LIFT] = 1500; run(300);
  for (double w : {0., 0.03}) { sag = w; for (double part : {1., 0., -1., 0.5, -0.5, 0.}) {
    c[CH_LIFT] = 1500 + (int)(part * (UP - 1500)); for (int k = 0; k < 4000; k++) { run(1); assert(abs(lift_sig - 1500) <= 250); }
    assert(near(board.lift, MID + part * HALF, 30) && board.lift < LIFT_TOP + 30 && board.lift > LIFT_LOW - 30); double at = board.lift; run(3000); assert(near(board.lift, at, 45)); } }
  sag = 0;
  // MANUAL begins with the stick down: nothing moves until the stick does; AUTO takes the lift over where it is
  for (char from : {'O', 'A'}) { c[CH_LIFT] = 1500; run(3000); double at = board.lift; c[CH_MODE] = from == 'O' ? 1000 : 2000; run(300); assert(mode == from); c[CH_LIFT] = 3000 - UP; run(300);
    c[CH_MODE] = 1500; run(3000); assert(mode == 'M' && near(board.lift, at, 25)); c[CH_LIFT] += UP > 1500 ? 100 : -100; run(4000); assert(near(board.lift, LIFT_LOW + 0.2 * HALF, 30)); }
  // the encoder is wrong for longer than 1 s: it stands, and follows the stick again once that is moved
  c[CH_LIFT] = 1500; run(3000); board.lift += 700; { double at = board.lift; run(4000); assert(near(board.lift, at, 30)); c[CH_LIFT] = UP; run(4000); assert(near(board.lift, LIFT_TOP, 30)); }
  c[CH_LIFT] = 1500; run(3000);
  for (double at : {(double)LIFT_LOW, (double)LIFT_TOP, 0.}) { board.lift = at; lift_ctl = Lift(); lift_ctl.jump = LIFT_JUMP; held = 0; run(100); assert(near(lift_ctl.pos, at, 2)); }
  board.lift = IDLE_LIFT; lift_ctl = Lift(); lift_ctl.jump = LIFT_JUMP; held = 0; run(100);

  // the weight pulls: the encoder holds the lift where the stick says, and in AUTO without a goal; not in OFF
  board.lift = LIFT_LOW + 600; run(1500); sag = 0.06; c[CH_LIFT] = UP; run(400); c[CH_LIFT] = 1500; run(3000);
  { double at = board.lift; run(10000); assert(mode == 'M' && near(board.lift, at, 60));
    c[CH_MODE] = 2000; run(300, "V,59,0,0"); at = board.lift; run(10000, "V,60,0,0"); assert(mode == 'A' && near(board.lift, at, 60));
    c[CH_MODE] = 1000; run(1000); assert(mode == 'O' && !lift_sig && !out_lift && board.lift < at - 30); }
  sag = 0; board.lift = IDLE_LIFT; lift_ctl = Lift(); lift_ctl.jump = LIFT_JUMP; held = 0; c[CH_MODE] = 1500; run(300);
  // far outside its ends it is only stopped, never driven back by itself
  board.lift = LIFT_TOP + 600; lift_ctl = Lift(); lift_ctl.jump = LIFT_JUMP; held = 0; lift_ctl.seen = true; lift_ctl.pos = LIFT_TOP + 600; lift_ctl.prev = enc_raw = (int)board.lift & 4095; held = 0;
  run(2000); assert(lift_sig == 1500 && !out_lift && near(board.lift, LIFT_TOP + 600, 5));
  board.lift = IDLE_LIFT; lift_ctl = Lift(); lift_ctl.jump = LIFT_JUMP; held = 0; run(300);

  // a channel that is used but not there, or no receiver: OFF
  c[CH_STEER] = 0; run(300); assert(mode == 'O' && last("R,").find(",0,1500,") != std::string::npos); c[CH_STEER] = 1500; run(300); assert(mode == 'M');
  rx_on = false; run(300); assert(mode == 'O' && !out_tilt && !lift_sig && out_right == 1500 && last("R,").find(",0,0,0,0,") != std::string::npos);
  c[T_GYRO] = 2000; n = resets; rx_on = true; run(300); assert(mode == 'M' && resets == n);          // up when the receiver comes back: no reset
  c[T_GYRO] = 1000; run(50); c[T_GYRO] = 2000; run(50); assert(resets == n + 1);
  puts("board ok");
}
