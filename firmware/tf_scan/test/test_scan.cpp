// The sweeping TF-Luna on a PC: g++ -std=c++17 -Wall -I firmware/tf_scan/test/stub -o /tmp/ts firmware/tf_scan/test/test_scan.cpp && /tmp/ts
#include "../tf_scan.ino"

int bad = 0;
#define check(x) do { if (!(x)) { bad++; printf("FAILED line %d: %s\n", __LINE__, #x); } } while (0)
void send(int d, int s, int wrong = 0) { uint8_t f[9] = {0x59, 0x59, uint8_t(d), uint8_t(d >> 8), uint8_t(s), uint8_t(s >> 8), 0, 9, 0}; for (int i = 0; i < 8; i++) f[8] += f[i]; f[8] += wrong; for (uint8_t b : f) Serial1.in.push_back(b); }
void type(const char *s) { for (; *s; s++) Serial.in.push_back(*s); }
double pulse() { return board.duty * 20000.0 / 16384; }

int main() {
  setup();
  type("t800\n"); loop(); Serial.out = "";
  double lo = 9999, hi = 0;
  for (board.ms = 10; board.ms < 1600; board.ms++) { loop(); lo = fmin(lo, pulse()); hi = fmax(hi, pulse()); }
  check(fabs(lo - (1500 - 333)) < 3 && fabs(hi - (1500 + 333)) < 3);                          // 30 degrees to each side
  board.ms = 1860; Serial1.in = {0x59, 7, 1}; send(55, 1830, 1); send(55, 1830); loop();       // rubbish, a damaged one, a good one
  check(Serial.out == "L,1860,30.0,55,1830\n");                                              // a quarter of the way to and fro, 60 ms ago
  Serial.out = ""; type("d0\na0\nt50\nx9\n"); loop();
  check(Serial.out.find("a=0,t=300,d=0") != std::string::npos && flash["t"] == 300 && flash.count("x") == 0);
  board.ms += 77; loop(); check(fabs(pulse() - 1500) < 2);                                     // stands still in the middle
  v[2] = 30; setup(); check(v[2] == 0);                                                        // kept
  type("k-111\na30\nt800\n"); loop(); board.ms = 8000 + 200; loop(); check(fabs(pulse() - (1500 - 333)) < 3);      // a servo that turns the other way
  auto logger = [](const char *s) { for (; *s; s++) Serial0.in.push_back(*s); };                // its lines go on whole, between the distances
  Serial.out = ""; logger("40000,38,12.000,2.000,24."); send(55, 1830); loop(); logger("00,0.2587,21.56,1.500,100A\r\n\r\n12\x01" "3,4\n"); loop();
  check(Serial.out.substr(0, 2) == "L," && Serial.out.find("1830\n40000,38,12.000,2.000,24.00,0.2587,21.56,1.500,100A\n") != std::string::npos);
  Serial.out = ""; logger((std::string(250, '7') + "\n40200,38,12.000,2.000,24.00,0.2587,21.56,1.500,100A\n").c_str()); loop();
  check(Serial.out.size() < 200 && Serial.out.find("\n40200,") != std::string::npos);        // rubbish without an end does not run over
  puts(bad ? "scan: FAILED" : "scan: ok");
  return bad != 0;
}
