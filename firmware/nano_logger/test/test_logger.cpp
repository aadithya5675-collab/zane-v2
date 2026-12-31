// The data logger on a PC: g++ -Wall -I firmware/nano_logger/test/stub -o /tmp/nl firmware/nano_logger/test/test_logger.cpp && /tmp/nl
#include "../nano_logger.ino"

int bad = 0;
#define check(x) do { if (!(x)) { bad++; printf("FAILED line %d: %s\n", __LINE__, #x); } } while (0)
void run(long ms) { for (; ms > 0; ms -= 5) { loop(); board.ms += 5; } }
void type(const char *s) { for (; *s; s++) Serial.in.push_back(*s); }
void restart() { csvMode = true; inaOk = false; busVolts = 0; Serial.out = ""; setup(); }      // all but the .noinit part begins anew
std::string last() { size_t e = Serial.out.rfind('\n'), a = Serial.out.rfind('\n', e - 1); return Serial.out.substr(a + 1, e - a - 1); }
int lines(const char *with) { int n = 0; for (size_t i = 0; (i = Serial.out.find(with, i)) != std::string::npos; i++) n++; return n; }

int main() {
  energyWh = 123.0f; chargeMah = 7.0f; runTimeMs = 99; totalsCheck = 5;                       // the RAM after switching on: anything
  board.volts = 12.0 * 13.18 / 12.50; board.mv = 1.5;                                         // this sensor reads 5 % high
  setup();
  check(energyWh == 0.0f && chargeMah == 0.0f && runTimeMs == 0);
  check(csvMode); type("c"); run(1000); type("r"); run(36000);                                                // 100 A / 75 mV: 2 A, 24 W, 0.24 Wh in 36 s
  check(fabsf(busVolts - 12.0f) < 0.002f && fabsf(currentAmps - 2.0f) < 0.001f && fabsf(energyWh - 0.24f) < 0.002f && fabsf(chargeMah - 20.0f) < 0.2f);
  check(last().find("V=12.000 V | I=2.000 A | P=24.00 W") != std::string::npos && board.screen.find("12.00V 2.00A") != std::string::npos);
  type("c"); run(1000); Serial.out = ""; run(2000);
  check(lines("\n") == 10 && last().find(",12.000,2.000,24.00,") != std::string::npos && last().find(",1.500,100A") != std::string::npos);        // five a second for the Pi
  printf("%s\n", last().c_str());                                                             // as in packages/zane_drive/test/test_battery.py
  float wh = energyWh; unsigned long s = runTimeMs;
  restart();                                                                                  // the Pi opens the port
  check(energyWh == wh && runTimeMs == s && csvMode);
  run(1200); check(lines(",100A") >= 4); type("c"); run(1200); check(lines("T=00:00:") >= 2 && currentAmps > 1.99f && energyWh > wh);
  board.ina = false; run(500); check(inaOk && fabsf(busVolts - 12.0f) < 0.002f);              // no answer for a moment: not 77.7 V
  run(3000); check(!inaOk && board.screen.find("NOT FOUND") != std::string::npos);
  board.ina = true; run(3000); check(inaOk && energyWh > wh);
  board.button = true; run(1500); board.button = false; run(100); check(energyWh < 0.01f);                        // held: totals 0
  board.mv = 81.9175; run(500); check(fabsf(currentAmps - 109.22f) < 0.01f);    // the most it can read
  chargeMah += 1.0f; restart(); check(energyWh == 0.0f && chargeMah == 0.0f);                   // power off and on: the RAM no longer fits its check
  puts(bad ? "logger: FAILED" : "logger: ok");
  return bad != 0;
}
