// Data logger of the rover: Arduino Nano + INA226 + OLED, read by the Pi (packages/zane_drive/zane_drive/battery.py) through the XIAO of the TF-Luna:
// TX (D1) -> 1 k -> XIAO D10, 2 k from there to GND, GND -> GND (operator 2026-12-31). Straight over USB works too, when no XIAO is there.
// Wiring: docs/STM32_WIRING.md, "Data logger". Arduino IDE: board Nano, library U8g2.
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

// 128x64 I2C OLED at address 0x3C (SDA=A4, SCL=A5)
// If the screen looks shifted/garbled, comment SSD1306 and uncomment SH1106:
U8G2_SSD1306_128X64_NONAME_1_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
// U8G2_SH1106_128X64_NONAME_1_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

const uint8_t OLED_I2C_ADDR = 0x3C;

// The shunt in the battery line: 100 A / 75 mV (operator, 2026-12-31). The small resistor on the INA226 board (R100 or R010) has to be off, or the current reads too low.
const float SHUNT_OHMS = 0.075f / 100.0f;
const char *SHUNT_NAME = SHUNT_OHMS > 0.05f ? "R100" : SHUNT_OHMS > 0.005f ? "R010" : SHUNT_OHMS > 0.001f ? "R002" : "100A";   // the Pi accepts only these

// Bus voltage calibration = multimeter reading / uncorrected sensor reading.
// Measured 2026-12-25 at INA226 VBUS-GND: meter 12.50 V, sensor 13.18 V
// (OLED showed 11.94 V with the earlier 12.5/13.8 factor). Use 1.0f for no correction.
const float VBUS_CAL = 12.50f / 13.18f;

// Optional button D2 -> GND: hold (>1s) resets energy & timer
const uint8_t BTN_RESET = 2;

uint8_t  inaAddr   = 0;
uint16_t mfgId     = 0;
uint16_t dieId     = 0;
bool     inaOk     = false;
bool     oledFound = false;
bool     csvMode   = true;       // what the Pi reads; key c: lines for people

// Live electrical & energy telemetry
float busVolts    = 0.0f;
float shuntMv     = 0.0f;
float currentAmps = 0.0f;
float powerWatts  = 0.0f;

// Totals and run timer. A restart leaves them as they are: the Pi restarts the Nano every time it opens the USB port.
// They begin at 0 when the power was off, with key r, or with the button held.
#define KEPT __attribute__((section(".noinit")))
float energyWh          KEPT;
float chargeMah         KEPT;
unsigned long runTimeMs KEPT;
uint32_t totalsCheck    KEPT;

// Sampling timestamps
unsigned long lastSampleMs = 0;
unsigned long lastOledMs   = 0;
unsigned long lastLogMs    = 0;
unsigned long btnDownMs    = 0;
bool          btnHandled   = false;
uint8_t       badReads     = 0;

uint16_t readReg16U(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFFFF;
  if (Wire.requestFrom(addr, (uint8_t)2) != 2) return 0xFFFF;
  return ((uint16_t)Wire.read() << 8) | Wire.read();
}

int16_t readReg16S(uint8_t addr, uint8_t reg) {
  return (int16_t)readReg16U(addr, reg);
}

bool writeReg16(uint8_t addr, uint8_t reg, uint16_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

void fmtFloat(float val, int8_t width, uint8_t prec, char *out, uint8_t outSz) {
  char tmp[16];
  dtostrf(val, width, prec, tmp);
  strncpy(out, tmp, outSz - 1);
  out[outSz - 1] = '\0';
}

void fmtDuration(unsigned long ms, char *out, uint8_t outSz) {
  unsigned long totalSec = ms / 1000UL;
  unsigned long hrs  = totalSec / 3600UL;
  unsigned long mins = (totalSec % 3600UL) / 60UL;
  unsigned long secs = totalSec % 60UL;
  snprintf(out, outSz, "%02lu:%02lu:%02lu", hrs, mins, secs);
}

uint32_t checkOfTotals() {
  uint32_t e, q;
  memcpy(&e, &energyWh, 4);
  memcpy(&q, &chargeMah, 4);
  return e ^ (q << 1 | q >> 31) ^ runTimeMs ^ 0x5A4E4531UL;
}

void resetLogger() {
  energyWh  = 0.0f;
  chargeMah = 0.0f;
  runTimeMs = 0;
  totalsCheck = checkOfTotals();
  lastSampleMs = millis();
  Serial.println(F("# Logger reset (Energy=0, Time=00:00:00)"));
}

void scanBus() {
  oledFound = false;
  inaAddr   = 0;
  inaOk     = false;

  TWCR = 0;
  pinMode(A4, INPUT_PULLUP);
  pinMode(A5, INPUT_PULLUP);
  delayMicroseconds(50);
  if (digitalRead(A4) == LOW || digitalRead(A5) == LOW) {
    Serial.println(F("# ERROR: I2C STUCK_LOW on A4/A5!"));
    return;
  }

  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);   // else a disturbed bus stops the program for good

  Serial.println(F("\n--- I2C Bus Scan (A4=SDA, A5=SCL) ---"));
  for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("# Found 0x"));
      if (addr < 16) Serial.print('0');
      Serial.println(addr, HEX);
      if (addr == OLED_I2C_ADDR) oledFound = true;
      if (addr >= 0x40 && addr <= 0x4F && inaAddr == 0) inaAddr = addr;
    }
  }

  Serial.print(F("# OLED @0x3C: "));
  Serial.println(oledFound ? F("OK") : F("NOT FOUND"));

  if (inaAddr != 0) {
    mfgId = readReg16U(inaAddr, 0xFE);
    dieId = readReg16U(inaAddr, 0xFF);
    // AVG=64, VBUSCT=588us, VSHCT=1.1ms, Shunt+Bus continuous -> 0x46E7: a mean over 108 ms, read every 100 ms, so no
    // peak of the motors is missed (0x4527 saw 35 of every 100 ms)
    bool cfgOk = writeReg16(inaAddr, 0x00, 0x46E7);
    inaOk = cfgOk && (mfgId == 0x5449 || (dieId & 0xFFF0) == 0x2260);
    Serial.print(F("# INA226 @0x")); Serial.print(inaAddr, HEX);
    Serial.print(F(" | MFG=0x")); Serial.print(mfgId, HEX);
    Serial.print(F(" | DIE=0x")); Serial.print(dieId, HEX);
    Serial.println(inaOk ? F(" -> READY") : F(" -> ID MISMATCH"));
  } else {
    Serial.println(F("# INA226 NOT FOUND (0x40..0x4F)"));
  }
}

void sampleIna226() {
  unsigned long now = millis();
  unsigned long dtMs = now - lastSampleMs;
  lastSampleMs = now;
  if (!inaOk) return;

  int16_t  rawShunt = readReg16S(inaAddr, 0x01); // 2.5 uV / LSB
  uint16_t rawBus   = readReg16U(inaAddr, 0x02); // 1.25 mV / LSB
  if (rawBus == 0xFFFF) {                        // no answer (it would show 77.7 V): keep the last values, after 1 s look for it again
    if (++badReads >= 10) { badReads = 0; inaOk = false; }
    return;
  }
  badReads = 0;

  shuntMv  = rawShunt * 0.0025f;
  busVolts = rawBus * 0.00125f * VBUS_CAL;

  // Ignore idle ADC noise below 25 uV (33 mA on the 100 A shunt)
  float rawAmps = (shuntMv / 1000.0f) / SHUNT_OHMS;
  currentAmps = (fabsf(shuntMv) >= 0.025f) ? rawAmps : 0.0f;
  powerWatts  = busVolts * fabsf(currentAmps);

  // Count run time whenever supply or load current is present
  bool isActive = (busVolts >= 0.50f) || (fabsf(currentAmps) >= 0.005f);
  if (isActive && dtMs > 0 && dtMs < 5000) {
    runTimeMs += dtMs;
    float dtHours = (float)dtMs / 3600000.0f;
    energyWh  += powerWatts * dtHours;
    chargeMah += (fabsf(currentAmps) * 1000.0f) * dtHours;
    totalsCheck = checkOfTotals();
  }
}

void drawOled() {
  char line[32];
  char s1[12], s2[12];
  bool isActive = (busVolts >= 0.50f) || (fabsf(currentAmps) >= 0.005f);

  u8g2.firstPage();
  do {
    u8g2.setFont(u8g2_font_6x10_tr);
    if (!inaOk) {
      u8g2.drawStr(0, 9, "DATA LOGGER [ERR]");
      u8g2.drawHLine(0, 11, 128);
      u8g2.drawStr(0, 28, "INA226 NOT FOUND!");
      u8g2.drawStr(0, 42, "Check A4/A5 & GND");
      u8g2.drawStr(0, 56, "Scanning bus...");
      continue;
    }

    snprintf(line, sizeof(line), "LOGGER 0x%02X %s %s",
             inaAddr, SHUNT_NAME, isActive ? "RUN" : "IDLE");
    u8g2.drawStr(0, 9, line);
    u8g2.drawHLine(0, 11, 128);

    // Voltage (V) & Current (A)
    u8g2.setFont(u8g2_font_9x15B_tr);
    fmtFloat(busVolts,    4, 2, s1, sizeof(s1));
    fmtFloat(currentAmps, 4, 2, s2, sizeof(s2));
    snprintf(line, sizeof(line), "%sV %sA", s1, s2);
    u8g2.drawStr(0, 28, line);

    // Total Energy Consumed (Wh) + Power (W)
    u8g2.setFont(u8g2_font_6x10_tr);
    fmtFloat(energyWh,   4, 3, s1, sizeof(s1));
    fmtFloat(powerWatts, 4, 1, s2, sizeof(s2));
    snprintf(line, sizeof(line), "E:%sWh P:%sW", s1, s2);
    u8g2.drawStr(0, 44, line);

    // Charge (mAh)
    fmtFloat(chargeMah, 4, 1, s1, sizeof(s1));
    snprintf(line, sizeof(line), "Q:%smAh", s1);
    u8g2.drawStr(0, 59, line);
  } while (u8g2.nextPage());
}

void logSerial() {
  char tStr[12], vStr[10], iStr[10], pStr[10], eStr[12], qStr[12], shStr[10], line[96];
  fmtDuration(runTimeMs, tStr, sizeof(tStr));
  fmtFloat(busVolts,    4, 3, vStr,  sizeof(vStr));
  fmtFloat(currentAmps, 5, 3, iStr,  sizeof(iStr));
  fmtFloat(powerWatts,  4, 2, pStr,  sizeof(pStr));
  fmtFloat(energyWh,    5, 4, eStr,  sizeof(eStr));
  fmtFloat(chargeMah,   5, 2, qStr,  sizeof(qStr));
  fmtFloat(shuntMv,     5, 3, shStr, sizeof(shStr));

  if (csvMode) {
    snprintf(line, sizeof(line), "%lu,%lu,%s,%s,%s,%s,%s,%s,%s",
             millis(), runTimeMs / 1000UL, vStr, iStr, pStr, eStr, qStr, shStr, SHUNT_NAME);
  } else {
    snprintf(line, sizeof(line), "T=%s | V=%s V | I=%s A | P=%s W | E=%s Wh | %s mAh [%s]",
             tStr, vStr, iStr, pStr, eStr, qStr, SHUNT_NAME);
  }
  Serial.println(line);
}

void handleInputs() {
  unsigned long now = millis();
  if (digitalRead(BTN_RESET) == LOW) {
    if (btnDownMs == 0) {
      btnDownMs = now;
      btnHandled = false;
    } else if (!btnHandled && (now - btnDownMs >= 1000)) {
      resetLogger();
      btnHandled = true;
    }
  } else {
    btnDownMs = 0;
    btnHandled = false;
  }

  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') { resetLogger(); }
    else if (c == 'c' || c == 'C') {
      csvMode = !csvMode;
      if (csvMode) Serial.println(F("uptime_ms,run_s,voltage_V,current_A,power_W,energy_Wh,charge_mAh,vshunt_mV,shunt"));
    }
    else if (c == 's' || c == 'S') { scanBus(); }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  pinMode(BTN_RESET, INPUT_PULLUP);
  if (totalsCheck != checkOfTotals()) resetLogger();   // the power was off

  Serial.println(F("Nano INA226 + OLED Data Logger Starting..."));
  Serial.println(F("Keys: r=reset c=CSV s=rescan"));

  scanBus();
  u8g2.setI2CAddress(OLED_I2C_ADDR << 1);
  u8g2.begin();

  lastSampleMs = millis();
  drawOled();
}

void loop() {
  handleInputs();

  unsigned long now = millis();
  if (!inaOk) {
    if (now - lastLogMs >= 2000) {
      lastLogMs = now;
      scanBus();
      drawOled();
    }
    return;
  }

  if (now - lastSampleMs >= 100) {
    sampleIna226();
  }
  if (now - lastOledMs >= 200) {
    lastOledMs = now;
    drawOled();
  }
  if (now - lastLogMs >= (csvMode ? 200UL : 500UL)) {   // CSV is what the Pi reads
    lastLogMs = now;
    logSerial();
  }
}
