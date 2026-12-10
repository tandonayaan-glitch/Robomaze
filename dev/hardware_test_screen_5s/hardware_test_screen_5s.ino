// =============================================================================
//  hardware_test_screen.ino - tests the ultrasonics, MPU and APDS-9960 and shows
//  everything that goes to the Serial Monitor on the 1.3" 128x64 OLED as well.
//
//  Needs the "U8g2" library (Arduino Library Manager).
//  Wiring (same as dev/sensor_config.h):
//    OLED  SDA 21, SCL 22, VCC 5V (VIN), GND        address 0x3C, SH1106
//    MPU   SDA 21, SCL 22, VCC 3V3, GND             address 0x68
//    APDS  SDA 21, SCL 22, VIN 3V3, GND             address 0x39
//    Ultrasonic FRONT  TRIG 18, ECHO 23
//    Ultrasonic LEFT   TRIG 5,  ECHO 15
//    Ultrasonic RIGHT  TRIG 19, ECHO 35
//
//  Steps: I2C scan, MPU identity + gyro, APDS identity, ultrasonic check,
//  then a live loop that repeats all readings every 0.5 s.
//  Motors are not touched by this sketch.
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <stdio.h>
#include <string.h>

// ----------------------------- pins and addresses ----------------------------
static const uint8_t I2C_SDA = 21, I2C_SCL = 22;
static const uint8_t OLED_ADDR = 0x3C, MPU_ADDR = 0x68, APDS_ADDR = 0x39;

struct Sonar { const char* name; uint8_t trig, echo; };
static const Sonar SONARS[3] = { { "FRONT", 18, 23 }, { "LEFT", 5, 15 }, { "RIGHT", 19, 35 } };

// ----------------------------- screen ----------------------------------------
// 1.3" 128x64 SH1106. U8g2 handles the SH1106 column offset.
static U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
static const uint8_t SCREEN_LINES = 6;      // 6 rows of 10 px with the 6x10 font
static const uint8_t LINE_CHARS = 21;       // 128 px / 6 px per character
static char screenBuf[SCREEN_LINES][LINE_CHARS + 1];
static uint8_t screenCount = 0;
static bool screenOk = false;

static void drawScreen() {
  if (!screenOk) return;
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  for (uint8_t i = 0; i < screenCount; i++) u8g2.drawStr(0, 9 + i * 10, screenBuf[i]);
  u8g2.sendBuffer();
}

// Adds one line to the screen (long lines wrap) and redraws.
static void screenAdd(const char* text) {
  size_t len = strlen(text);
  if (len == 0) { // blank line: keep an empty row
    if (screenCount < SCREEN_LINES) screenCount++;
    else { memmove(screenBuf[0], screenBuf[1], sizeof screenBuf[0] * (SCREEN_LINES - 1)); }
    screenBuf[screenCount - 1][0] = 0;
    drawScreen();
    return;
  }
  for (size_t pos = 0; pos < len; pos += LINE_CHARS) {
    if (screenCount < SCREEN_LINES) screenCount++;
    else memmove(screenBuf[0], screenBuf[1], sizeof screenBuf[0] * (SCREEN_LINES - 1));
    size_t n = len - pos < LINE_CHARS ? len - pos : LINE_CHARS;
    memcpy(screenBuf[screenCount - 1], text + pos, n);
    screenBuf[screenCount - 1][n] = 0;
  }
  drawScreen();
}

// Everything the test prints goes through here: Serial Monitor AND the screen.
static void say(const char* text) {
  Serial.println(text);
  screenAdd(text);
}

static int failures = 0;
static void check(bool ok, const char* what) {
  char b[LINE_CHARS * 3 + 1];
  snprintf(b, sizeof b, "%s %s", ok ? "PASS" : "FAIL", what);
  say(b);
  if (!ok) failures++;
}

// ----------------------------- I2C helpers -----------------------------------
static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}
static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}
static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

// ----------------------------- angle and colour ------------------------------
static float gyroBias = 0;        // gyro Z offset measured while still (set in testMPU)
static float yawDeg = 0;          // integrated gyro Z since boot (drifts slowly)

// Starts the APDS-9960 colour engine (power on, colour enable, integration time, gain x4).
static void apdsStart() {
  i2cWrite(APDS_ADDR, 0x80, 0x01); delay(10);     // ENABLE: power on
  i2cWrite(APDS_ADDR, 0x80, 0x03);                // ENABLE: power on + colour/ALS enable
  i2cWrite(APDS_ADDR, 0x81, 0xDB);                // ATIME: about 100 ms integration
  i2cWrite(APDS_ADDR, 0x8F, 0x01);                // CONTROL: gain x4
}
// Raw colour counts: clear, red, green, blue (16-bit each).
static bool apdsColour(uint16_t& c, uint16_t& r, uint16_t& g, uint16_t& b) {
  uint8_t d[8];
  if (!i2cRead(APDS_ADDR, 0x94, d, 8)) return false;
  c = d[0] | (d[1] << 8); r = d[2] | (d[3] << 8); g = d[4] | (d[5] << 8); b = d[6] | (d[7] << 8);
  return true;
}
// Pitch and roll in degrees from the accelerometer (absolute, but noisy while moving).
static bool mpuTilt(float& pitch, float& roll) {
  uint8_t a[6];
  if (!i2cRead(MPU_ADDR, 0x3B, a, 6)) return false;
  float ax = (int16_t)((a[0] << 8) | a[1]) / 16384.0f;
  float ay = (int16_t)((a[2] << 8) | a[3]) / 16384.0f;
  float az = (int16_t)((a[4] << 8) | a[5]) / 16384.0f;
  pitch = atan2f(ax, sqrtf(ay * ay + az * az)) * 180.0f / 3.14159265f;
  roll  = atan2f(ay, az) * 180.0f / 3.14159265f;
  return true;
}

// Names a colour from the raw counts. Rough rules: judge by which channel dominates.
// The DARK level and the shares are guesses; tune them with real coloured objects.
static const char* colourName(uint16_t c, uint16_t r, uint16_t g, uint16_t b) {
  uint32_t sum = (uint32_t)r + g + b;
  if (c < 40 || sum < 120) return "DARK";
  uint32_t pr = r * 100 / sum, pg = g * 100 / sum, pb = b * 100 / sum;
  uint32_t mx = pr > pg ? pr : pg; if (pb > mx) mx = pb;
  if (mx < 40)                   return "WHITE/GREY";
  if (pr >= 40 && pg >= 40 && pb < 25) return "YELLOW";
  if (pg >= 40 && pb >= 40 && pr < 25) return "CYAN";
  if (pr >= 40 && pb >= 40 && pg < 25) return "MAGENTA";
  if (mx == pr) return "RED";
  if (mx == pg) return "GREEN";
  return "BLUE";
}

// ----------------------------- tests -----------------------------------------
static void testI2C() {
  say("== I2C bus (SDA 21, SCL 22) ==");
  check(i2cPresent(OLED_ADDR), "OLED answers at 0x3C");
  check(i2cPresent(MPU_ADDR),  "MPU answers at 0x68");
  check(i2cPresent(APDS_ADDR), "APDS-9960 answers at 0x39");
}

static bool mpuReady = false;
static void testMPU() {
  say("== MPU6050 gyro ==");
  uint8_t who = 0;
  if (!i2cRead(MPU_ADDR, 0x75, &who, 1)) { check(false, "WHO_AM_I readable"); return; }
  char b[LINE_CHARS * 3 + 1];
  snprintf(b, sizeof b, "WHO_AM_I = 0x%02X", (unsigned)who);
  say(b);
  check(who == 0x68 || who == 0x70 || who == 0x71, "known MPU chip (68/70/71)");
  bool woke = i2cWrite(MPU_ADDR, 0x6B, 0x00) && i2cWrite(MPU_ADDR, 0x1B, 0x00);   // wake, +/-250 dps
  check(woke, "wake and configure gyro");
  delay(100);
  long sum = 0; int n = 0;
  for (int i = 0; i < 50; i++) {
    uint8_t g[2];
    if (i2cRead(MPU_ADDR, 0x47, g, 2)) { sum += (int16_t)((g[0] << 8) | g[1]); n++; }
    delay(10);
  }
  float dps = n ? (sum / (float)n) / 131.0f : 0;
  gyroBias = dps;
  snprintf(b, sizeof b, "gyro Z still = %.2f dps (%d/50 reads)", (double)dps, n);
  say(b);
  check(n == 50 && fabsf(dps) < 5.0f, "gyro reads, near 0 while still");
  mpuReady = woke;
}

static void testAPDS() {
  say("== APDS-9960 ==");
  uint8_t id = 0;
  if (!i2cRead(APDS_ADDR, 0x92, &id, 1)) { check(false, "ID register readable"); return; }
  char b[LINE_CHARS * 3 + 1];
  snprintf(b, sizeof b, "ID = 0x%02X", (unsigned)id);
  say(b);
  check(id == 0xAB, "ID is 0xAB");
}

// Reads one ultrasonic: returns cm, or -1 if no echo.
static float readSonarCm(const Sonar& s) {
  digitalWrite(s.trig, LOW); delayMicroseconds(3);
  digitalWrite(s.trig, HIGH); delayMicroseconds(10);
  digitalWrite(s.trig, LOW);
  unsigned long us = pulseIn(s.echo, HIGH, 30000UL);   // 30 ms, about 5 m
  if (us == 0) return -1;
  return us / 58.0f;                                    // HC-SR04: cm = us / 58
}

static void testSonars() {
  say("== Ultrasonics (hold something 10-40 cm away) ==");
  for (uint8_t k = 0; k < 3; k++) {
    pinMode(SONARS[k].trig, OUTPUT); pinMode(SONARS[k].echo, INPUT);
    int good = 0; float last = -1;
    for (int i = 0; i < 5; i++) {
      last = readSonarCm(SONARS[k]);
      if (last >= 2.0f && last <= 400.0f) good++;
      delay(60);
    }
    char b[LINE_CHARS * 3 + 1];
    snprintf(b, sizeof b, "%s last %.1f cm valid %d/5", SONARS[k].name, (double)last, good);
    say(b);
    snprintf(b, sizeof b, "%s returns distances", SONARS[k].name);
    check(good >= 4, b);
  }
}

// ----------------------------- setup / loop ----------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(I2C_SDA, I2C_SCL);
  u8g2.setI2CAddress((uint8_t)(OLED_ADDR << 1));       // U8g2 takes the 8-bit address (0x78)
  u8g2.begin();
  screenOk = i2cPresent(OLED_ADDR);
  say("##### ROBOMAZE SENSOR TEST #####");
  testI2C();
  testMPU();
  testAPDS();
  apdsStart();
  testSonars();
  char b[LINE_CHARS * 3 + 1];
  snprintf(b, sizeof b, "RESULT: %d check(s) failed", failures);
  say(b);
  say("Live data every 0.5 s:");
}

// Live view: a fixed six-row dashboard. Values are checked every 0.5 s and the screen is redrawn only when one changes.
static void drawDashboard(const char* rows[6]) {
  if (!screenOk) return;
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  for (uint8_t i = 0; i < 6; i++) u8g2.drawStr(0, 9 + i * 10, rows[i]);
  u8g2.sendBuffer();
}

void loop() {
  static unsigned long lastSerial = 0;
  static char rowText[6][LINE_CHARS + 1];      // what the dashboard shows now
  static char lastRows[6][LINE_CHARS + 1];     // what was last drawn
  static bool drawnOnce = false;
  if (millis() - lastSerial < 500) return;     // check every 0.5 s
  lastSerial = millis();
  char b[LINE_CHARS * 3 + 1];
  // ultrasonics
  for (uint8_t k = 0; k < 3; k++) {
    float cm = readSonarCm(SONARS[k]);
    if (cm < 0) snprintf(b, sizeof b, "%-5s   no echo", SONARS[k].name);
    else        snprintf(b, sizeof b, "%-5s %6.1f cm", SONARS[k].name, (double)cm);
    Serial.println(b);
    snprintf(rowText[k], LINE_CHARS + 1, "%s", b);
  }
  // MPU: tilt angles and yaw (yaw = integrated gyro Z, starts at 0 at boot)
  static unsigned long prevMs = 0;
  float dt = prevMs ? (millis() - prevMs) / 1000.0f : 0; prevMs = millis();
  uint8_t g[2];
  float pitch = 0, roll = 0;
  if (i2cRead(MPU_ADDR, 0x47, g, 2) && mpuTilt(pitch, roll)) {
    float dps = (int16_t)((g[0] << 8) | g[1]) / 131.0f - gyroBias;
    yawDeg += dps * dt;
    snprintf(b, sizeof b, "MPU angle pitch %6.1f roll %6.1f yaw %6.1f", (double)pitch, (double)roll, (double)yawDeg);
    snprintf(rowText[3], LINE_CHARS + 1, "P%5.1f R%5.1f Y%5.1f", (double)pitch, (double)roll, (double)yawDeg);
  } else {
    snprintf(b, sizeof b, "MPU NOT DETECTED");
    snprintf(rowText[3], LINE_CHARS + 1, "MPU NOT DETECTED");
  }
  Serial.println(b);
  // APDS: colour name when the chip answers with ID 0xAB; otherwise NOT DETECTED
  uint8_t id = 0;
  uint16_t c, r, gg, bb;
  bool idRead = i2cRead(APDS_ADDR, 0x92, &id, 1);
  if (idRead && id == 0xAB && apdsColour(c, r, gg, bb)) {
    const char* name = colourName(c, r, gg, bb);
    snprintf(b, sizeof b, "APDS colour %s  R %u G %u B %u clear %u", name, (unsigned)r, (unsigned)gg, (unsigned)bb, (unsigned)c);
    snprintf(rowText[4], LINE_CHARS + 1, "APDS: %s", name);
    snprintf(rowText[5], LINE_CHARS + 1, "R%5u G%5u B%5u", (unsigned)r, (unsigned)gg, (unsigned)bb);
  } else {
    if (idRead) snprintf(b, sizeof b, "APDS NOT DETECTED (ID 0x%02X, expected 0xAB)", (unsigned)id);
    else        snprintf(b, sizeof b, "APDS NOT DETECTED (no answer)");
    snprintf(rowText[4], LINE_CHARS + 1, "APDS NOT DETECTED");
    snprintf(rowText[5], LINE_CHARS + 1, idRead ? "wrong chip at 0x39" : "check wiring / power");
  }
  Serial.println(b);
  // screen: redraw only when something on it changed
  if (!drawnOnce || memcmp(rowText, lastRows, sizeof rowText) != 0) {
    memcpy(lastRows, rowText, sizeof rowText);
    drawnOnce = true;
    const char* rows[6] = { rowText[0], rowText[1], rowText[2], rowText[3], rowText[4], rowText[5] };
    drawDashboard(rows);
  }
}
