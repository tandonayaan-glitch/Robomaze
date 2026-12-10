// =============================================================================
//  hardware_test.ino - checks every part of the Robomaze Rescue Bot wiring, one by one.
//  Standalone: does NOT use the navigation code. Pins match dev/sensor_config.h.
//
//  Order of checks (printed to Serial Monitor at 115200):
//    1. I2C scan: MPU (0x68) and APDS-9960 (0x39) answer on the bus
//    2. MPU identity (WHO_AM_I) and gyro reading while still
//    3. APDS-9960 identity (ID register = 0xAB)
//    4. Ultrasonics: each HC-SR04 returns a sane distance
//    5. Motors: each side and each channel, forward then reverse
//    then: live distance readout every 0.5 s
//
//  !!! MOTOR TEST: LIFT THE ROBOT SO THE WHEELS ARE OFF THE GROUND FIRST !!!
//  Send 'x' over Serial at any time to stop all motors and end the motor test.
// =============================================================================
#include <Arduino.h>
#include <Wire.h>

// ----------------------------- pins (same as dev/sensor_config.h) ------------
struct ChannelPins { uint8_t in1, in2; };                  // L298N channel: IN1/IN2 (no ENA/ENB = full speed)
static const ChannelPins LEFT_CH[2]  = { { 26, 32 }, { 33, 25 } };   // left L298N: channel A, channel B
static const ChannelPins RIGHT_CH[2] = { { 13, 12 }, { 14, 27 } };   // right L298N: channel A, channel B

struct Sonar { const char* name; uint8_t trig, echo; };
static const Sonar SONARS[3] = { { "FRONT", 18, 23 }, { "LEFT", 5, 15 }, { "RIGHT", 19, 35 } };

static const uint8_t MPU_ADDR  = 0x68;
static const uint8_t APDS_ADDR = 0x39;

static int failures = 0;
static void report(bool ok, const char* what) {
  Serial.print(ok ? F("  [PASS] ") : F("  [FAIL] "));
  Serial.println(what);
  if (!ok) failures++;
}

// ----------------------------- I2C helpers -----------------------------------
static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}
static bool i2cReadReg(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}
static bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

// ----------------------------- 1-3: I2C ---------------------------------------
static void testI2C() {
  Serial.println(F("\n== 1. I2C bus (SDA 21, SCL 22) =="));
  report(i2cPresent(MPU_ADDR),  "MPU answers at 0x68");
  report(i2cPresent(APDS_ADDR), "APDS-9960 answers at 0x39");
}

static void testMPU() {
  Serial.println(F("\n== 2. MPU gyro =="));
  uint8_t who = 0;
  if (!i2cReadReg(MPU_ADDR, 0x75, &who, 1)) { report(false, "WHO_AM_I readable"); return; }
  Serial.print(F("  WHO_AM_I = 0x")); Serial.println((int)who, HEX);
  // 0x68 = MPU-6050, 0x70 = MPU-6500, 0x71 = MPU-9250. The code uses the 6050 register map, which all share.
  report(who == 0x68 || who == 0x70 || who == 0x71, "WHO_AM_I is a known MPU chip (68 / 70 / 71)");
  // Wake up, set gyro to +/-250 dps (131 LSB per dps), then read Z while the robot is still.
  report(i2cWriteReg(MPU_ADDR, 0x6B, 0x00) && i2cWriteReg(MPU_ADDR, 0x1B, 0x00), "wake and configure gyro");
  delay(100);
  long sum = 0; int n = 0;
  for (int i = 0; i < 50; i++) {
    uint8_t b[2];
    if (i2cReadReg(MPU_ADDR, 0x47, b, 2)) { sum += (int16_t)((b[0] << 8) | b[1]); n++; }
    delay(10);
  }
  float dps = n ? (sum / (float)n) / 131.0f : 0;
  Serial.print(F("  gyro Z average while still = ")); Serial.print(dps, 2); Serial.println(F(" dps"));
  report(n == 50 && fabsf(dps) < 5.0f, "gyro reads and is near 0 dps while still (|value| < 5)");
}

static void testAPDS() {
  Serial.println(F("\n== 3. APDS-9960 colour sensor =="));
  uint8_t id = 0;
  if (!i2cReadReg(APDS_ADDR, 0x92, &id, 1)) { report(false, "ID register readable"); return; }
  Serial.print(F("  ID = 0x")); Serial.println((int)id, HEX);
  report(id == 0xAB, "ID is 0xAB (APDS-9960)");
}

// ----------------------------- 4: ultrasonics ---------------------------------
static float readSonarCm(const Sonar& s) {
  digitalWrite(s.trig, LOW); delayMicroseconds(3);
  digitalWrite(s.trig, HIGH); delayMicroseconds(10);
  digitalWrite(s.trig, LOW);
  unsigned long us = pulseIn(s.echo, HIGH, 30000UL);     // 30 ms = about 5 m, longer than we need
  if (us == 0) return -1;                                 // no echo
  return us / 58.0f;                                      // HC-SR04: cm = us / 58
}
static void testSonars() {
  Serial.println(F("\n== 4. Ultrasonics (hold an object 10-40 cm in front of each in turn) =="));
  for (uint8_t k = 0; k < 3; k++) {
    pinMode(SONARS[k].trig, OUTPUT); pinMode(SONARS[k].echo, INPUT);
    int good = 0; float last = -1;
    for (int i = 0; i < 5; i++) {
      float cm = readSonarCm(SONARS[k]); last = cm;
      if (cm >= 2.0f && cm <= 400.0f) good++;
      delay(60);
    }
    Serial.print(F("  ")); Serial.print(SONARS[k].name);
    Serial.print(F(": last reading ")); Serial.print(last, 1); Serial.print(F(" cm, valid ")); Serial.print(good); Serial.println(F("/5"));
    report(good >= 4, "sensor returns valid distances");
  }
}

// ----------------------------- 5: motors --------------------------------------
static bool stopRequested() {
  while (Serial.available() > 0) if (Serial.read() == 'x') return true;
  return false;
}
static void driveChannel(const ChannelPins& c, int dir) {       // dir: +1 forward, -1 reverse, 0 stop
  digitalWrite(c.in1, dir > 0 ? HIGH : LOW);
  digitalWrite(c.in2, dir < 0 ? HIGH : LOW);
}
static void driveAll(int dir) {                                 // all four channels, for quick tests
  for (uint8_t i = 0; i < 2; i++) { driveChannel(LEFT_CH[i], dir); driveChannel(RIGHT_CH[i], dir); }
}
static void stopAll() { driveAll(0); }

// Runs one channel (or side) forward then reverse for 1 s each, returns false if the user stopped it.
static bool runStep(const char* label, const ChannelPins* chans, uint8_t count) {
  for (int dir = 1; dir >= -1; dir -= 2) {
    Serial.print(F("  ")); Serial.print(label); Serial.print(dir > 0 ? F(" FORWARD") : F(" REVERSE"));
    Serial.println(F(" for 1 s"));
    for (uint8_t i = 0; i < count; i++) driveChannel(chans[i], dir);
    unsigned long t0 = millis();
    while (millis() - t0 < 1000) { if (stopRequested()) { stopAll(); return false; } delay(20); }
    for (uint8_t i = 0; i < count; i++) driveChannel(chans[i], 0);
    delay(500);
  }
  return true;
}

static void testMotors() {
  Serial.println(F("\n== 5. Motors (WHEELS MUST BE OFF THE GROUND) =="));
  Serial.println(F("  Starting in 5 seconds. Send 'x' to abort at any time."));
  unsigned long t0 = millis();
  while (millis() - t0 < 5000) { if (stopRequested()) { stopAll(); Serial.println(F("  motor test aborted")); return; } delay(20); }
  // Each motor on its own first, so you can see which wheel is wired to which channel.
  bool ok = true;
  Serial.println(F("  -- one channel at a time --"));
  ok = runStep("LEFT channel A (IN1/IN2, pins 26/32)", &LEFT_CH[0], 1) && ok;
  if (ok) ok = runStep("LEFT channel B (IN3/IN4, pins 33/25)", &LEFT_CH[1], 1);
  if (ok) ok = runStep("RIGHT channel A (IN1/IN2, pins 13/12)", &RIGHT_CH[0], 1);
  if (ok) ok = runStep("RIGHT channel B (IN3/IN4, pins 14/27)", &RIGHT_CH[1], 1);
  // Then each side as a pair, which is how the robot drives.
  Serial.println(F("  -- whole sides, as used when driving --"));
  if (ok) ok = runStep("LEFT side", LEFT_CH, 2);
  if (ok) ok = runStep("RIGHT side", RIGHT_CH, 2);
  stopAll();
  Serial.println(ok ? F("  motor test finished: check each wheel turned the way you expect") : F("  motor test stopped early"));
  Serial.println(F("  Check by eye: LEFT FORWARD should turn left wheels forward; RIGHT FORWARD the right ones."));
  Serial.println(F("  If a wheel is backwards, swap its two motor wires (or set LEFT/RIGHT_MOTOR_REVERSED)."));
  report(ok, "motor test ran to completion (direction must be checked by eye)");
}

// ----------------------------- setup / loop -----------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  for (uint8_t i = 0; i < 2; i++) {
    pinMode(LEFT_CH[i].in1, OUTPUT); pinMode(LEFT_CH[i].in2, OUTPUT);
    pinMode(RIGHT_CH[i].in1, OUTPUT); pinMode(RIGHT_CH[i].in2, OUTPUT);
  }
  stopAll();
  Wire.begin(21, 22);                                    // SDA 21, SCL 22
  Serial.println(F("\n##### ROBOMAZE HARDWARE TEST #####"));
  testI2C();
  testMPU();
  testAPDS();
  testSonars();
  testMotors();
  Serial.println(failures == 0 ? F("\nALL AUTOMATIC CHECKS PASSED") : F("\nSOME CHECKS FAILED - see above"));
  Serial.println(F("Live distances follow (Ctrl+C in your head: just close the monitor)."));
}

void loop() {
  static unsigned long last = 0;
  if (millis() - last < 500) return;
  last = millis();
  for (uint8_t k = 0; k < 3; k++) {
    Serial.print(SONARS[k].name); Serial.print(F(" ")); Serial.print(readSonarCm(SONARS[k]), 1); Serial.print(F("  "));
  }
  Serial.println();
}
