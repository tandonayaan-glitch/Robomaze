// =============================================================================
//  VERSION 1 - ORIGINAL maze solver (greedy reactive, ultrasonic only, timed turns)
//  GENERATED FILE (host_test/make_single.py) - one self-contained sketch, no other files needed.
//  Edit pins/thresholds in the "sensor_config" section below. Dummy pins: replace before use.
//  Serial Monitor (115200): x = emergency stop, r = restart after stop/error.
//  Contains only this algorithm, so nothing else can drive the motors.
// =============================================================================

// =============================================================================
//  section: sensor_config (declarations)
// =============================================================================
// =============================================================================
//  sensor_config.h  -  SHARED hardware + sensor configuration
//  Used by BOTH navigation algorithms (maze_original = V1, maze_smart = V2).
//
//  *** EVERY PIN BELOW IS A DUMMY PLACEHOLDER. Replace with the real wiring. ***
//  Nothing else in the project contains a pin number.
// =============================================================================
#include <Arduino.h>
#include <stdint.h>

// ----------------------------- BUILD SWITCHES --------------------------------
#ifndef SIMULATION_MODE
#define SIMULATION_MODE 1      // 1 = virtual maze + virtual sensors, no hardware touched
#endif
#ifndef REAR_SENSOR_INSTALLED
#define REAR_SENSOR_INSTALLED 0
#endif
#ifndef NAV_PREFER_LEFT
#define NAV_PREFER_LEFT 0      // 0 = right-hand preference (default), 1 = left-hand
#endif
#ifndef SERIAL_BAUD
#define SERIAL_BAUD 115200
#endif

// ----------------------------- BASIC TYPES -----------------------------------
enum Dir : uint8_t { DIR_FRONT = 0, DIR_LEFT = 1, DIR_RIGHT = 2, DIR_BACK = 3, DIR_COUNT = 4 };
enum WallState : uint8_t { WS_UNKNOWN = 0, WS_WALL = 1, WS_OPEN = 2 };

// ----------------------------- WIRING (Robomaze Rescue Bot) ------------------
// Motor drivers: two L298N boards. Each board has two channels: channel A = OUT1/OUT2 (IN1/IN2),
// channel B = OUT3/OUT4 (IN3/IN4). Each side's two motors sit on that board's two channels, so a side
// is driven as two channels with the same direction.
// en = PWM pin for the channel's ENA/ENB, or PIN_NONE if the enable jumper is fitted (full speed only).
// NOTE: the wiring list has NO ENA/ENB pins, so with PIN_NONE the robot cannot slow down: every motor
// runs at full speed or stops. Wire ENA/ENB to PWM-capable GPIOs and set `en` to get speed control.
static const uint8_t PIN_NONE = 255;
struct MotorChannelPins { uint8_t in1, in2, en; };
static const MotorChannelPins LEFT_MOTOR_CHANNELS[2]  = { { 26, 32, PIN_NONE }, { 33, 25, PIN_NONE } };  // L298N #1
static const MotorChannelPins RIGHT_MOTOR_CHANNELS[2] = { { 13, 12, PIN_NONE }, { 14, 27, PIN_NONE } };  // L298N #2

// Distance sensors: HC-SR04 trigger/echo. ECHO is 5 V and goes through a divider (1k / 2k) to the ESP32.
static const uint8_t PIN_FRONT_TRIG = 18;
static const uint8_t PIN_FRONT_ECHO = 23;   // via divider
static const uint8_t PIN_LEFT_TRIG  = 5;
static const uint8_t PIN_LEFT_ECHO  = 15;   // via divider
static const uint8_t PIN_RIGHT_TRIG = 19;   // right HC-SR04 TRIG
static const uint8_t PIN_RIGHT_ECHO = 35;   // via divider; GPIO 35 is input-only, fine for ECHO
static const uint8_t PIN_REAR_TRIG  = 255;  // NOT WIRED (REAR_SENSOR_INSTALLED is 0)
static const uint8_t PIN_REAR_ECHO  = 255;  // NOT WIRED

// Emergency stop button: NOT in the wiring list yet. Placeholder pin, active LOW with pull-up.
// Until a real button is wired, e-stop is only the serial 'x' command. Fit a hardware kill switch too.
static const uint8_t PIN_ESTOP_BUTTON = 2;  // PLACEHOLDER - set to the real pin (or leave unwired)

// I2C bus (ESP32 default Wire pins: SDA = GPIO 21, SCL = GPIO 22). Shared by the IMU and the colour sensor.
static const uint8_t I2C_SDA_PIN = 21;
static const uint8_t I2C_SCL_PIN = 22;
// APDS-9960 colour sensor address (not read by any code yet).
static const uint8_t APDS9960_I2C_ADDRESS = 0x39;

// MPU / IMU (used by V2 only). Wiring list says MPU-9200/6500; the code's register map is the
// MPU-6050 one (gyro/accel registers are compatible); WHO_AM_I is not checked. I2C address 0x68.
static const uint8_t IMU_I2C_ADDRESS   = 0x68;
static const int8_t  IMU_YAW_AXIS_SIGN = +1;    // +1 or -1: make "turning right (clockwise)" read positive
// (assumes the chip is mounted flat so its Z axis is vertical; change imu_mpu.cpp if not)

// ----------------------------- SENSOR TABLE ----------------------------------
struct SensorCfg {
  uint8_t trigPin, echoPin;
  bool    installed;
  float   wallCm;   // front/rear: "blocked" when <= wallCm.  sides: "wall" when <= wallCm
  float   openCm;   // sides only: "open" when >= openCm. Between wallCm and openCm = hysteresis band
  float   hystCm;   // front/rear only: blocked -> clear needs > wallCm + hystCm
};
// EXAMPLE VALUES - tune after real hardware is known.
static const SensorCfg SENSOR_CFG[DIR_COUNT] = {
  { PIN_FRONT_TRIG, PIN_FRONT_ECHO, true,  15.0f,  0.0f, 3.0f },   // FRONT
  { PIN_LEFT_TRIG,  PIN_LEFT_ECHO,  true,  12.0f, 22.0f, 0.0f },   // LEFT
  { PIN_RIGHT_TRIG, PIN_RIGHT_ECHO, true,  12.0f, 22.0f, 0.0f },   // RIGHT
  { PIN_REAR_TRIG,  PIN_REAR_ECHO,  (REAR_SENSOR_INSTALLED != 0), 15.0f, 0.0f, 3.0f }, // BACK
};

static const float FRONT_SLOW_CM          = 30.0f;  // start slowing down at this front distance

// Sensor filtering / validation
static const float   SENSOR_MIN_VALID_CM  = 2.0f;
static const float   SENSOR_MAX_VALID_CM  = 200.0f;
static const bool    ECHO_TIMEOUT_MEANS_OPEN = true; // no echo => treat as "very far" (200 cm)
static const uint32_t ULTRASONIC_TIMEOUT_US = 12000;  // ~2 m round trip
#define SAMPLE_WINDOW 5                               // median window per sensor
static const uint8_t MIN_VALID_SAMPLES    = 3;        // need >= this many valid samples in window
static const uint16_t SENSOR_INTERVAL_MS  = 30;       // pause between full sensor sweeps
static const uint16_t INTER_SENSOR_DELAY_MS = 5;      // pause between sensors (ultrasonic crosstalk)
static const uint16_t MOTOR_SETTLE_MS     = 150;      // wait after stopping before measuring/turning

// Motor / speed settings
static const float   BASE_SPEED_PCT       = 50.0f;
static const float   SLOW_SPEED_PCT       = 30.0f;
static const float   TURN_SPEED_PCT       = 45.0f;
static const int     PWM_MAX              = 255;
static const int     MOTOR_MIN_PWM        = 0;      // PWM needed to overcome stiction (calibrate)
static const bool    LEFT_MOTOR_REVERSED  = false;  // flip if the wheel runs backwards
static const bool    RIGHT_MOTOR_REVERSED = false;
static const float   LEFT_MOTOR_TRIM_PCT  = 0.0f;   // +/- percent to even out the two motors
static const float   RIGHT_MOTOR_TRIM_PCT = 0.0f;

// Calibration placeholders (MEASURE ON THE REAL ROBOT)
static const float   FULL_SPEED_CM_PER_S  = 40.0f;  // robot speed at 100% (open-loop estimate!)
static const uint16_t TURN_90_MS          = 450;    // V1 open-loop 90-degree pivot time at TURN_SPEED_PCT

// Wall centering (shared by both algorithms)
static const float   CENTER_TARGET_CM     = 10.0f;  // distance to keep from a single wall
static const float   CENTER_KP_PCT_PER_CM = 3.0f;
static const float   CENTER_MAX_PCT       = 15.0f;
static const float   CENTER_DEADBAND_CM   = 1.0f;

// Simulation geometry (only used in SIMULATION_MODE)
static const float   SIM_CELL_CM          = 20.0f;

// =============================================================================
//  section: data_log (declarations)
// =============================================================================
// data_log.h - persistent text log of everything the robot does.
//   ESP32 (Arduino core):  one text file on the on-board LittleFS flash, /robot_log.txt
//   PC build (HOST_BUILD): robot_log.txt in the current folder (for testing the logger itself)
//   other boards:          logging is off (no file system assumed)
//
// Each line:  <millis> <TAG> <text>
// Read it back over USB: send 'l' on the Serial Monitor (the robot must be stopped: send 'x' first).
// Erase it:              send 'K' (also only when stopped).

// Log every Nth gyro sample (1 = every sample). Gyro lines are the biggest stream. Measured on the
// PC simulator: ~2.6 KB per second of run at N=10, so a ~1.3 MB data partition holds about 8 minutes.
// N=1 fills it in about a minute. See README "Data log" for partition sizes.
#ifndef LOG_GYRO_EVERY_N
#define LOG_GYRO_EVERY_N 10
#endif
#ifndef NAV_ALGORITHM          // V1.ino has no selector and so no define; V1 is algorithm 1
#define NAV_ALGORITHM 1
#endif

void logInit();                                          // called from platformInit()
void logSetLineHook(void (*fn)(const char*));           // every line is also passed here (V2: the OLED)
bool logEnabled();
void logLine(const char* tag, const char* fmt, ...);     // one line: "<ms> <TAG> <formatted text>"
void logFlush();                                         // push buffered bytes to flash
void logDumpToSerial();                                  // prints the whole file between markers
void logErase();                                         // deletes the file and starts a new one
uint32_t logBytesWritten();                              // bytes written since boot (this run)

// =============================================================================
//  section: platform (declarations)
// =============================================================================
// platform.h - time, delays, serial commands. In SIMULATION_MODE time is virtual and delayMs()
// advances the simulated world.  All blocking waits in the project go through delayMs().

void     platformInit();
uint32_t nowMs();
uint32_t nowUs();
void     delayMs(uint32_t ms);                 // polls e-stop / serial / tick hook every step
void     platformPoll();                       // also callable on its own
void     platformSetTickHook(void (*fn)());    // called every poll step (V2 integrates the gyro here)
bool     platformResetRequested();             // serial 'r'  (cleared when read)
uint32_t platformRand();                       // small deterministic PRNG
void     platformSeed(uint32_t s);

// =============================================================================
//  section: motor_control (declarations)
// =============================================================================
// motor_control.h - motor driver layer + emergency stop (shared by V1 and V2)

void  motorsInit();
void  setMotorSpeeds(float leftPct, float rightPct);  // -100..100 each (trim + reversal applied inside)
void  motorForward(float pct);
void  motorPivot(int8_t sign, float pct);             // sign +1 = clockwise (right), -1 = counter-clockwise
void  motorStop();                                    // normal stop (coast)
void  emergencyStop();                                // immediate stop + latch
bool  emergencyStopLatched();
void  emergencyStopClear();                           // only call from a deliberate reset
float motorCmdLeft();                                 // last commanded values (before trim)
float motorCmdRight();

// =============================================================================
//  section: sensor_manager (declarations)
// =============================================================================
// sensor_manager.h - ultrasonic reading, validation, median filtering, wall/open classification.
// Shared by V1 and V2 (neither algorithm owns a driver).

struct WallView {
  WallState state[DIR_COUNT];   // WS_WALL (blocked) / WS_OPEN (clear/opening) / WS_UNKNOWN
  float     dist[DIR_COUNT];    // filtered cm (valid only if distValid)
  bool      distValid[DIR_COUNT];
};

void sensorsInit();
void sensorsFlush();                  // forget old samples/states (call after turning)
void sensorsReadAll();                // take ONE new sample from each installed sensor, then classify
void sensorsFillWindow();             // SAMPLE_WINDOW fresh sweeps (robot should be stopped)
const WallView& sensorsView();
bool sensorsConfigOk(const char** why);   // sanity check of thresholds
float wallCenteringCorrectionPct(const WallView& v);  // + = steer right, - = steer left

// =============================================================================
//  section: sim_world (declarations)
// =============================================================================
// sim_world.h - virtual maze, robot kinematics, ultrasonic sensors and gyro for SIMULATION_MODE.
// Nothing here is used when SIMULATION_MODE == 0 (the calls are compiled but never made).

struct SimParams {
  float noiseCm       = 0.6f;    // +/- uniform noise on every ultrasonic reading
  float dropoutProb   = 0.02f;   // probability a reading is invalid
  float spikeProb     = 0.01f;   // probability of a wild reading
  float turnRateErrPct= 0.0f;    // pivot turns faster(+)/slower(-) than calibrated (hurts open-loop V1 turns)
  float gyroBiasDps   = 0.8f;    // constant gyro bias
  float gyroNoiseDps  = 0.3f;    // gyro white noise (uniform +/-)
  float gyroBiasWalk  = 0.001f;  // bias random walk, dps per sqrt(second)
  float steerGain     = 1.0f;    // lateral cm moved per cm travelled per 100% wheel-speed difference
  float robotRadiusCm = 3.0f;    // collision radius
};

SimParams& simParams();
void     simInit(uint8_t mazeIndex, uint32_t seed = 12345);
uint8_t  simMazeCount();
const char* simMazeName(uint8_t i);
bool     simMazeHasGoal(uint8_t i);
void     simAdvance(uint32_t dtMs);          // integrate robot with the currently commanded motor speeds
uint32_t simNowMs();
float    simReadDistance(Dir d);             // cm, -1 = invalid reading
bool     simReadGyroZ(float& dps);           // clockwise-positive deg/s
bool     simGoalReached();
uint16_t simCollisions();
float    simTravelCm();
void     simTruthCell(int& cx, int& cy);     // TEST ONLY: ground-truth cell of the robot
void     simMazeInfo(int& w, int& h);
void     simPose(float& px, float& py, float& pyaw);   // TEST ONLY
bool     simCellOpen(int cx, int cy);

// =============================================================================
//  section: maze_original (declarations)
// =============================================================================
// maze_original.h - VERSION 1 (ORIGINAL) navigation. Frozen: do not change its rules.
// Greedy reactive algorithm: turn into any valid side opening (right preferred), dead end => 180.
// Uses only ultrasonic sensors + open-loop timed turns. No memory of the maze.

void        origInit();
void        origStep();           // call repeatedly from loop()
void        origHalt();           // stop motors, go to STOPPED (used by the selector when switching)
bool        origFinished();       // true in STOPPED / ERROR
const char* origStateName();
const char* origOutcome();        // "RUNNING", "STOPPED", or the error text

// =============================================================================
//  section: data_log (code)
// =============================================================================
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// Keep this much flash free for the filesystem itself, never give it to the log.
static const uint32_t RESERVE_BYTES   = 16384;
static const uint32_t FLUSH_EVERY_MS  = 1000;     // at most ~1 s of data can be lost on power loss
static const size_t   LOG_LINE_MAX        = 200;
static const size_t   CHUNK_BYTES     = 128;

static bool     enabled = false;
static bool     fullReported = false;
static uint32_t budget = 0;            // bytes the log may still write (host: effectively unlimited)
static uint32_t written = 0;           // bytes written this run
static uint32_t lastFlushMs = 0;
static void (*lineHook)(const char*) = 0;

// ============================================================ storage backends
#if defined(HOST_BUILD)
// ---------------------------------------------------------------- PC build
static const char* PATH = "robot_log.txt";
static const bool  TRUNCATE_ON_BOOT = true;     // every PC run starts a fresh log
static FILE* fh = 0;
static bool fsOpenAppend(bool truncate) { if (fh) fclose(fh); fh = fopen(PATH, truncate ? "w" : "a"); return fh != 0; }
static void fsClose() { if (fh) { fclose(fh); fh = 0; } }
static void fsWrite(const char* s, size_t n) { if (fh) fwrite(s, 1, n, fh); }
static void fsFlush() { if (fh) fflush(fh); }
static void fsRecomputeBudget() { budget = 0xFFFFFFFFu; }       // no practical limit on a PC
static void fsReadAllToSerial() {
  FILE* r = fopen(PATH, "r"); if (!r) return;
  char buf[CHUNK_BYTES + 1]; size_t n;
  while ((n = fread(buf, 1, CHUNK_BYTES, r)) > 0) { buf[n] = 0; Serial.print(buf); }
  fclose(r);
}
static void fsRemove() { fsClose(); remove(PATH); }

#elif defined(ESP32)
// ---------------------------------------------------------------- ESP32 (LittleFS on flash)
#include <LittleFS.h>
static const char* PATH = "/robot_log.txt";
static const bool  TRUNCATE_ON_BOOT = false;    // keep the log across reboots until 'K' is sent
static File fh;
static bool fsOpenAppend(bool truncate) {
  if (fh) fh.close();
  fh = LittleFS.open(PATH, truncate ? FILE_WRITE : FILE_APPEND);
  return (bool)fh;
}
static void fsClose() { if (fh) fh.close(); }
static void fsWrite(const char* s, size_t n) { if (fh) fh.write((const uint8_t*)s, n); }
static void fsFlush() { if (fh) fh.flush(); }
static void fsRecomputeBudget() {
  uint32_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
  uint32_t freeBytes = total > used ? total - used : 0;
  budget = freeBytes > RESERVE_BYTES ? freeBytes - RESERVE_BYTES : 0;
}
static void fsReadAllToSerial() {
  File r = LittleFS.open(PATH, FILE_READ);
  if (!r) return;
  char buf[CHUNK_BYTES + 1];
  while (r.available()) {
    size_t n = r.read((uint8_t*)buf, CHUNK_BYTES);
    buf[n] = 0; Serial.print(buf);
  }
  r.close();
}
static void fsRemove() { fsClose(); LittleFS.remove(PATH); }

#else
// ---------------------------------------------------------------- other boards: no logging
static bool fsOpenAppend(bool) { return false; }
static void fsClose() {}
static void fsWrite(const char*, size_t) {}
static void fsFlush() {}
static void fsRecomputeBudget() { budget = 0; }
static void fsReadAllToSerial() {}
static void fsRemove() {}
static const bool TRUNCATE_ON_BOOT = false;
#endif

// ============================================================ public API
bool logEnabled() { return enabled; }
void logSetLineHook(void (*fn)(const char*)) { lineHook = fn; }
uint32_t logBytesWritten() { return written; }

void logInit() {
#if defined(ESP32) && !defined(HOST_BUILD)
  if (!LittleFS.begin(true)) { Serial.println(F("LOG: LittleFS mount failed, logging OFF")); enabled = false; return; }
#endif
  enabled = fsOpenAppend(TRUNCATE_ON_BOOT);
  fsRecomputeBudget();
  written = 0; fullReported = false; lastFlushMs = nowMs();
  if (!enabled) { Serial.println(F("LOG: cannot open log file, logging OFF")); return; }
  logLine("BOOT", "log start sim=%d nav=%d gyro_every_n=%d budget_bytes=%lu",
          (int)SIMULATION_MODE, (int)NAV_ALGORITHM, (int)LOG_GYRO_EVERY_N, (unsigned long)budget);
}

void logLine(const char* tag, const char* fmt, ...) {
  if (!enabled && !lineHook) return;
  char line[LOG_LINE_MAX];
  int n = snprintf(line, sizeof line, "%lu %s ", (unsigned long)nowMs(), tag);
  if (n < 0) return;
  if ((size_t)n >= sizeof line) n = sizeof line - 1;
  va_list ap; va_start(ap, fmt);
  int m = vsnprintf(line + n, sizeof line - n, fmt, ap);
  va_end(ap);
  size_t avail = sizeof line - n - 1;                       // room for text before the newline
  size_t textLen = m < 0 ? 0 : ((size_t)m < avail ? (size_t)m : avail);
  size_t len = (size_t)n + textLen;
  if (lineHook) {                              // the text part only, without timestamp and newline
    char text[LOG_LINE_MAX];
    memcpy(text, line + n, textLen); text[textLen] = 0;
    lineHook(text);
  }
  line[len++] = '\n';

  if (len > budget) {                          // out of space: say so once, then drop lines
    if (!fullReported) {
      fullReported = true;
      static const char msg[] = "LOG FULL: flash budget used up, later lines are not stored (send 'K' to erase)\n";
      fsWrite(msg, sizeof msg - 1); fsFlush();
    }
    return;
  }
  fsWrite(line, len);
  budget -= (uint32_t)len; written += (uint32_t)len;
  uint32_t now = nowMs();
  if (now - lastFlushMs >= FLUSH_EVERY_MS) { fsFlush(); lastFlushMs = now; }
}

void logFlush() { fsFlush(); lastFlushMs = nowMs(); }

void logDumpToSerial() {
  if (!enabled) { Serial.println(F("LOG: not available")); return; }
  fsClose();                                    // make sure every byte is on the medium
  fsFlush();
  Serial.println(F("=== LOG DUMP BEGIN ==="));
  fsReadAllToSerial();
  Serial.println();
  Serial.println(F("=== LOG DUMP END ==="));
  fsOpenAppend(false);                          // back to appending
}

void logErase() {
  if (!enabled) return;
  fsRemove();
  enabled = fsOpenAppend(true);
  fsRecomputeBudget();
  written = 0; fullReported = false;
  Serial.println(F("LOG ERASED"));
  logLine("BOOT", "log erased, new log start");
}

// =============================================================================
//  section: motor_control (code)
// =============================================================================
static float cmdL = 0, cmdR = 0;
static bool  estopLatched = false;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

#if !SIMULATION_MODE
// The ONLY place that touches motor pins. One L298N channel: IN1/IN2 set direction, ENA/ENB (if
// wired, en != PIN_NONE) set speed. Without an enable pin the channel runs at full speed or stops.
static void writeChannel(const MotorChannelPins& c, float pct) {
  if (pct > 0.5f)       { digitalWrite(c.in1, HIGH); digitalWrite(c.in2, LOW); }
  else if (pct < -0.5f) { digitalWrite(c.in1, LOW);  digitalWrite(c.in2, HIGH); }
  else                  { digitalWrite(c.in1, LOW);  digitalWrite(c.in2, LOW); if (c.en != PIN_NONE) analogWrite(c.en, 0); return; }
  if (c.en == PIN_NONE) return;                       // no speed control: full speed in the chosen direction
  float mag = fabsf(pct) / 100.0f;
  int pwm = MOTOR_MIN_PWM + (int)((PWM_MAX - MOTOR_MIN_PWM) * mag);
  analogWrite(c.en, pwm > PWM_MAX ? PWM_MAX : pwm);
}
// One side = both of its motors (two channels on the same L298N), driven together.
static void writeSide(const MotorChannelPins* chans, float pct, bool reversed) {
  if (reversed) pct = -pct;
  writeChannel(chans[0], pct);
  writeChannel(chans[1], pct);
}
#endif

void motorsInit() {
#if !SIMULATION_MODE
  const MotorChannelPins* sides[2] = { LEFT_MOTOR_CHANNELS, RIGHT_MOTOR_CHANNELS };
  for (uint8_t s = 0; s < 2; s++) for (uint8_t i = 0; i < 2; i++) {
    const MotorChannelPins& c = sides[s][i];
    pinMode(c.in1, OUTPUT); digitalWrite(c.in1, LOW);
    pinMode(c.in2, OUTPUT); digitalWrite(c.in2, LOW);
    if (c.en != PIN_NONE) { pinMode(c.en, OUTPUT); digitalWrite(c.en, LOW); }
  }
  pinMode(PIN_ESTOP_BUTTON, INPUT_PULLUP);
#endif
  cmdL = cmdR = 0;
}

void setMotorSpeeds(float l, float r) {
  if (estopLatched) l = r = 0;
  l = clampf(l, -100, 100); r = clampf(r, -100, 100);
  if (l != cmdL || r != cmdR) logLine("MOTOR", "L=%.1f R=%.1f", l, r);   // every change of commanded speed
  cmdL = l; cmdR = r;
#if !SIMULATION_MODE
  float tl = (l == 0) ? 0 : clampf(l + LEFT_MOTOR_TRIM_PCT * (l > 0 ? 1 : -1), -100, 100);
  float tr = (r == 0) ? 0 : clampf(r + RIGHT_MOTOR_TRIM_PCT * (r > 0 ? 1 : -1), -100, 100);
  writeSide(LEFT_MOTOR_CHANNELS, tl, LEFT_MOTOR_REVERSED);
  writeSide(RIGHT_MOTOR_CHANNELS, tr, RIGHT_MOTOR_REVERSED);
#endif
}

void motorForward(float pct) { setMotorSpeeds(pct, pct); }
void motorPivot(int8_t sign, float pct) { setMotorSpeeds(sign * pct, -sign * pct); }
void motorStop() { setMotorSpeeds(0, 0); }

void emergencyStop() {
  if (!estopLatched) logLine("ESTOP", "latched");          // logged once per press, not every poll
  estopLatched = true; setMotorSpeeds(0, 0);
}
bool emergencyStopLatched() { return estopLatched; }
void emergencyStopClear() {
  if (estopLatched) logLine("ESTOP", "cleared");
  estopLatched = false;
}
float motorCmdLeft() { return cmdL; }
float motorCmdRight() { return cmdR; }

// =============================================================================
//  section: platform (code)
// =============================================================================
static void (*tickHook)() = 0;
static bool    resetReq = false;
static uint32_t rngState = 2463534242u;
static const uint8_t POLL_STEP_MS = 2;

void platformSeed(uint32_t s) { rngState = s ? s : 2463534242u; }
uint32_t platformRand() { rngState ^= rngState << 13; rngState ^= rngState >> 17; rngState ^= rngState << 5; return rngState; }

void platformInit() {
  Serial.begin(SERIAL_BAUD);
  logInit();                                   // flash log: opened here so every run is recorded
}
void platformSetTickHook(void (*fn)()) { tickHook = fn; }
bool platformResetRequested() { bool r = resetReq; resetReq = false; return r; }

uint32_t nowMs() {
#if SIMULATION_MODE
  return simNowMs();
#else
  return millis();
#endif
}
uint32_t nowUs() {
#if SIMULATION_MODE
  return simNowMs() * 1000UL;
#else
  return micros();
#endif
}

void platformPoll() {
#if !SIMULATION_MODE
  if (digitalRead(PIN_ESTOP_BUTTON) == LOW) emergencyStop();
#endif
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == 'x' || c == 'X') emergencyStop();
    else if (c == 'r' || c == 'R') resetReq = true;
    // log commands: only while stopped, because reading/erasing flash takes time and motors must not run then
    else if (c == 'l' || c == 'L') {
      if (emergencyStopLatched()) logDumpToSerial();
      else Serial.println(F("LOG DUMP REFUSED: stop the robot first (send 'x')"));
    }
    else if (c == 'K') {
      if (emergencyStopLatched()) logErase();
      else Serial.println(F("LOG ERASE REFUSED: stop the robot first (send 'x')"));
    }
  }
  if (tickHook) tickHook();
}

void delayMs(uint32_t ms) {
  uint32_t end = nowMs() + ms;
  while (nowMs() < end) {
    uint32_t left = end - nowMs();
    uint32_t step = left < POLL_STEP_MS ? left : POLL_STEP_MS;
#if SIMULATION_MODE
    simAdvance(step);
#else
    delay(step);
#endif
    platformPoll();
    if (emergencyStopLatched()) return;     // callers re-check the latch
  }
}

// =============================================================================
//  section: sensor_manager (code)
// =============================================================================
struct Channel {
  float s[SAMPLE_WINDOW];     // raw samples, -1 = invalid
  uint8_t head, filled;
  float dist; bool valid;
  WallState state;
};
static Channel ch[DIR_COUNT];
static WallView view;

// ---------------------------------------------------------------- raw reading
static float readRawCm(Dir d) {
#if SIMULATION_MODE
  return simReadDistance(d);
#else
  // TEMPORARY ASSUMPTION: HC-SR04 style trigger/echo module, speed of sound 343 m/s.
  const SensorCfg& c = SENSOR_CFG[d];
  digitalWrite(c.trigPin, LOW);  delayMicroseconds(3);
  digitalWrite(c.trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(c.trigPin, LOW);
  unsigned long us = pulseIn(c.echoPin, HIGH, ULTRASONIC_TIMEOUT_US);
  if (us == 0) return ECHO_TIMEOUT_MEANS_OPEN ? SENSOR_MAX_VALID_CM : -1.0f;
  return (float)us * 0.01715f;               // us * 0.0343 / 2
#endif
}

void sensorsInit() {
#if !SIMULATION_MODE
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    if (!SENSOR_CFG[d].installed) continue;
    pinMode(SENSOR_CFG[d].trigPin, OUTPUT);
    pinMode(SENSOR_CFG[d].echoPin, INPUT);
  }
#endif
  sensorsFlush();
}

void sensorsFlush() {
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    ch[d].head = ch[d].filled = 0; ch[d].dist = 0; ch[d].valid = false; ch[d].state = WS_UNKNOWN;
    for (uint8_t i = 0; i < SAMPLE_WINDOW; i++) ch[d].s[i] = -1;
    view.state[d] = WS_UNKNOWN; view.dist[d] = 0; view.distValid[d] = false;
  }
}

static void pushSample(Channel& c, float v) {
  if (!(v >= SENSOR_MIN_VALID_CM && v <= SENSOR_MAX_VALID_CM)) v = -1.0f;   // validation (also rejects NaN)
  c.s[c.head] = v; c.head = (c.head + 1) % SAMPLE_WINDOW; if (c.filled < SAMPLE_WINDOW) c.filled++;
  float tmp[SAMPLE_WINDOW]; uint8_t n = 0;
  for (uint8_t i = 0; i < SAMPLE_WINDOW; i++) if (c.s[i] > 0) tmp[n++] = c.s[i];
  if (n < MIN_VALID_SAMPLES) { c.valid = false; return; }
  for (uint8_t i = 1; i < n; i++) { float k = tmp[i]; int j = i - 1; while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; } tmp[j + 1] = k; }
  c.dist = (n & 1) ? tmp[n / 2] : 0.5f * (tmp[n / 2 - 1] + tmp[n / 2]);   // median rejects spikes
  c.valid = true;
}

static void classify(uint8_t d) {
  Channel& c = ch[d]; const SensorCfg& cfg = SENSOR_CFG[d];
  if (!cfg.installed || !c.valid) { c.state = WS_UNKNOWN; return; }
  float x = c.dist;
  if (d == DIR_LEFT || d == DIR_RIGHT) {
    // wall <= wallCm, open >= openCm, in between: HOLD previous state (hysteresis band)
    if (x <= cfg.wallCm) c.state = WS_WALL;
    else if (x >= cfg.openCm) c.state = WS_OPEN;
    else if (c.state == WS_UNKNOWN) c.state = WS_WALL;       // conservative start
  } else {
    // front/rear: blocked <= wallCm ; clear only above wallCm + hysteresis
    if (x <= cfg.wallCm) c.state = WS_WALL;
    else if (x > cfg.wallCm + cfg.hystCm) c.state = WS_OPEN;
    else if (c.state == WS_UNKNOWN) c.state = WS_WALL;
  }
}

static void publish() {
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    view.state[d] = ch[d].state; view.dist[d] = ch[d].dist; view.distValid[d] = ch[d].valid;
  }
}

static char stateChar(WallState s) { return s == WS_WALL ? 'W' : (s == WS_OPEN ? 'O' : 'U'); }

void sensorsReadAll() {
  float raw[DIR_COUNT];
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    if (!SENSOR_CFG[d].installed) { raw[d] = -9.0f; continue; }     // -9 = not installed
    raw[d] = readRawCm((Dir)d);
    pushSample(ch[d], raw[d]);
    delayMs(INTER_SENSOR_DELAY_MS);
  }
  for (uint8_t d = 0; d < DIR_COUNT; d++) classify(d);
  publish();
  // one line per sweep: raw cm per sensor (F L R B), then state per sensor (W=wall O=open U=unknown)
  logLine("SENS", "F=%.1f L=%.1f R=%.1f B=%.1f st=%c%c%c%c", raw[DIR_FRONT], raw[DIR_LEFT], raw[DIR_RIGHT], raw[DIR_BACK],
          stateChar(ch[DIR_FRONT].state), stateChar(ch[DIR_LEFT].state), stateChar(ch[DIR_RIGHT].state), stateChar(ch[DIR_BACK].state));
}

void sensorsFillWindow() {
  for (uint8_t i = 0; i < SAMPLE_WINDOW; i++) { sensorsReadAll(); delayMs(SENSOR_INTERVAL_MS); }
}

const WallView& sensorsView() { return view; }

bool sensorsConfigOk(const char** why) {
  for (uint8_t d = DIR_LEFT; d <= DIR_RIGHT; d++)
    if (SENSOR_CFG[d].openCm < SENSOR_CFG[d].wallCm + 3.0f) { *why = "side openCm must exceed wallCm by >= 3 cm (hysteresis band)"; return false; }
  if (MIN_VALID_SAMPLES > SAMPLE_WINDOW) { *why = "MIN_VALID_SAMPLES > SAMPLE_WINDOW"; return false; }
  if (SAMPLE_WINDOW > 9) { *why = "SAMPLE_WINDOW too large"; return false; }
  return true;
}

float wallCenteringCorrectionPct(const WallView& v) {
  bool lw = v.state[DIR_LEFT] == WS_WALL && v.distValid[DIR_LEFT];
  bool rw = v.state[DIR_RIGHT] == WS_WALL && v.distValid[DIR_RIGHT];
  float err;
  if (lw && rw)  err = 0.5f * (v.dist[DIR_RIGHT] - v.dist[DIR_LEFT]);   // + : closer to left wall
  else if (lw)   err = CENTER_TARGET_CM - v.dist[DIR_LEFT];
  else if (rw)   err = v.dist[DIR_RIGHT] - CENTER_TARGET_CM;
  else return 0;
  if (fabsf(err) < CENTER_DEADBAND_CM) return 0;
  float c = CENTER_KP_PCT_PER_CM * err;
  return c > CENTER_MAX_PCT ? CENTER_MAX_PCT : (c < -CENTER_MAX_PCT ? -CENTER_MAX_PCT : c);
}

// =============================================================================
//  section: sim_world (code)
// =============================================================================
// ---- generated maze tables (sim_mazes.h) ----
// GENERATED by host_test/gen_mazes.py - do not edit by hand.

static const char* const SIM_MAZE_0[] = {
  "#########",
  "#S     G#",
  "#########",
};
static const char* const SIM_MAZE_1[] = {
  "#########",
  "#G      #",
  "#### ####",
  "#### ####",
  "####S####",
  "#########",
};
static const char* const SIM_MAZE_2[] = {
  "#########",
  "#### ####",
  "#### ####",
  "#### ####",
  "#G      #",
  "#### ####",
  "#### ####",
  "####S####",
  "#########",
};
static const char* const SIM_MAZE_3[] = {
  "###########",
  "#### ######",
  "#### ######",
  "#S       G#",
  "###########",
};
static const char* const SIM_MAZE_4[] = {
  "#############",
  "#           #",
  "# #### #### #",
  "# #### #### #",
  "# ######### #",
  "# ######### #",
  "# ######### #",
  "# ######### #",
  "# ######### #",
  "#           #",
  "###### ######",
  "######S######",
  "#############",
};
static const char* const SIM_MAZE_5[] = {
  "############",
  "#         ##",
  "# ### ### ##",
  "# ### ### ##",
  "#         G#",
  "# ### ### ##",
  "# ### ### ##",
  "#S        ##",
  "############",
};
static const char* const SIM_MAZE_6[] = {
  "############",
  "#         ##",
  "# ### ### ##",
  "# ### ### ##",
  "#          #",
  "# ### ### ##",
  "# ### ### ##",
  "#S        ##",
  "############",
};
static const char* const SIM_MAZE_7[] = {
  "############",
  "############",
  "####    ####",
  "#### ## ####",
  "#### ## ####",
  "#S        G#",
  "############",
};
static const char* const SIM_MAZE_8[] = {
  "#############",
  "### ### #####",
  "### ###   ###",
  "### ### #####",
  "#S         G#",
  "##### #######",
  "##### #######",
  "##### #######",
  "#############",
};
static const char* const SIM_MAZE_9[] = {
  "#############",
  "#### ### ####",
  "#### ### ####",
  "#S         G#",
  "#############",
};

struct SimMazeDef { const char* name; uint8_t w, h; const char* const* rows; uint8_t startHeading; bool hasGoal; };
static const SimMazeDef SIM_MAZES[] = {
  { "corridor", 9, 3, SIM_MAZE_0, 1, true },
  { "t_junction", 9, 6, SIM_MAZE_1, 0, true },
  { "four_way", 9, 9, SIM_MAZE_2, 0, true },
  { "dead_end_branch", 11, 5, SIM_MAZE_3, 1, true },
  { "circular_ring", 13, 13, SIM_MAZE_4, 0, false },
  { "multi_loop_goal", 12, 9, SIM_MAZE_5, 0, true },
  { "multi_loop_explore", 12, 9, SIM_MAZE_6, 0, false },
  { "loop_back_to_junction", 12, 7, SIM_MAZE_7, 1, true },
  { "backtracking_tree", 13, 9, SIM_MAZE_8, 1, true },
  { "similar_junctions", 13, 5, SIM_MAZE_9, 1, true },
};
static const uint8_t SIM_MAZE_COUNT = 10;

static SimParams P;
static const SimMazeDef* maze = &SIM_MAZES[0];
static float x, y, yaw;                 // cm, cm, degrees clockwise from "up" on the map
static uint32_t tMs;
static bool goal, inCollision;
static uint16_t collisions;
static float travel, trueRate, simGyroBias;
static uint32_t rng;

SimParams& simParams() { return P; }
uint8_t simMazeCount() { return SIM_MAZE_COUNT; }
const char* simMazeName(uint8_t i) { return SIM_MAZES[i].name; }
bool simMazeHasGoal(uint8_t i) { return SIM_MAZES[i].hasGoal; }
uint32_t simNowMs() { return tMs; }
bool simGoalReached() { return goal; }
uint16_t simCollisions() { return collisions; }
float simTravelCm() { return travel; }
void simMazeInfo(int& w, int& h) { w = maze->w; h = maze->h; }

static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static float urand() { return (rnd() & 0xFFFFFF) / 16777216.0f; }          // [0,1)
static float srand_(float a) { return (urand() * 2.0f - 1.0f) * a; }        // [-a,a)

static char cellAt(int cx, int cy) {
  if (cx < 0 || cy < 0 || cx >= maze->w || cy >= maze->h) return '#';
  return maze->rows[cy][cx];
}
bool simCellOpen(int cx, int cy) { return cellAt(cx, cy) != '#'; }
static bool wallAt(float px, float py) { return cellAt((int)floorf(px / SIM_CELL_CM), (int)floorf(py / SIM_CELL_CM)) == '#'; }

void simTruthCell(int& cx, int& cy) { cx = (int)floorf(x / SIM_CELL_CM); cy = (int)floorf(y / SIM_CELL_CM); }

void simInit(uint8_t idx, uint32_t seed) {
  if (idx >= SIM_MAZE_COUNT) idx = 0;
  maze = &SIM_MAZES[idx];
  for (int cy = 0; cy < maze->h; cy++)
    for (int cx = 0; cx < maze->w; cx++)
      if (maze->rows[cy][cx] == 'S') { x = (cx + 0.5f) * SIM_CELL_CM; y = (cy + 0.5f) * SIM_CELL_CM; }
  yaw = maze->startHeading * 90.0f;
  tMs = 0; goal = false; inCollision = false; collisions = 0; travel = 0; trueRate = 0;
  rng = seed ? seed : 1; simGyroBias = P.gyroBiasDps;
}

static bool robotHitsWall(float px, float py) {
  float r = P.robotRadiusCm;
  return wallAt(px + r, py) || wallAt(px - r, py) || wallAt(px, py + r) || wallAt(px, py - r);
}

void simAdvance(uint32_t dtMs) {
  float dt = dtMs / 1000.0f;
  float l = motorCmdLeft(), r = motorCmdRight();
  // pivot rotation: calibrated so that +/-TURN_SPEED_PCT for TURN_90_MS gives 90 degrees (before turnRateErr)
  float dpsPerPct = (90000.0f / TURN_90_MS) / TURN_SPEED_PCT * (1.0f + P.turnRateErrPct / 100.0f);
  trueRate = 0;
  if (l * r < 0) { trueRate = 0.5f * (l - r) * dpsPerPct; yaw += trueRate * dt; }
  // translation (+ kinematic lateral steering from a wheel-speed difference)
  if (l * r >= 0) {
    float avg = 0.5f * (l + r);
    float dist = avg / 100.0f * FULL_SPEED_CM_PER_S * dt;
    if (dist != 0) {
      float lat = (l - r) / 100.0f * dist * P.steerGain;
      float a = yaw * 0.0174532925f;
      float fx = sinf(a), fy = -cosf(a), rx = -fy, ry = fx;     // forward and right vectors
      float nx = x + fx * dist + rx * lat, ny = y + fy * dist + ry * lat;
      if (robotHitsWall(nx, ny)) { if (!inCollision) { collisions++; inCollision = true; } }
      else { inCollision = false; travel += fabsf(dist); x = nx; y = ny; }
    }
  }
  simGyroBias += srand_(1.0f) * P.gyroBiasWalk * sqrtf(dt) * 1.7f;
  tMs += dtMs;
  if (cellAt((int)floorf(x / SIM_CELL_CM), (int)floorf(y / SIM_CELL_CM)) == 'G') goal = true;
}

float simReadDistance(Dir d) {
  static const float OFFSET[4] = { 0.0f, -90.0f, 90.0f, 180.0f };   // F, L, R, B (clockwise-positive yaw)
  float a = (yaw + OFFSET[d]) * 0.0174532925f;
  float dx = sinf(a), dy = -cosf(a), dist = 0;
  while (dist < SENSOR_MAX_VALID_CM) {
    if (wallAt(x + dx * dist, y + dy * dist)) break;
    dist += 0.5f;
  }
  if (dist >= SENSOR_MAX_VALID_CM) dist = SENSOR_MAX_VALID_CM;
  float u = urand();
  if (u < P.dropoutProb) return -1.0f;
  if (u < P.dropoutProb + P.spikeProb) return 3.0f + urand() * 150.0f;
  float out = dist + srand_(P.noiseCm);
  if (dist >= SENSOR_MAX_VALID_CM) return SENSOR_MAX_VALID_CM;   // no echo => sensor reports max range
  return out < SENSOR_MIN_VALID_CM ? SENSOR_MIN_VALID_CM : out;
}

bool simReadGyroZ(float& dps) { dps = trueRate + simGyroBias + srand_(P.gyroNoiseDps); return true; }

void simPose(float& px, float& py, float& pyaw) { px = x; py = y; pyaw = yaw; }

// =============================================================================
//  section: maze_original (code)
// =============================================================================
// =============================================================================
//  maze_original.cpp - VERSION 1 (ORIGINAL maze solver)
//
//  Rules implemented exactly as specified for V1:
//   A/B  front blocked: both sides walls => 180 (dead end); one side open => turn there; both => preference
//   C    front clear => keep moving, keep watching front/left/right continuously
//   D/E  side opening confirmed (deep enough AND wide enough) => turn into it
//   7    all four blocked (needs rear sensor) => ERROR
//  Opening WIDTH is judged from travel estimated as (commanded speed x time): open-loop, no encoders.
// =============================================================================

// ------------------------------- V1 TUNING (example values) -------------------
static const float    MIN_OPENING_WIDTH_CM   = 12.0f;  // opening must be this long (estimated) to be valid
static const float    OPENING_EXTRA_TRAVEL_CM= 0.0f;   // extra travel before turning (centre the pivot; add sensor-to-axle offset)
static const float    PROGRESS_MIN_CM        = 5.0f;   // travel that counts as "progress" between turns
static const uint8_t  MAX_TURNS_NO_PROGRESS  = 6;      // endless-turn protection
static const uint8_t  MAX_REPEATED_DEAD_ENDS = 1;      // dead ends in a row without progress
static const uint16_t TURN_POLL_MS           = 2;
static const float    TURN_TIMEOUT_FACTOR    = 2.0f;

enum OrigState : uint8_t { ST_INITIALISING, ST_READING_SENSORS, ST_MOVING_FORWARD, ST_TURNING_LEFT,
                           ST_TURNING_RIGHT, ST_TURNING_AROUND, ST_DEAD_END, ST_ERROR, ST_STOPPED };
enum Action : uint8_t { ACT_FORWARD, ACT_TURN_LEFT, ACT_TURN_RIGHT, ACT_TURN_AROUND, ACT_ERROR };
enum Reason : uint8_t { R_CLEAR, R_DEAD_END, R_FRONT_BLOCKED_BOTH_OPEN, R_FRONT_BLOCKED_LEFT_OPEN,
                        R_FRONT_BLOCKED_RIGHT_OPEN, R_OPENING_RIGHT, R_OPENING_LEFT, R_WAIT_PREFERRED,
                        R_ALL_BLOCKED, R_FRONT_INVALID, R_SIDES_UNKNOWN };

struct Perception {
  WallState wall[DIR_COUNT];
  float dist[DIR_COUNT]; bool distValid[DIR_COUNT];
  bool confirmed[2], pending[2];     // index 0 = left, 1 = right
};
struct Decision { Action action; Reason reason; };
struct Tracker { bool armed, active, confirmed; float startOdom; };

static OrigState st = ST_INITIALISING;
static Tracker trk[2];
static float odom = 0, odomSinceTurn = 0;
static uint32_t lastOdomMs = 0;
static bool needFlush = true;
static uint8_t turnsNoProgress = 0, deadEndsNoProgress = 0;
static const char* outcome = "RUNNING";
static Decision pendingDecision;
static bool estopHandled = false;

static const bool PREFER_LEFT = (NAV_PREFER_LEFT != 0);

// ------------------------------- text helpers ---------------------------------
const char* origStateName() {
  switch (st) {
    case ST_INITIALISING: return "INITIALISING"; case ST_READING_SENSORS: return "READING_SENSORS";
    case ST_MOVING_FORWARD: return "MOVING_FORWARD"; case ST_TURNING_LEFT: return "TURNING_LEFT";
    case ST_TURNING_RIGHT: return "TURNING_RIGHT"; case ST_TURNING_AROUND: return "TURNING_AROUND";
    case ST_DEAD_END: return "DEAD_END"; case ST_ERROR: return "ERROR"; default: return "STOPPED";
  }
}
const char* origOutcome() { return outcome; }
bool origFinished() { return st == ST_STOPPED || st == ST_ERROR; }

static const __FlashStringHelper* reasonText(Reason r) {
  switch (r) {
    case R_CLEAR: return F("front clear, no valid side opening");
    case R_DEAD_END: return F("front and both sides blocked (dead end)");
    case R_FRONT_BLOCKED_BOTH_OPEN: return F("front blocked, both sides open: using preference");
    case R_FRONT_BLOCKED_LEFT_OPEN: return F("front blocked, only left open");
    case R_FRONT_BLOCKED_RIGHT_OPEN: return F("front blocked, only right open");
    case R_OPENING_RIGHT: return F("valid right opening while front clear");
    case R_OPENING_LEFT: return F("valid left opening while front clear");
    case R_WAIT_PREFERRED: return F("other side opening still being measured, waiting for preferred side");
    case R_ALL_BLOCKED: return F("all four directions blocked");
    case R_FRONT_INVALID: return F("front sensor invalid");
    default: return F("side sensors unusable");
  }
}
static void printState(WallState s, bool front) {
  Serial.println(s == WS_WALL ? (front ? F("BLOCKED") : F("WALL")) : (s == WS_OPEN ? F("OPEN") : F("UNKNOWN")));
}
static void printDist(const Perception& p, uint8_t d) { if (p.distValid[d]) { Serial.print(F("  (")); Serial.print(p.dist[d], 1); Serial.print(F(" cm)")); } }
static void printPerception(const Perception& p) {
  Serial.print(F("FRONT: ")); printState(p.wall[DIR_FRONT], true);
  Serial.print(F("LEFT: "));  if (p.confirmed[0]) Serial.println(F("OPENING DETECTED")); else printState(p.wall[DIR_LEFT], false);
  Serial.print(F("RIGHT: ")); if (p.confirmed[1]) Serial.println(F("OPENING DETECTED")); else printState(p.wall[DIR_RIGHT], false);
  Serial.print(F("BACK: "));  printState(p.wall[DIR_BACK], true);
}

// ------------------------------- error / state helpers -------------------------
static void setState(OrigState s) {
  if (emergencyStopLatched() && s != ST_STOPPED && s != ST_INITIALISING) return;
  st = s;
}
static void enterError(const char* msg) {
  motorStop(); outcome = msg;
  Serial.print(F("ERROR: ")); Serial.println(msg);
  st = ST_ERROR;
}

// ------------------------------- navigation decision (pure function) -----------
static Decision decide(const Perception& p) {
  Decision d = { ACT_FORWARD, R_CLEAR };
  WallState f = p.wall[DIR_FRONT], l = p.wall[DIR_LEFT], r = p.wall[DIR_RIGHT], b = p.wall[DIR_BACK];
  if (f == WS_UNKNOWN) { d.action = ACT_ERROR; d.reason = R_FRONT_INVALID; return d; }      // never drive blind
  bool lOpen = (l == WS_OPEN), rOpen = (r == WS_OPEN);
  if (f == WS_WALL) {                                                                      // priority 1
    if (b == WS_WALL && l == WS_WALL && r == WS_WALL) { d.action = ACT_ERROR; d.reason = R_ALL_BLOCKED; return d; }   // 7
    if (l == WS_WALL && r == WS_WALL) { d.action = ACT_TURN_AROUND; d.reason = R_DEAD_END; return d; }                // 2
    if (lOpen && rOpen) { d.action = PREFER_LEFT ? ACT_TURN_LEFT : ACT_TURN_RIGHT; d.reason = R_FRONT_BLOCKED_BOTH_OPEN; return d; }
    if (rOpen) { d.action = ACT_TURN_RIGHT; d.reason = R_FRONT_BLOCKED_RIGHT_OPEN; return d; }                        // 3
    if (lOpen) { d.action = ACT_TURN_LEFT;  d.reason = R_FRONT_BLOCKED_LEFT_OPEN;  return d; }
    d.action = ACT_ERROR; d.reason = R_SIDES_UNKNOWN; return d;
  }
  bool lc = p.confirmed[0], rc = p.confirmed[1];                                           // front clear
  int pref = PREFER_LEFT ? 0 : 1;                                                          // preferred side index
  bool prefConfirmed = pref == 0 ? lc : rc, otherConfirmed = pref == 0 ? rc : lc;
  if (otherConfirmed && !prefConfirmed && p.pending[pref]) { d.reason = R_WAIT_PREFERRED; return d; }   // consistent policy
  if (prefConfirmed) { d.action = pref == 0 ? ACT_TURN_LEFT : ACT_TURN_RIGHT; d.reason = pref == 0 ? R_OPENING_LEFT : R_OPENING_RIGHT; return d; }  // 4/5
  if (otherConfirmed) { d.action = pref == 0 ? ACT_TURN_RIGHT : ACT_TURN_LEFT; d.reason = pref == 0 ? R_OPENING_RIGHT : R_OPENING_LEFT; return d; }
  return d;                                                                                // 6
}

// ------------------------------- opening trackers ------------------------------
static void resetTrackers(bool disarmOpenSides) {
  for (uint8_t i = 0; i < 2; i++) {
    trk[i].active = trk[i].confirmed = false;
    WallState s = sensorsView().state[i == 0 ? DIR_LEFT : DIR_RIGHT];
    trk[i].armed = !(disarmOpenSides && s == WS_OPEN);     // an opening we are standing in is not a NEW opening
  }
}
static void updateTrackers() {
  for (uint8_t i = 0; i < 2; i++) {
    WallState s = sensorsView().state[i == 0 ? DIR_LEFT : DIR_RIGHT];
    Tracker& t = trk[i];
    if (s == WS_OPEN) {
      if (!t.armed) continue;
      if (!t.active) { t.active = true; t.startOdom = odom; }
      if (odom - t.startOdom >= MIN_OPENING_WIDTH_CM + OPENING_EXTRA_TRAVEL_CM) {
        if (!t.confirmed) { Serial.print(i == 0 ? F("LEFT") : F("RIGHT")); Serial.println(F(": OPENING DETECTED")); }
        t.confirmed = true;
      }
    } else {
      t.active = t.confirmed = false;
      if (s == WS_WALL) t.armed = true;                    // re-arm only after seeing a wall again
    }
  }
}
static void buildPerception(Perception& p) {
  const WallView& v = sensorsView();
  for (uint8_t d = 0; d < DIR_COUNT; d++) { p.wall[d] = v.state[d]; p.dist[d] = v.dist[d]; p.distValid[d] = v.distValid[d]; }
  for (uint8_t i = 0; i < 2; i++) { p.confirmed[i] = trk[i].confirmed; p.pending[i] = trk[i].active && !trk[i].confirmed; }
}
static void odometryUpdate() {
  uint32_t now = nowMs(); float dt = (now - lastOdomMs) / 1000.0f; lastOdomMs = now;
  float v = 0.5f * (motorCmdLeft() + motorCmdRight());        // open-loop estimate (no encoders)
  if (v > 0) { float cm = v / 100.0f * FULL_SPEED_CM_PER_S * dt; odom += cm; odomSinceTurn += cm; }
}

// ------------------------------- turning (open-loop timed) ---------------------
// EXTENSION POINT: replace the timed completion test with gyro/encoder feedback (V2 does this).
static bool executeTurn(int8_t sign, float deg) {
  motorStop(); delayMs(MOTOR_SETTLE_MS);
  uint32_t t0 = nowMs();
  uint32_t duration = (uint32_t)(TURN_90_MS * deg / 90.0f);
  uint32_t timeout = (uint32_t)(duration * TURN_TIMEOUT_FACTOR) + 50;
  motorPivot(sign, TURN_SPEED_PCT);
  bool ok = true;
  while (nowMs() - t0 < duration) {
    if (emergencyStopLatched()) { ok = false; break; }
    if (nowMs() - t0 > timeout) { ok = false; break; }
    delayMs(TURN_POLL_MS);
  }
  motorStop(); delayMs(MOTOR_SETTLE_MS);
  return ok && !emergencyStopLatched();
}
static void finishTurn(bool ok) {
  if (!ok) { if (emergencyStopLatched()) setState(ST_STOPPED); else enterError("turn timeout"); return; }
  odomSinceTurn = 0; needFlush = true; setState(ST_READING_SENSORS);
}

// ------------------------------- guards ----------------------------------------
static bool registerTurn(Action a) {
  if (odomSinceTurn >= PROGRESS_MIN_CM) { turnsNoProgress = 0; deadEndsNoProgress = 0; }
  turnsNoProgress++;
  if (a == ACT_TURN_AROUND) deadEndsNoProgress++;
  if (deadEndsNoProgress > MAX_REPEATED_DEAD_ENDS) { enterError("repeated dead ends without progress"); return false; }
  if (turnsNoProgress > MAX_TURNS_NO_PROGRESS) { enterError("endless turning loop (turns without progress)"); return false; }
  return true;
}

// ------------------------------- state handlers --------------------------------
static void stateInitialising() {
  const char* why = "";
  Serial.println(F("=== V1 ORIGINAL maze solver ==="));
  motorsInit(); sensorsInit(); motorStop();
  if (!sensorsConfigOk(&why)) { enterError("bad sensor configuration"); return; }
  odom = odomSinceTurn = 0; turnsNoProgress = deadEndsNoProgress = 0; needFlush = true; outcome = "RUNNING";
  setState(ST_READING_SENSORS);
}

static void stateReading() {
  motorStop();
  if (needFlush) sensorsFlush();
  sensorsFillWindow();
  if (emergencyStopLatched()) { setState(ST_STOPPED); return; }
  if (needFlush) { resetTrackers(true); needFlush = false; }
  Perception p; buildPerception(p);
  Decision d = decide(p);
  Serial.println(F("----")); printPerception(p);
  Serial.print(F("DECISION: "));
  switch (d.action) {
    case ACT_FORWARD: Serial.println(F("GO FORWARD")); break; case ACT_TURN_LEFT: Serial.println(F("TURN LEFT")); break;
    case ACT_TURN_RIGHT: Serial.println(F("TURN RIGHT")); break; case ACT_TURN_AROUND: Serial.println(F("TURN AROUND")); break;
    default: Serial.println(F("ERROR")); break;
  }
  Serial.print(F("WHY: ")); Serial.println(reasonText(d.reason));
  pendingDecision = d;
  switch (d.action) {
    case ACT_FORWARD: Serial.println(F("ACTION: RESUME FORWARD MOVEMENT")); lastOdomMs = nowMs(); setState(ST_MOVING_FORWARD); break;
    case ACT_TURN_LEFT:   if (registerTurn(d.action)) setState(ST_TURNING_LEFT); break;
    case ACT_TURN_RIGHT:  if (registerTurn(d.action)) setState(ST_TURNING_RIGHT); break;
    case ACT_TURN_AROUND: if (registerTurn(d.action)) setState(ST_DEAD_END); break;
    default:
      enterError(d.reason == R_ALL_BLOCKED ? "all directions blocked (sensor or logic error)" :
                 d.reason == R_FRONT_INVALID ? "front sensor invalid" : "side sensors unusable at a decision point");
  }
}

static void stateMoving() {
  sensorsReadAll(); odometryUpdate(); updateTrackers();
  if (emergencyStopLatched()) { setState(ST_STOPPED); return; }
  Perception p; buildPerception(p);
  Decision d = decide(p);
  if (d.action == ACT_FORWARD) {
    const WallView& v = sensorsView();
    float base = (v.distValid[DIR_FRONT] && v.dist[DIR_FRONT] < FRONT_SLOW_CM) ? SLOW_SPEED_PCT : BASE_SPEED_PCT;
    float c = wallCenteringCorrectionPct(v);
    setMotorSpeeds(base + c, base - c);
    delayMs(SENSOR_INTERVAL_MS);
    return;
  }
  motorStop();                                              // stop BEFORE evaluating / turning
  Serial.println(F("ACTION: STOP MOTORS"));
  needFlush = false; setState(ST_READING_SENSORS);          // re-read on a stopped robot, then decide
}

static void stateTurning(int8_t sign, float deg) {
  Serial.print(F("ACTION: ROTATE ")); Serial.print((int)deg); Serial.print(F(" DEGREES "));
  Serial.println(deg > 100 ? F("AROUND") : (sign > 0 ? F("RIGHT") : F("LEFT")));
  finishTurn(executeTurn(sign, deg));
}

// ------------------------------- public API -------------------------------------
void origInit() { st = ST_INITIALISING; outcome = "RUNNING"; }
void origHalt() { motorStop(); if (st != ST_ERROR) { st = ST_STOPPED; outcome = "STOPPED"; } }

void origStep() {
  platformPoll();
  if (emergencyStopLatched()) {
    if (!estopHandled) { estopHandled = true; motorStop(); Serial.println(F("EMERGENCY STOP")); outcome = "EMERGENCY STOP"; st = ST_STOPPED; }
    if (platformResetRequested()) { emergencyStopClear(); estopHandled = false; st = ST_INITIALISING; }
    return;
  }
  if (platformResetRequested() && (st == ST_STOPPED || st == ST_ERROR)) st = ST_INITIALISING;
  switch (st) {
    case ST_INITIALISING:     stateInitialising(); break;
    case ST_READING_SENSORS:  stateReading(); break;
    case ST_MOVING_FORWARD:   stateMoving(); break;
    case ST_TURNING_LEFT:     stateTurning(-1, 90); break;
    case ST_TURNING_RIGHT:    stateTurning(+1, 90); break;
    case ST_DEAD_END:         Serial.println(F("DEAD END: three directions blocked")); setState(ST_TURNING_AROUND); break;
    case ST_TURNING_AROUND:   stateTurning(+1, 180); break;
    default: motorStop(); break;                            // ERROR / STOPPED: motors stay off
  }
}

// =============================================================================
//  setup / loop
// =============================================================================
void setup() {
  platformInit();
#if SIMULATION_MODE
  simInit(0);
  Serial.println(F("*** SIMULATION MODE - virtual maze, no hardware is driven ***"));
#endif
  origInit();
}

void loop() {
  origStep();
}
