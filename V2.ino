// =============================================================================
//  VERSION 2 - EVERYTHING: ORIGINAL (V1) + SMART (V2) algorithms + selector, in one sketch
//  GENERATED FILE (host_test/make_single.py) - one self-contained sketch, no other files needed.
//  Edit pins/thresholds in the "sensor_config" section below. Dummy pins: replace before use.
//  Serial Monitor (115200): x = emergency stop, r = restart after stop/error.
//  Pick the algorithm with NAV_ALGORITHM (1 = original, 2 = smart) or at run time: send x, then 1 or 2. Only one is active at a time.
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
#ifndef NAV_ALGORITHM
#define NAV_ALGORITHM 2        // 1 = ORIGINAL (maze_original), 2 = SMART (maze_smart)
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
//  section: maze_smart_config (declarations)
// =============================================================================
// maze_smart_config.h - tuning for VERSION 2 (maze_smart + heading + memory + matching).
// All values are EXAMPLES to be re-tuned on the real robot. Hardware pins/thresholds stay in sensor_config.h.

// ---- gyro / heading ----
static const uint16_t GYRO_CAL_SAMPLES     = 300;    // startup bias calibration (robot MUST be stationary)
static const float    GYRO_CAL_MAX_STD_DPS = 0.8f;   // reject calibration if noise is larger (robot moving?)
static const float    GYRO_DEADBAND_DPS    = 0.15f;  // ignore tiny rates after bias removal
static const float    GYRO_FILTER_ALPHA    = 0.5f;   // 1 = no filtering, smaller = smoother
static const float    GYRO_ZUPT_BLEND      = 0.5f;   // how strongly a stationary re-measurement updates the bias
static const float    HEADING_SNAP_TOL_DEG = 20.0f;  // snap to nearest 90 deg (orthogonal maze assumption) if this close
static const float    HEADING_CONF_TOL_DEG = 8.0f;   // snap error above this => heading "not confident"
static const float    DRIFT_WARN_DEG       = 25.0f;  // warn when one snap corrects more than this

// ---- closed-loop gyro turn ----
static const float    TURN_SLOWDOWN_DEG    = 25.0f;  // switch to fine speed this far from the target
static const float    TURN_FINE_SPEED_PCT  = 25.0f;
static const float    TURN_STOP_LEAD_DEG   = 1.0f;   // stop this early to allow for coasting
static const float    TURN_TOLERANCE_DEG   = 2.5f;   // acceptable final error
static const uint8_t  TURN_FINE_PASSES     = 2;
static const float    TURN_CLASS_90_TOL    = 15.0f;  // |rotation| within this of 90  => "90"
static const float    TURN_CLASS_180_TOL   = 25.0f;  // within this of 180 => "180"

// ---- corridor following / opening detection (TIME based, not distance!) ----
static const uint16_t OPENING_MIN_TIME_MS  = 450;    // a side opening must persist this long at BASE speed
                                                      // (re-tune if BASE_SPEED_PCT changes; it is NOT a distance)
// ---- fingerprints ----
static const float    FP_DIST_FREE_CM      = 6.0f;   // wall-distance differences below this are ignored (stop position varies)
static const float    FP_DIST_TOL_CM       = 14.0f;  // differences >= this score 0 for that wall
static const float    FP_W_PATTERN         = 0.60f;  // weight of the blocked/open pattern
static const float    FP_W_DIST            = 0.40f;  // weight of the wall distances
static const float    FP_UNKNOWN_PENALTY   = 0.05f;  // per slot that could not be compared
static const float    FP_ROT_PENALTY_UNSURE= 0.25f;  // rotated matches are only allowed when the heading is NOT trusted; they cost this much
static const float    FP_POSSIBLE_THRESH   = 0.60f;  // >= : "possible match" (never merged on this alone)
static const float    FP_MATCH_THRESH      = 0.85f;  // >= : strong match
static const float    FP_AMBIG_MARGIN      = 0.08f;  // best must beat the runner-up by this to be "unique"
static const uint8_t  FP_MIN_COMPARABLE    = 3;      // slots that must be comparable

// ---- maze memory / loops ----
#define MAX_NODES 24                                  // RAM: ~36 bytes per node (864 bytes for 24 nodes)
static const bool     CONFIRM_ON_SINGLE_STRONG_MATCH = false;  // false (safe): a place is only identified as an old one via a known edge
                                                               // or after CONFIRM_STEPS consistent nodes. true: trust one strong unique match
static const uint8_t  CONFIRM_STEPS        = 2;       // consecutive consistent nodes needed to confirm a "possible" match
static const float    SELF_LOOP_MIN_ROT_DEG= 270.0f;  // an edge returning to its own start node must wind around >= this
static const uint8_t  NO_DISCOVERY_LIMIT   = 14;      // node arrivals without anything new => loop recovery
static const uint8_t  VISIT_LIMIT          = 12;      // one node visited this often => loop recovery
#define ROUTE_HISTORY_LEN 32
static const uint8_t  ROUTE_REPEAT_LEN     = 3;       // identical route-step sequence this long, seen twice => loop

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
uint8_t  platformAlgoRequested();              // serial '1' / '2' (0 = none; cleared when read)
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
//  section: imu_mpu (declarations)
// =============================================================================
// imu_mpu.h - MPU driver (V2 only). Only this file pair talks to the IMU.
// TEMPORARY ASSUMPTION: MPU-6050-compatible 6-axis part (gyro + accelerometer), I2C, mounted flat (Z = up).
// NO magnetometer is assumed. Replace the register access if the real part differs.

bool imuInit();
bool imuReadGyroZ(float& dpsClockwise);   // degrees/second, clockwise (turning right) positive
bool imuReadAccelMagnitudeG(float& g);    // |a| in g (stationary check only - cannot correct yaw)

// =============================================================================
//  section: heading_tracker (declarations)
// =============================================================================
// heading_tracker.h - gyro calibration, heading integration, 90-degree snapping, closed-loop turns (V2)
//
// Heading is an UNWRAPPED angle in degrees, 0 = the robot's start orientation, clockwise (right turns) positive.
// Fusion note: an accelerometer cannot observe yaw (gravity is vertical) and no magnetometer is assumed, so
// accelerometer/magnetometer fusion is NOT used for heading. Drift is limited instead by (a) bias calibration at
// start, (b) zero-rate updates every time the robot is stopped, (c) snapping to the nearest 90 degrees at
// nodes/after turns (assumes an orthogonal maze), and (d) reporting accumulated corrections.

enum TurnClass : uint8_t { TURN_OTHER = 0, TURN_ABOUT_90 = 1, TURN_ABOUT_180 = 2 };
struct TurnRecord {
  float prevDeg, newDeg, rotationDeg;   // rotationDeg is signed: + clockwise
  int8_t dir;                           // +1 right/clockwise requested, -1 left
  TurnClass cls;
  bool ok;
};

bool  headingCalibrate();               // stationary robot; false if the gyro is unusable/noisy
void  headingUpdate();                  // integrate one gyro sample (hooked into delayMs via platformSetTickHook)
void  headingZeroRateUpdate();          // call while stopped: refine the bias
float headingDeg();
uint8_t headingQuadrant();              // nearest 90 degrees, 0..3 relative to start (0=start direction, 1=right of it...)
bool  headingSnap();                    // snap to nearest 90 if within tolerance; updates confidence + drift stats
bool  headingConfident();
float headingLastSnapErrorDeg();
float headingDriftTotalDeg();           // sum of all snap corrections (signed)
float headingBiasDps();
bool  headingTurn(int8_t sign, float targetDeg, TurnRecord& rec);   // closed-loop pivot (blocking)
const TurnRecord& headingLastTurn();

// =============================================================================
//  section: maze_memory (declarations)
// =============================================================================
// maze_memory.h - V2 maze graph: nodes = intersections / dead ends, edges = passages between them.
//
// World frame: quadrant 0..3 = start heading, +90, +180, +270 (clockwise). No physical coordinates are claimed.
// Fingerprints are stored in the ROBOT frame (front/left/right/back + heading) and converted to the world frame
// on demand, so the same intersection approached from another direction compares correctly.

enum ExitStatus : uint8_t { EX_UNKNOWN = 0, EX_BLOCKED, EX_UNEXPLORED, EX_EXPLORED };
static const int8_t TO_NONE = -1, TO_PENDING = -2;
enum FpFlags : uint8_t { FPF_BACK_INFERRED = 1, FPF_HEADING_UNSURE = 2 };
enum NodeType : uint8_t { NT_START = 0, NT_JUNCTION = 1, NT_DEAD_END = 2, NT_CORNER = 3 };

struct Fingerprint {
  uint8_t  dist[DIR_COUNT];     // cm, robot frame F,L,R,B (255 = no valid reading)
  uint8_t  st[DIR_COUNT];       // WallState per direction (WS_UNKNOWN / WS_WALL / WS_OPEN)
  uint8_t  hq;                  // heading quadrant when captured
  uint8_t  prevQ;               // previous movement direction (quadrant), 255 = none
  int16_t  headingDeci;         // heading in 0.1 degree
  uint8_t  flags;
};
struct ExitInfo { uint8_t status; int8_t to; uint8_t corners; int8_t netQ; };   // netQ: net turn along the edge in quarter turns (+ = clockwise)
struct Node {
  Fingerprint fp;
  ExitInfo ex[4];               // indexed by WORLD quadrant
  uint8_t visits, type, chain;
  int8_t  alias;                // >=0: merged into that node
  int8_t  hyp;                  // possible-match hypothesis: "I might be this node" (-1 none)
  int8_t  hypPrev;              // previous node in the hypothesis chain
};

void  memReset();
uint8_t memCount();                       // allocated slots (including merged-away ones)
uint8_t memRootCount();                   // distinct nodes after merging
Node& memNode(int8_t id);
int8_t memFind(int8_t id);                // follow alias links
int8_t memNewNode(const Fingerprint& fp, NodeType t);   // -1 when full
void  fpToWorld(const Fingerprint& fp, uint8_t ws[4], uint8_t wd[4]);
uint8_t relToWorld(uint8_t hq, Dir rel);  // quadrant a robot-relative direction points to
void  memInitExits(Node& n);              // exits from the fingerprint (back slot left for the caller)
bool  memReconcile(int8_t id, const Fingerprint& obs);  // false = new observation contradicts stored exits
bool  memMerge(int8_t a, int8_t b);       // alias a -> b ; false (and no change) if contradictory
bool  memMergeMany(const int8_t* a, const int8_t* b, uint8_t n);   // atomic: merge a[i] -> b[i] for all i, or none
int8_t memFirstHopToUnexplored(int8_t from, int8_t* target);   // quadrant of first exit toward nearest unexplored; -1 none
uint8_t memUnexploredCount(int8_t id);
void  memDump();

// =============================================================================
//  section: loop_detection (declarations)
// =============================================================================
// loop_detection.h - fingerprint similarity (rotation aware), arrival identification, route-history loop check (V2)

struct MatchResult { float score; uint8_t rot; float second; };   // rot: rotation of b relative to a (0 = same world frame)
MatchResult fpCompare(const Fingerprint& stored, const Fingerprint& observed, bool headingConfident);

// STRONG = high score, unique among topologically possible nodes, heading trusted, no frame rotation.
// Even a STRONG match is only evidence, never proof (unseen look-alike places may exist) - see maze_smart.cpp.
enum MatchClass : uint8_t { MATCH_NONE = 0, MATCH_POSSIBLE = 1, MATCH_STRONG = 2 };
struct IdentifyResult { MatchClass cls; int8_t node; float score; uint8_t rot; float second; uint8_t candidates; };

// May the node `cand` be the place we just arrived at, coming from `prev` (leaving through its exit) and
// entering `cand` through world quadrant `backQ` (the side we came from)?  Pure topology rule.
bool arrivalTopologyOk(int8_t cand, int8_t prev, uint8_t backQ, float netRotDeg);

// Compare an observation with every stored node and classify the best candidate.
IdentifyResult identifyNode(const Fingerprint& obs, int8_t prev, bool headingConfident, float netRotDeg);

// Route history ("sequence of intersections"), independent of turn counting
void loopHistoryReset();
void loopHistoryAdd(int8_t from, uint8_t exitQ, int8_t to);
bool loopHistoryRepeated();     // the last ROUTE_REPEAT_LEN steps already occurred earlier as a block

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
//  section: maze_smart (declarations)
// =============================================================================
// maze_smart.h - VERSION 2 (SMART) navigation: MPU heading + ultrasonic fingerprints + maze graph.
// Completely independent of maze_original.*; shares only the hardware layer (sensors, motors, platform).

void        smartInit();
void        smartStep();
void        smartHalt();
bool        smartFinished();
const char* smartStateName();
const char* smartOutcome();      // "RUNNING", "EXPLORATION COMPLETE", "STOPPED", or an error text

// ---- optional observer (used by the host tests to compare decisions against simulator ground truth) ----
enum SmartEvent : uint8_t { SEV_START = 1, SEV_NODE_NEW, SEV_NODE_KNOWN_EDGE, SEV_LOOP_CLOSURE, SEV_POSSIBLE_MATCH, SEV_MERGED };
typedef void (*SmartHook)(uint8_t event, int8_t nodeA, int8_t nodeB);
void smartSetHook(SmartHook h);

struct SmartStats {
  uint16_t arrivals, newNodes, knownEdgeArrivals, loopClosures, possibleMatches, merges, backtracks, corners, uturns,
           inconsistencies, recoveries, loopsSuspected;
};
const SmartStats& smartStats();

// =============================================================================
//  section: nav_selector (declarations)
// =============================================================================
// nav_selector.h - the ONLY place that chooses between the two navigation algorithms.
// Exactly one algorithm is active at a time; the other is halted and never touches the motors.

void        navInit(uint8_t algo);        // 1 = ORIGINAL, 2 = SMART
void        navStep();
bool        navFinished();
uint8_t     navActive();
const char* navStateName();
const char* navOutcome();
bool        navSwitch(uint8_t algo);      // only allowed while the active algorithm is stopped / finished

// =============================================================================
//  section: display_font (declarations)
// =============================================================================
// display_font.h - 5x7 ASCII font (codes 32..126), generated by a script, column-major.
// Each glyph is 5 bytes: one byte per column, bit 0 = top pixel row.
#include <stdint.h>
static const uint8_t FONT5X7[95][5] = {
  { 0x00, 0x00, 0x00, 0x00, 0x00 },  //  
  { 0x00, 0x00, 0x5F, 0x00, 0x00 },  // !
  { 0x00, 0x07, 0x00, 0x07, 0x00 },  // "
  { 0x22, 0x7F, 0x22, 0x7F, 0x22 },  // #
  { 0x24, 0x2A, 0x7F, 0x2A, 0x12 },  // $
  { 0x43, 0x73, 0x08, 0x26, 0x61 },  // %
  { 0x36, 0x49, 0x55, 0x22, 0x50 },  // &
  { 0x00, 0x04, 0x03, 0x00, 0x00 },  // '
  { 0x00, 0x1C, 0x22, 0x41, 0x00 },  // (
  { 0x00, 0x41, 0x22, 0x1C, 0x00 },  // )
  { 0x14, 0x08, 0x3E, 0x08, 0x14 },  // *
  { 0x08, 0x08, 0x3E, 0x08, 0x08 },  // +
  { 0x00, 0x40, 0x30, 0x10, 0x00 },  // ,
  { 0x08, 0x08, 0x08, 0x08, 0x08 },  // -
  { 0x00, 0x00, 0x60, 0x60, 0x00 },  // .
  { 0x20, 0x10, 0x08, 0x04, 0x02 },  // /
  { 0x3E, 0x51, 0x49, 0x45, 0x3E },  // 0
  { 0x00, 0x42, 0x7F, 0x40, 0x00 },  // 1
  { 0x42, 0x61, 0x51, 0x49, 0x46 },  // 2
  { 0x21, 0x41, 0x45, 0x4B, 0x31 },  // 3
  { 0x18, 0x14, 0x12, 0x7F, 0x10 },  // 4
  { 0x27, 0x45, 0x45, 0x45, 0x39 },  // 5
  { 0x3C, 0x4A, 0x49, 0x49, 0x30 },  // 6
  { 0x01, 0x71, 0x09, 0x05, 0x03 },  // 7
  { 0x36, 0x49, 0x49, 0x49, 0x36 },  // 8
  { 0x06, 0x49, 0x49, 0x29, 0x1E },  // 9
  { 0x00, 0x00, 0x36, 0x36, 0x00 },  // :
  { 0x00, 0x40, 0x36, 0x16, 0x00 },  // ;
  { 0x08, 0x14, 0x22, 0x41, 0x00 },  // <
  { 0x14, 0x14, 0x14, 0x14, 0x14 },  // =
  { 0x00, 0x41, 0x22, 0x14, 0x08 },  // >
  { 0x02, 0x01, 0x51, 0x09, 0x06 },  // ?
  { 0x3E, 0x41, 0x5D, 0x55, 0x1E },  // @
  { 0x7E, 0x09, 0x09, 0x09, 0x7E },  // A
  { 0x7F, 0x49, 0x49, 0x49, 0x36 },  // B
  { 0x3E, 0x41, 0x41, 0x41, 0x22 },  // C
  { 0x7F, 0x41, 0x41, 0x41, 0x3E },  // D
  { 0x7F, 0x49, 0x49, 0x49, 0x41 },  // E
  { 0x7F, 0x09, 0x09, 0x09, 0x01 },  // F
  { 0x3E, 0x41, 0x49, 0x49, 0x7A },  // G
  { 0x7F, 0x08, 0x08, 0x08, 0x7F },  // H
  { 0x00, 0x41, 0x7F, 0x41, 0x00 },  // I
  { 0x20, 0x40, 0x41, 0x3F, 0x01 },  // J
  { 0x7F, 0x08, 0x14, 0x22, 0x41 },  // K
  { 0x7F, 0x40, 0x40, 0x40, 0x40 },  // L
  { 0x7F, 0x02, 0x0C, 0x02, 0x7F },  // M
  { 0x7F, 0x02, 0x04, 0x08, 0x7F },  // N
  { 0x3E, 0x41, 0x41, 0x41, 0x3E },  // O
  { 0x7F, 0x09, 0x09, 0x09, 0x06 },  // P
  { 0x3E, 0x41, 0x51, 0x21, 0x5E },  // Q
  { 0x7F, 0x09, 0x19, 0x29, 0x46 },  // R
  { 0x46, 0x49, 0x49, 0x49, 0x31 },  // S
  { 0x01, 0x01, 0x7F, 0x01, 0x01 },  // T
  { 0x3F, 0x40, 0x40, 0x40, 0x3F },  // U
  { 0x1F, 0x20, 0x40, 0x20, 0x1F },  // V
  { 0x7F, 0x20, 0x18, 0x20, 0x7F },  // W
  { 0x63, 0x14, 0x08, 0x14, 0x63 },  // X
  { 0x03, 0x04, 0x78, 0x04, 0x03 },  // Y
  { 0x61, 0x51, 0x49, 0x45, 0x43 },  // Z
  { 0x00, 0x7F, 0x41, 0x41, 0x00 },  // [
  { 0x01, 0x06, 0x08, 0x30, 0x40 },  // backslash
  { 0x00, 0x41, 0x41, 0x7F, 0x00 },  // ]
  { 0x04, 0x02, 0x01, 0x02, 0x04 },  // ^
  { 0x40, 0x40, 0x40, 0x40, 0x40 },  // _
  { 0x00, 0x01, 0x02, 0x04, 0x00 },  // `
  { 0x20, 0x54, 0x54, 0x54, 0x78 },  // a
  { 0x7F, 0x44, 0x44, 0x44, 0x38 },  // b
  { 0x38, 0x44, 0x44, 0x44, 0x20 },  // c
  { 0x38, 0x44, 0x44, 0x44, 0x7F },  // d
  { 0x38, 0x54, 0x54, 0x54, 0x18 },  // e
  { 0x08, 0x7E, 0x09, 0x01, 0x02 },  // f
  { 0x08, 0x54, 0x54, 0x54, 0x3C },  // g
  { 0x7F, 0x08, 0x04, 0x04, 0x78 },  // h
  { 0x00, 0x44, 0x7D, 0x40, 0x00 },  // i
  { 0x20, 0x40, 0x44, 0x3D, 0x00 },  // j
  { 0x7F, 0x10, 0x28, 0x44, 0x00 },  // k
  { 0x00, 0x41, 0x7F, 0x40, 0x00 },  // l
  { 0x7C, 0x04, 0x78, 0x04, 0x78 },  // m
  { 0x7C, 0x08, 0x04, 0x04, 0x78 },  // n
  { 0x38, 0x44, 0x44, 0x44, 0x38 },  // o
  { 0x7E, 0x0A, 0x0A, 0x0A, 0x04 },  // p
  { 0x04, 0x0A, 0x0A, 0x0A, 0x7E },  // q
  { 0x7C, 0x08, 0x04, 0x04, 0x08 },  // r
  { 0x48, 0x54, 0x54, 0x54, 0x24 },  // s
  { 0x04, 0x3F, 0x44, 0x40, 0x20 },  // t
  { 0x3C, 0x40, 0x40, 0x20, 0x7C },  // u
  { 0x1C, 0x20, 0x40, 0x20, 0x1C },  // v
  { 0x3C, 0x40, 0x38, 0x40, 0x3C },  // w
  { 0x44, 0x28, 0x10, 0x28, 0x44 },  // x
  { 0x0C, 0x50, 0x50, 0x50, 0x3C },  // y
  { 0x44, 0x64, 0x54, 0x4C, 0x44 },  // z
  { 0x08, 0x3E, 0x00, 0x41, 0x41 },  // {
  { 0x00, 0x00, 0x7F, 0x00, 0x00 },  // |
  { 0x41, 0x49, 0x08, 0x3E, 0x00 },  // }
  { 0x02, 0x01, 0x02, 0x04, 0x02 },  // ~
};

// =============================================================================
//  section: display (declarations)
// =============================================================================
// display.h - 4-pin I2C OLED status screen (SSD1306 128x32 by default), V2 only.
// Pages cycle every few seconds:
//   1. SONAR   front / left / right distance and wall state
//   2. IMU     MPU presence + WHO_AM_I, heading, gyro bias, confidence
//   3. APDS    APDS-9960 presence + ID register
//   4. NAV     algorithm, state, map size, outcome
//   5. LOG     newest log lines (the same text the flash log records)
// Drawing into the frame buffer works in every build (so the PC tests can check layout);
// the I2C push is compiled out in SIMULATION_MODE.

#ifndef DISPLAY_HEIGHT
#define DISPLAY_HEIGHT 32            // 32 for 0.91" 128x32 modules, 64 for 128x64
#endif
#ifndef DISPLAY_I2C_ADDRESS
#define DISPLAY_I2C_ADDRESS 0x3C     // some modules use 0x3D
#endif
#ifndef DISPLAY_SH1106
#define DISPLAY_SH1106 0             // 1 = SH1106 controller (1.3" modules), 0 = SSD1306
#endif

void displayInit();                  // hardware: starts the OLED and checks MPU / APDS presence
void displayService();               // call often: redraws the page when it changes (throttled)
void displayPushLog(const char* text); // one log line for the LOG page (called from data_log)

// =============================================================================
//  section: data_log (code)
// =============================================================================
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// Keep this much flash free for the filesystem itself, never give it to the log.
static const uint32_t RESERVE_BYTES   = 16384;
static const uint32_t FLUSH_EVERY_MS  = 1000;     // at most ~1 s of data can be lost on power loss
static const size_t   LINE_MAX        = 200;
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
  char line[LINE_MAX];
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
    char text[LINE_MAX];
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
//  section: display (code)
// =============================================================================
#include <string.h>
#include <stdio.h>
#if !SIMULATION_MODE
#include <Wire.h>
#endif

static const uint8_t  COLS   = 128;
static const uint8_t  ROWS   = DISPLAY_HEIGHT / 8;   // text rows (8 px each)
static const uint8_t  CHARS  = 21;                   // 6 px per character cell (5 px glyph + 1 gap)
static const uint8_t  PAGES  = 5;
static const uint32_t PAGE_MS = 3000;                // time per page
static const uint32_t REFRESH_MS = 300;              // redraw the live values this often

static uint8_t fb[COLS * (DISPLAY_HEIGHT / 8)];      // page-major: index = (y / 8) * COLS + x

static bool    mpuPresent = false, apdsPresent = false;
static uint8_t mpuWho = 0, apdsId = 0;
static bool    hardwareOk = false;                   // OLED answered the init sequence
static uint8_t page = 0;
static uint32_t pageSince = 0, lastDraw = 0;
static bool    dirty = true;
static char    logLines[3][CHARS + 1];               // newest last
static uint8_t logCount = 0;

// ============================================================ frame buffer and text
static void setPixel(uint8_t x, uint8_t y) {
  if (x >= COLS || y >= DISPLAY_HEIGHT) return;
  fb[(y >> 3) * COLS + x] |= (uint8_t)(1u << (y & 7));
}
static void drawChar(uint8_t row, uint8_t col, char c) {
  if (c < 32 || c > 126) c = '?';
  const uint8_t* g = FONT5X7[c - 32];
  uint8_t x0 = col * 6, y0 = row * 8;
  for (uint8_t x = 0; x < 5; x++)
    for (uint8_t y = 0; y < 7; y++)
      if (g[x] & (1u << y)) setPixel(x0 + x, y0 + y);
}
static void drawLine(uint8_t row, const char* s) {
  if (row >= ROWS) return;
  memset(&fb[row * COLS], 0, COLS);
  for (uint8_t i = 0; i < CHARS && s[i]; i++) drawChar(row, i, s[i]);
}

// ============================================================ pages (text only, layout-testable)
static void renderPage(char lines[][CHARS + 1]) {
  char b[CHARS + 1];
  for (uint8_t r = 0; r < ROWS; r++) lines[r][0] = 0;
  if (page == 0) {                                       // SONAR
    snprintf(lines[0], CHARS + 1, "SONAR (cm)");
    static const char* names[3] = { "F", "L", "R" };
    static const Dir dirs[3]    = { DIR_FRONT, DIR_LEFT, DIR_RIGHT };
    const WallView& v = sensorsView();
    for (uint8_t k = 0; k < 3; k++) {
      Dir d = dirs[k];
      const char* st = v.state[d] == WS_WALL ? "WALL" : (v.state[d] == WS_OPEN ? "OPEN" : "----");
      if (v.distValid[d]) snprintf(b, sizeof b, "%s %6.1f %s", names[k], (double)v.dist[d], st);
      else                snprintf(b, sizeof b, "%s     -- %s", names[k], st);
      snprintf(lines[k + 1], CHARS + 1, "%s", b);
    }
  } else if (page == 1) {                                // IMU
    snprintf(lines[0], CHARS + 1, "MPU6050 0x68");
    if (mpuPresent) snprintf(lines[1], CHARS + 1, "MPU OK  WHO %02X", (unsigned)mpuWho);
    else            snprintf(lines[1], CHARS + 1, "MPU NOT FOUND");
    snprintf(lines[2], CHARS + 1, "hdg %.1f bias %.2f", (double)headingDeg(), (double)headingBiasDps());
    snprintf(lines[3], CHARS + 1, "confident %s", headingConfident() ? "YES" : "NO");
  } else if (page == 2) {                                // APDS
    snprintf(lines[0], CHARS + 1, "APDS-9960 0x39");
    snprintf(lines[1], CHARS + 1, apdsPresent ? "present" : "NOT FOUND");
    if (apdsPresent) snprintf(lines[2], CHARS + 1, "ID 0x%02X %s", (unsigned)apdsId, apdsId == 0xAB ? "OK" : "WRONG");
    else             snprintf(lines[2], CHARS + 1, "ID not read");
    snprintf(lines[3], CHARS + 1, "colour not used yet");
  } else if (page == 3) {                                // NAV
    uint8_t algo = navActive();
    snprintf(lines[0], CHARS + 1, "NAV");
    snprintf(lines[1], CHARS + 1, "algo %d %s", (int)algo, algo == 2 ? "smart" : "original");
    snprintf(lines[2], CHARS + 1, "state %s", navStateName());
    snprintf(lines[3], CHARS + 1, "nodes %d %s", (int)memRootCount(), navOutcome());
  } else {                                               // LOG
    snprintf(lines[0], CHARS + 1, "LOG (newest last)");
    // newest line at the bottom; fewer than 3 lines leave the top rows empty
    for (uint8_t i = 0; i < logCount; i++)
      snprintf(lines[1 + (3 - logCount) + i], CHARS + 1, "%s", logLines[i]);
  }
}

static void drawPage() {
  char lines[8][CHARS + 1];
  renderPage(lines);
  for (uint8_t r = 0; r < ROWS; r++) drawLine(r, lines[r]);
}

// ============================================================ OLED I2C (hardware only)
#if !SIMULATION_MODE
static const uint8_t OLED_CONTROL_CMD  = 0x00;
static const uint8_t OLED_CONTROL_DATA = 0x40;
static const uint8_t OLED_COL_OFFSET   = DISPLAY_SH1106 ? 2 : 0;   // SH1106 has 132 columns, the image starts at 2

static bool oledCmd(uint8_t c) {
  Wire.beginTransmission(DISPLAY_I2C_ADDRESS); Wire.write(OLED_CONTROL_CMD); Wire.write(c);
  return Wire.endTransmission() == 0;
}
static bool oledInitChip() {
  static const uint8_t init[] = {
    0xAE,                                   // display off
    0xD5, 0x80,                             // clock divide
    0xA8, (uint8_t)(DISPLAY_HEIGHT - 1),    // multiplex ratio
    0xD3, 0x00,                             // display offset
    0x40,                                   // start line 0
    0x8D, 0x14,                             // charge pump on (SSD1306)
    0xA1, 0xC8,                             // segment / COM scan direction
    0xDA, (uint8_t)(DISPLAY_HEIGHT == 64 ? 0x12 : 0x02),   // COM pins
    0x81, 0xCF,                             // contrast
    0xD9, 0xF1,                             // pre-charge
    0xDB, 0x40,                             // VCOMH
    0xA4, 0xA6,                             // follow RAM, normal (not inverted)
    0xAF                                    // display on
  };
  for (uint8_t i = 0; i < sizeof init; i++) if (!oledCmd(init[i])) return false;
  return true;
}
static void oledPush() {
  for (uint8_t p = 0; p < ROWS; p++) {
    oledCmd((uint8_t)(0xB0 | p));                                   // page address
    oledCmd((uint8_t)(0x00 | (OLED_COL_OFFSET & 0x0F)));            // column low
    oledCmd((uint8_t)(0x10 | (OLED_COL_OFFSET >> 4)));              // column high
    for (uint8_t x = 0; x < COLS; x += 16) {
      Wire.beginTransmission(DISPLAY_I2C_ADDRESS); Wire.write(OLED_CONTROL_DATA);
      for (uint8_t i = 0; i < 16; i++) Wire.write(fb[p * COLS + x + i]);
      Wire.endTransmission();
    }
  }
}
static bool i2cHas(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }
static bool i2cRead1(uint8_t addr, uint8_t reg, uint8_t* out) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 1) != 1) return false;
  *out = Wire.read();
  return true;
}
#endif

// ============================================================ public API
void displayInit() {
#if !SIMULATION_MODE
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  mpuPresent  = i2cRead1(IMU_I2C_ADDRESS, 0x75, &mpuWho);            // WHO_AM_I
  apdsPresent = i2cHas(APDS9960_I2C_ADDRESS);
  if (apdsPresent) i2cRead1(APDS9960_I2C_ADDRESS, 0x92, &apdsId);     // APDS ID register
  hardwareOk = oledInitChip();
#endif
  memset(fb, 0, sizeof fb);
  logCount = 0;
  pageSince = lastDraw = nowMs();
  dirty = true;
}

void displayService() {
  uint32_t now = nowMs();
  if (now - pageSince >= PAGE_MS) { page = (uint8_t)((page + 1) % PAGES); pageSince = now; dirty = true; }
  if (now - lastDraw >= REFRESH_MS) dirty = true;
  if (!dirty) return;
  dirty = false; lastDraw = now;
  drawPage();
#if !SIMULATION_MODE
  if (hardwareOk) oledPush();
#endif
}

void displayPushLog(const char* text) {
  if (logCount < 3) {
    snprintf(logLines[logCount], CHARS + 1, "%s", text);
    logCount++;
  } else {
    memmove(logLines[0], logLines[1], sizeof logLines[0] * 2);
    snprintf(logLines[2], CHARS + 1, "%s", text);
  }
  if (page == 4) dirty = true;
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
static uint8_t algoReq = 0;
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
uint8_t platformAlgoRequested() { uint8_t a = algoReq; algoReq = 0; return a; }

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
    else if (c == '1') algoReq = 1;
    else if (c == '2') algoReq = 2;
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
//  section: imu_mpu (code)
// =============================================================================
#if !SIMULATION_MODE
#include <Wire.h>
static bool wr(uint8_t reg, uint8_t val) { Wire.beginTransmission(IMU_I2C_ADDRESS); Wire.write(reg); Wire.write(val); return Wire.endTransmission() == 0; }
static bool rd(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(IMU_I2C_ADDRESS); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)IMU_I2C_ADDRESS, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
#endif

bool imuInit() {
#if SIMULATION_MODE
  return true;
#else
  Wire.begin(); Wire.setClock(400000);
  uint8_t who = 0;
  if (!rd(0x75, &who, 1)) return false;           // WHO_AM_I: reachable?  (value differs between MPU variants - not checked)
  return wr(0x6B, 0x00)                            // wake up
      && wr(0x1B, 0x00)                            // gyro full scale +/-250 deg/s -> 131 LSB per deg/s
      && wr(0x1C, 0x00)                            // accel +/-2 g -> 16384 LSB per g
      && wr(0x1A, 0x03);                           // digital low-pass ~44 Hz
#endif
}

bool imuReadGyroZ(float& dps) {
#if SIMULATION_MODE
  return simReadGyroZ(dps);
#else
  uint8_t b[2];
  if (!rd(0x47, b, 2)) return false;               // GYRO_ZOUT
  int16_t raw = (int16_t)((b[0] << 8) | b[1]);
  dps = IMU_YAW_AXIS_SIGN * (raw / 131.0f);
  return true;
#endif
}

bool imuReadAccelMagnitudeG(float& g) {
#if SIMULATION_MODE
  g = 1.0f; return true;
#else
  uint8_t b[6];
  if (!rd(0x3B, b, 6)) return false;
  float ax = (int16_t)((b[0] << 8) | b[1]) / 16384.0f, ay = (int16_t)((b[2] << 8) | b[3]) / 16384.0f, az = (int16_t)((b[4] << 8) | b[5]) / 16384.0f;
  g = sqrtf(ax * ax + ay * ay + az * az); return true;
#endif
}

// =============================================================================
//  section: heading_tracker (code)
// =============================================================================
static uint32_t gyroSampleCount = 0;   // for LOG_GYRO_EVERY_N decimation

static float heading = 0, bias = 0, rateF = 0, driftTotal = 0, lastSnapErr = 0;
static bool calibrated = false, confident = false;
static uint32_t lastUs = 0;
static TurnRecord lastTurn;

float headingDeg() { return heading; }
float headingBiasDps() { return bias; }
float headingDriftTotalDeg() { return driftTotal; }
float headingLastSnapErrorDeg() { return lastSnapErr; }
bool  headingConfident() { return calibrated && confident; }
const TurnRecord& headingLastTurn() { return lastTurn; }

uint8_t headingQuadrant() { return (uint8_t)(((int)floorf(heading / 90.0f + 0.5f)) & 3); }

// ---------------------------------------------------------------- calibration
bool headingCalibrate() {
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    double sum = 0, sum2 = 0; uint16_t n = 0;
    for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++) {
      float g; if (imuReadGyroZ(g)) { sum += g; sum2 += (double)g * g; n++; }
      delayMs(2);
    }
    if (n < GYRO_CAL_SAMPLES / 2) continue;
    float mean = (float)(sum / n), var = (float)(sum2 / n - (double)mean * mean);
    float sd = sqrtf(var > 0 ? var : 0);
    float accG = 1.0f; imuReadAccelMagnitudeG(accG);                   // sanity: stationary and upright
    if (sd > GYRO_CAL_MAX_STD_DPS || fabsf(accG - 1.0f) > 0.25f) { Serial.println(F("GYRO CAL: robot not stationary, retrying")); continue; }
    bias = mean; heading = 0; rateF = 0; driftTotal = 0; lastSnapErr = 0;
    lastUs = nowUs(); calibrated = true; confident = true;
    Serial.print(F("GYRO CAL OK: bias=")); Serial.print(bias, 3); Serial.print(F(" dps, noise sd=")); Serial.println(sd, 3);
    logLine("GYRO_CAL", "ok bias=%.4f sd=%.4f accel_g=%.3f", bias, sd, accG);
    return true;
  }
  calibrated = false; confident = false;
  return false;
}

// ---------------------------------------------------------------- integration
void headingUpdate() {
  if (!calibrated) return;
  uint32_t now = nowUs(); float dt = (now - lastUs) * 1e-6f;
  if (dt <= 0) return;
  lastUs = now;
  float g;
  if (!imuReadGyroZ(g)) { confident = false; return; }                 // missed sample: heading no longer trusted
  float r = g - bias;
  rateF += GYRO_FILTER_ALPHA * (r - rateF);                            // light low-pass
  float use = (fabsf(rateF) < GYRO_DEADBAND_DPS) ? 0.0f : rateF;       // deadband
  heading += use * dt;
  if (++gyroSampleCount % LOG_GYRO_EVERY_N == 0)                       // raw gyro dps and integrated heading
    logLine("GYRO", "raw=%.2f hdg=%.2f", g, heading);
}

void headingZeroRateUpdate() {                                         // zero-velocity update while stopped
  if (!calibrated) return;
  double sum = 0, sum2 = 0; uint8_t n = 0;
  for (uint8_t i = 0; i < 40; i++) { float g; if (imuReadGyroZ(g)) { sum += g; sum2 += (double)g * g; n++; } delayMs(2); }
  if (n < 20) return;
  float mean = (float)(sum / n), var = (float)(sum2 / n - (double)mean * mean);
  if (sqrtf(var > 0 ? var : 0) > GYRO_CAL_MAX_STD_DPS) return;         // not really stationary: ignore
  if (fabsf(mean - bias) > 3.0f) return;                               // implausible jump: ignore
  bias += GYRO_ZUPT_BLEND * (mean - bias);
  logLine("ZUPT", "stopped mean=%.4f bias=%.4f", mean, bias);
}

// ---------------------------------------------------------------- snapping / drift
bool headingSnap() {
  float q = floorf(heading / 90.0f + 0.5f);
  float err = heading - q * 90.0f;
  if (fabsf(err) <= HEADING_SNAP_TOL_DEG) {
    if (fabsf(err) > DRIFT_WARN_DEG * 0.5f) { Serial.print(F("HEADING: large snap correction ")); Serial.println(err, 1); }
    driftTotal += err; lastSnapErr = err; heading = q * 90.0f;
    confident = fabsf(err) <= HEADING_CONF_TOL_DEG;
    logLine("SNAP", "ok err=%.2f hdg=%.1f confident=%d", err, heading, (int)confident);
    return true;
  }
  lastSnapErr = err; confident = false;                                // far from any axis: do NOT force it
  Serial.print(F("HEADING UNCERTAIN: off-axis by ")); Serial.print(err, 1); Serial.println(F(" deg"));
  logLine("SNAP", "uncertain off_axis=%.2f hdg=%.1f", err, heading);
  return false;
}

// ---------------------------------------------------------------- closed-loop turn
static TurnClass classify(float rot) {
  float a = fabsf(rot);
  if (fabsf(a - 90.0f) <= TURN_CLASS_90_TOL) return TURN_ABOUT_90;
  if (fabsf(a - 180.0f) <= TURN_CLASS_180_TOL) return TURN_ABOUT_180;
  return TURN_OTHER;
}

bool headingTurn(int8_t sign, float target, TurnRecord& rec) {
  motorStop(); delayMs(MOTOR_SETTLE_MS);
  float start = heading; rec.prevDeg = start; rec.dir = sign; rec.ok = true;
  logLine("TURN_START", "dir=%d target=%.1f from_hdg=%.2f", (int)sign, target, start);
  uint32_t t0 = nowMs(), timeout = 2500 + (uint32_t)(target * 25.0f);
  // phase 1: fast, then fine speed, stop slightly early
  while (true) {
    if (emergencyStopLatched()) { rec.ok = false; break; }
    float rotated = (heading - start) * sign, remaining = target - rotated;
    if (remaining <= TURN_STOP_LEAD_DEG) break;
    if (nowMs() - t0 > timeout) { rec.ok = false; break; }
    motorPivot(sign, remaining > TURN_SLOWDOWN_DEG ? TURN_SPEED_PCT : TURN_FINE_SPEED_PCT);
    delayMs(2);
  }
  motorStop(); delayMs(MOTOR_SETTLE_MS);
  // phase 2: fine correction passes (either direction) until within tolerance
  for (uint8_t pass = 0; pass < TURN_FINE_PASSES && rec.ok && !emergencyStopLatched(); pass++) {
    float err = target - (heading - start) * sign;                     // + : under-rotated
    if (fabsf(err) <= TURN_TOLERANCE_DEG) break;
    int8_t s = err > 0 ? sign : -sign; uint32_t t1 = nowMs();
    while (fabsf(target - (heading - start) * sign) > TURN_TOLERANCE_DEG * 0.5f && nowMs() - t1 < 1500 && !emergencyStopLatched()) {
      float e2 = target - (heading - start) * sign;
      if ((e2 > 0) != (err > 0)) break;                                // crossed the target
      motorPivot(s, TURN_FINE_SPEED_PCT); delayMs(2);
    }
    motorStop(); delayMs(MOTOR_SETTLE_MS);
  }
  rec.newDeg = heading; rec.rotationDeg = heading - start; rec.cls = classify(rec.rotationDeg);
  if (fabsf(target - rec.rotationDeg * sign) > TURN_TOLERANCE_DEG * 2.0f) rec.ok = false;
  lastTurn = rec;
  logLine("TURN_END", "dir=%d target=%.1f rot=%.2f new_hdg=%.2f ok=%d cls=%d",
          (int)rec.dir, target, rec.rotationDeg, rec.newDeg, (int)rec.ok, (int)rec.cls);
  Serial.print(F("TURN RECORD: prev=")); Serial.print(rec.prevDeg, 1); Serial.print(F(" new=")); Serial.print(rec.newDeg, 1);
  Serial.print(F(" rot=")); Serial.print(rec.rotationDeg, 1); Serial.print(rec.dir > 0 ? F(" RIGHT ") : F(" LEFT "));
  Serial.println(rec.cls == TURN_ABOUT_90 ? F("~90") : (rec.cls == TURN_ABOUT_180 ? F("~180") : F("OTHER ANGLE")));
  return rec.ok && !emergencyStopLatched();
}

// =============================================================================
//  section: maze_memory (code)
// =============================================================================
static Node nodes[MAX_NODES];
static uint8_t count = 0;

void memReset() { count = 0; }
uint8_t memCount() { return count; }
Node& memNode(int8_t id) { return nodes[id]; }
int8_t memFind(int8_t id) { while (id >= 0 && nodes[id].alias >= 0) id = nodes[id].alias; return id; }
uint8_t memRootCount() { uint8_t n = 0; for (uint8_t i = 0; i < count; i++) if (nodes[i].alias < 0) n++; return n; }

uint8_t relToWorld(uint8_t hq, Dir rel) {
  static const uint8_t off[4] = { 0, 3, 1, 2 };            // F, L, R, B
  return (hq + off[rel]) & 3;
}

void fpToWorld(const Fingerprint& fp, uint8_t ws[4], uint8_t wd[4]) {
  for (uint8_t q = 0; q < 4; q++) { ws[q] = WS_UNKNOWN; wd[q] = 255; }
  for (uint8_t d = 0; d < DIR_COUNT; d++) { uint8_t q = relToWorld(fp.hq, (Dir)d); ws[q] = fp.st[d]; wd[q] = fp.dist[d]; }
}

int8_t memNewNode(const Fingerprint& fp, NodeType t) {
  if (count >= MAX_NODES) return -1;
  Node& n = nodes[count];
  n.fp = fp; n.visits = 0; n.type = t; n.chain = 0; n.alias = -1; n.hyp = -1; n.hypPrev = -1;
  for (uint8_t q = 0; q < 4; q++) { n.ex[q].status = EX_UNKNOWN; n.ex[q].to = TO_NONE; n.ex[q].corners = 0; n.ex[q].netQ = 0; }
  memInitExits(n);
  return (int8_t)count++;
}

void memInitExits(Node& n) {
  uint8_t ws[4], wd[4]; fpToWorld(n.fp, ws, wd);
  for (uint8_t q = 0; q < 4; q++) {
    if (n.ex[q].status != EX_UNKNOWN) continue;
    n.ex[q].status = ws[q] == WS_WALL ? EX_BLOCKED : (ws[q] == WS_OPEN ? EX_UNEXPLORED : EX_UNKNOWN);
  }
}

bool memReconcile(int8_t id, const Fingerprint& obs) {
  Node& n = nodes[memFind(id)]; uint8_t ws[4], wd[4]; fpToWorld(obs, ws, wd);
  bool ok = true;
  for (uint8_t q = 0; q < 4; q++) {
    ExitInfo& e = n.ex[q];
    if (ws[q] == WS_UNKNOWN) continue;
    if (e.status == EX_UNKNOWN) e.status = ws[q] == WS_WALL ? EX_BLOCKED : EX_UNEXPLORED;
    else if (e.status == EX_BLOCKED && ws[q] == WS_OPEN) ok = false;
    else if ((e.status == EX_UNEXPLORED || e.status == EX_EXPLORED) && ws[q] == WS_WALL) ok = false;
  }
  return ok;
}

bool memMergeMany(const int8_t* a, const int8_t* b, uint8_t n) {
  // Atomic: all pairs are merged together or none is. Aliases are set first so that exits which lead to
  // nodes that are themselves being merged compare as equal (needed for hypothesis chains).
  int8_t ra[8], rb[8]; bool did[8];
  if (n > 8) return false;
  for (uint8_t i = 0; i < n; i++) { ra[i] = memFind(a[i]); rb[i] = memFind(b[i]); did[i] = false; }
  for (uint8_t i = 0; i < n; i++) {
    if (memFind(ra[i]) == memFind(rb[i])) continue;
    int8_t x = memFind(ra[i]), y = memFind(rb[i]);
    nodes[x].alias = y; ra[i] = x; rb[i] = y; did[i] = true;
  }
  bool ok = true;
  for (uint8_t i = 0; i < n && ok; i++) {
    if (!did[i]) continue;
    const Node &A = nodes[ra[i]], &B = nodes[memFind(rb[i])];
    for (uint8_t q = 0; q < 4 && ok; q++) {
      const ExitInfo &x = A.ex[q], &y = B.ex[q];
      bool xo = x.status == EX_UNEXPLORED || x.status == EX_EXPLORED, yo = y.status == EX_UNEXPLORED || y.status == EX_EXPLORED;
      if ((x.status == EX_BLOCKED && yo) || (y.status == EX_BLOCKED && xo)) ok = false;
      else if (x.status == EX_EXPLORED && y.status == EX_EXPLORED && x.to >= 0 && y.to >= 0 && memFind(x.to) != memFind(y.to)) ok = false;
    }
  }
  if (!ok) { for (uint8_t i = 0; i < n; i++) if (did[i]) nodes[ra[i]].alias = -1; return false; }
  for (uint8_t i = 0; i < n; i++) {
    if (!did[i]) continue;
    Node& A = nodes[ra[i]]; Node& B = nodes[memFind(rb[i])];
    for (uint8_t q = 0; q < 4; q++) {
      const ExitInfo x = A.ex[q]; ExitInfo& y = B.ex[q];
      if (x.status == EX_EXPLORED) { if (y.status != EX_EXPLORED) y = x; else if (y.to < 0) y.to = x.to; }
      else if (y.status == EX_UNKNOWN) y.status = x.status;
    }
    B.visits += A.visits; A.hyp = -1; A.hypPrev = -1;
    if (B.hyp == ra[i]) B.hyp = -1;
  }
  return true;
}
bool memMerge(int8_t a, int8_t b) { return memMergeMany(&a, &b, 1); }

uint8_t memUnexploredCount(int8_t id) {
  Node& n = nodes[memFind(id)]; uint8_t c = 0;
  for (uint8_t q = 0; q < 4; q++) if (n.ex[q].status == EX_UNEXPLORED) c++;
  return c;
}

// Breadth-first search over explored edges to the nearest OTHER node that still has an unexplored exit.
int8_t memFirstHopToUnexplored(int8_t from, int8_t* target) {
  from = memFind(from);
  int8_t firstHop[MAX_NODES], queue[MAX_NODES]; bool seen[MAX_NODES];
  for (uint8_t i = 0; i < MAX_NODES; i++) { seen[i] = false; firstHop[i] = -1; }
  uint8_t qh = 0, qt = 0; queue[qt++] = from; seen[from] = true;
  while (qh < qt) {
    int8_t u = queue[qh++];
    if (u != from && memUnexploredCount(u) > 0) { if (target) *target = u; return firstHop[u]; }
    for (uint8_t q = 0; q < 4; q++) {
      const ExitInfo& e = nodes[u].ex[q];
      if (e.status != EX_EXPLORED || e.to < 0) continue;
      int8_t v = memFind(e.to);
      if (v < 0 || seen[v]) continue;
      seen[v] = true; firstHop[v] = (u == from) ? (int8_t)q : firstHop[u]; queue[qt++] = v;
    }
  }
  return -1;
}

void memDump() {
  static const char* sN[] = { "?", "X", "o", "E" };
  Serial.println(F("--- MAZE GRAPH ---"));
  for (uint8_t i = 0; i < count; i++) {
    const Node& n = nodes[i];
    Serial.print(F("node ")); Serial.print((int)i);
    if (n.alias >= 0) { Serial.print(F(" -> merged into ")); Serial.println((int)n.alias); continue; }
    Serial.print(n.type == NT_START ? F(" START") : (n.type == NT_DEAD_END ? F(" DEADEND") : (n.type == NT_CORNER ? F(" CORNER") : F(" JUNCTION"))));
    Serial.print(F(" visits=")); Serial.print((int)n.visits); Serial.print(F(" exits[N,E,S,W rel.start]="));
    for (uint8_t q = 0; q < 4; q++) {
      Serial.print(sN[n.ex[q].status]);
      if (n.ex[q].status == EX_EXPLORED && n.ex[q].to >= 0) { Serial.print('>'); Serial.print((int)memFind(n.ex[q].to)); }
      Serial.print(' ');
    }
    Serial.println();
  }
}

// =============================================================================
//  section: loop_detection (code)
// =============================================================================
// ------------------------------------------------------------------ similarity
// Compare slot i of A with slot (i+rot) of B in the WORLD frame.
//  * the blocked/open pattern must agree on every slot that both sides measured (hard gate)
//  * wall distances only matter where BOTH are walls, and differences up to FP_DIST_FREE_CM are ignored
//    because the stopping position varies; open directions are never compared by distance
static float compareAtRot(const uint8_t* wsA, const uint8_t* wdA, const uint8_t* wsB, const uint8_t* wdB, uint8_t rot) {
  uint8_t comparable = 0, unknownPairs = 0, wallPairs = 0; float closeness = 0;
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t j = (i + rot) & 3;
    bool ka = wsA[i] != WS_UNKNOWN, kb = wsB[j] != WS_UNKNOWN;
    if (!ka || !kb) { unknownPairs++; continue; }
    comparable++;
    if (wsA[i] != wsB[j]) return 0.0f;
    if (wsA[i] == WS_WALL && wdA[i] != 255 && wdB[j] != 255) {
      wallPairs++;
      float diff = fabsf((float)wdA[i] - (float)wdB[j]);
      float c = 1.0f - (diff - FP_DIST_FREE_CM) / (FP_DIST_TOL_CM - FP_DIST_FREE_CM);
      closeness += c > 1 ? 1 : (c < 0 ? 0 : c);
    }
  }
  if (comparable < FP_MIN_COMPARABLE) return 0.0f;
  float dist = wallPairs ? closeness / wallPairs : 1.0f;
  float s = FP_W_PATTERN + FP_W_DIST * dist - FP_UNKNOWN_PENALTY * unknownPairs;
  return s < 0 ? 0 : s;
}

MatchResult fpCompare(const Fingerprint& a, const Fingerprint& b, bool hc) {
  uint8_t wsA[4], wdA[4], wsB[4], wdB[4];
  fpToWorld(a, wsA, wdA); fpToWorld(b, wsB, wdB);
  MatchResult r; r.score = -1; r.second = -1; r.rot = 0;
  for (uint8_t rot = 0; rot < 4; rot++) {
    float s = compareAtRot(wsA, wdA, wsB, wdB, rot);
    if (s > 0 && rot != 0) s = hc ? 0.0f : s - FP_ROT_PENALTY_UNSURE;   // rotated match = the two headings disagree:
                                                                        // impossible if the gyro heading is trusted
    if (s > r.score) { r.second = r.score; r.score = s; r.rot = rot; }
    else if (s > r.second) r.second = s;
  }
  if (r.score < 0) r.score = 0;
  if (r.second < 0) r.second = 0;
  return r;
}

// ------------------------------------------------------------------ topology rule
bool arrivalTopologyOk(int8_t cand, int8_t prev, uint8_t backQ, float netRot) {
  cand = memFind(cand); prev = memFind(prev);
  const ExitInfo& be = memNode(cand).ex[backQ];
  if (be.status == EX_BLOCKED) return false;                          // we just walked in through it
  if (be.status == EX_EXPLORED) {                                      // already used: must lead back to where we came from
    if (be.to < 0 || memFind(be.to) != prev) return false;
  }
  if (cand == prev && fabsf(netRot) < SELF_LOOP_MIN_ROT_DEG) return false;   // an edge back to its own node must wind around
  return true;
}

IdentifyResult identifyNode(const Fingerprint& obs, int8_t prev, bool hc, float netRot) {
  IdentifyResult res; res.cls = MATCH_NONE; res.node = -1; res.score = 0; res.rot = 0; res.second = 0; res.candidates = 0;
  uint8_t backQ = (obs.hq + 2) & 3;
  float best = -1, second = -1; int8_t bestId = -1; uint8_t bestRot = 0;
  for (uint8_t i = 0; i < memCount(); i++) {
    if (memNode(i).alias >= 0) continue;
    MatchResult m = fpCompare(memNode(i).fp, obs, hc);
    if (m.score < FP_POSSIBLE_THRESH) continue;
    if (!arrivalTopologyOk(i, prev, backQ, netRot)) continue;
    res.candidates++;
    if (m.score > best) { second = best; best = m.score; bestId = i; bestRot = m.rot; }
    else if (m.score > second) second = m.score;
  }
  if (bestId < 0) return res;
  res.node = bestId; res.score = best; res.rot = bestRot; res.second = second < 0 ? 0 : second;
  bool unique = (second < 0) || (best - second >= FP_AMBIG_MARGIN);
  // STRONG needs every one of: strong score, unique among topologically possible nodes,
  // trusted heading, and no rotation between the two frames.
  res.cls = (best >= FP_MATCH_THRESH && unique && hc && bestRot == 0) ? MATCH_STRONG : MATCH_POSSIBLE;
  return res;
}

// ------------------------------------------------------------------ route history
struct RouteStep { int8_t from, to; uint8_t q; };
static RouteStep hist[ROUTE_HISTORY_LEN];
static uint8_t histN = 0;

void loopHistoryReset() { histN = 0; }
void loopHistoryAdd(int8_t from, uint8_t q, int8_t to) {
  if (histN == ROUTE_HISTORY_LEN) { for (uint8_t i = 1; i < histN; i++) hist[i - 1] = hist[i]; histN--; }
  hist[histN].from = memFind(from); hist[histN].q = q; hist[histN].to = memFind(to); histN++;
}
bool loopHistoryRepeated() {
  if (histN < 2 * ROUTE_REPEAT_LEN) return false;
  uint8_t L = ROUTE_REPEAT_LEN, tail = histN - L;
  for (int s = tail - 1; s >= 0; s--) {                                // earlier occurrence of the same block?
    bool same = true;
    for (uint8_t k = 0; k < L && same; k++) {
      const RouteStep &a = hist[s + k], &b = hist[tail + k];
      same = memFind(a.from) == memFind(b.from) && a.q == b.q && memFind(a.to) == memFind(b.to);
    }
    if (same) return true;
  }
  return false;
}

// =============================================================================
//  section: maze_original (code)
// =============================================================================
namespace v1impl {   // V1 code, text unchanged; only wrapped so its private names cannot collide with V2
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
}  // namespace v1impl
void origInit() { v1impl::origInit(); }
void origStep() { v1impl::origStep(); }
void origHalt() { v1impl::origHalt(); }
bool origFinished() { return v1impl::origFinished(); }
const char* origStateName() { return v1impl::origStateName(); }
const char* origOutcome() { return v1impl::origOutcome(); }

// =============================================================================
//  section: maze_smart (code)
// =============================================================================
// =============================================================================
//  maze_smart.cpp - VERSION 2 (SMART maze solver)
//
//  Idea: treat the maze as a graph. Straight corridors are edges; junctions, corners and dead ends are nodes.
//  At every node the robot stops, takes a multi-sample ultrasonic fingerprint, stores the gyro heading,
//  and asks "have I been here before?" (rotation-aware fingerprint match + graph consistency).
//  It then explores UNEXPLORED exits first (right-hand preference) and, when a node is finished,
//  backtracks along explored edges to the nearest node that still has an unexplored exit.
//
//  Honest limits: no wheel encoders => no distances, no metric coordinates. Corridors are assumed to meet
//  at ~90 degrees (heading is snapped to multiples of 90). Location recognition is topological and can be
//  wrong in perfectly periodic mazes; uncertain matches are kept as "possible" and only merged after
//  CONFIRM_STEPS consecutive consistent nodes, or when loop recovery has to force a decision.
// =============================================================================

enum SmState : uint8_t { SM_INITIALISING, SM_FOLLOWING, SM_ARRIVED, SM_TURNING, SM_BACKTRACKING, SM_RECOVERY,
                         SM_COMPLETE, SM_ERROR, SM_STOPPED };
struct SideTrk { bool armed, active, confirmed; uint32_t startMs; };

static SmState st = SM_INITIALISING;
static SideTrk trk[2];                         // 0 = left, 1 = right
static int8_t  curNode = -1, departNode = -1;
static uint8_t departQ = 0, edgeCorners = 0;
static float   departHeading = 0;
static uint32_t edgeMoveMs = 0, lastTickMs = 0;
static uint16_t noDiscovery = 0;
static bool    backtracking = false, estopHandled = false;
static uint8_t frontInvalidTicks = 0;
static const char* outcome = "RUNNING";
static SmartStats stats;
static SmartHook hook = 0;
static const bool PREFER_LEFT = (NAV_PREFER_LEFT != 0);

void smartSetHook(SmartHook h) { hook = h; }
const SmartStats& smartStats() { return stats; }
bool smartFinished() { return st == SM_COMPLETE || st == SM_ERROR || st == SM_STOPPED; }
const char* smartOutcome() { return outcome; }
const char* smartStateName() {
  switch (st) {
    case SM_INITIALISING: return "INITIALISING"; case SM_FOLLOWING: return backtracking ? "BACKTRACKING" : "FOLLOWING";
    case SM_ARRIVED: return "ARRIVED_AT_NODE"; case SM_TURNING: return "TURNING"; case SM_BACKTRACKING: return "BACKTRACKING";
    case SM_RECOVERY: return "LOOP_RECOVERY"; case SM_COMPLETE: return "COMPLETE"; case SM_ERROR: return "ERROR"; default: return "STOPPED";
  }
}
static void emit(uint8_t ev, int8_t a, int8_t b) {
  logLine("EVENT", "sev=%d a=%d b=%d", (int)ev, (int)a, (int)b);     // every node / match / merge event
  if (hook) hook(ev, a, b);
}

static void enterError(const char* msg) {
  motorStop(); outcome = msg; st = SM_ERROR;
  Serial.print(F("ERROR: ")); Serial.println(msg);
  logLine("ERROR", "%s", msg);
}
static void setState(SmState s) { if (emergencyStopLatched() && s != SM_STOPPED && s != SM_INITIALISING) return; st = s; }

// ------------------------------------------------------------------ printing helpers
static void printWs(uint8_t s) { Serial.print(s == WS_WALL ? F("BLOCKED") : (s == WS_OPEN ? F("OPEN") : F("UNKNOWN"))); }
static void printFp(const Fingerprint& fp) {
  static const char* nm[4] = { "FRONT", "LEFT", "RIGHT", "BACK" };
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    Serial.print(nm[d]); Serial.print(F(": ")); printWs(fp.st[d]);
    if (fp.dist[d] != 255) { Serial.print(F(" (")); Serial.print((int)fp.dist[d]); Serial.print(F(" cm)")); }
    if (d == DIR_BACK && (fp.flags & FPF_BACK_INFERRED)) Serial.print(F(" [inferred: where we came from]"));
    Serial.println();
  }
  Serial.print(F("HEADING: ")); Serial.print(fp.headingDeci / 10.0f, 1); Serial.print(F(" deg  facing quadrant ")); Serial.println((int)fp.hq);
}

// ------------------------------------------------------------------ side-opening trackers (TIME based)
static void disarmOpenSides() {
  for (uint8_t i = 0; i < 2; i++) {
    trk[i].active = trk[i].confirmed = false;
    trk[i].armed = sensorsView().state[i == 0 ? DIR_LEFT : DIR_RIGHT] != WS_OPEN;   // the opening we stand in is not new
  }
}
static void updateTrackers(const WallView& v, uint32_t now) {
  for (uint8_t i = 0; i < 2; i++) {
    WallState s = v.state[i == 0 ? DIR_LEFT : DIR_RIGHT]; SideTrk& t = trk[i];
    if (s == WS_OPEN) {
      if (!t.armed) continue;
      if (!t.active) { t.active = true; t.startMs = now; }
      if (now - t.startMs >= OPENING_MIN_TIME_MS) t.confirmed = true;
    } else { t.active = t.confirmed = false; if (s == WS_WALL) t.armed = true; }
  }
}
static void resumeFollowing() {            // after any stop/turn: refill the sensor window, then drive on
  sensorsFlush(); sensorsFillWindow(); disarmOpenSides();
  frontInvalidTicks = 0; lastTickMs = nowMs(); setState(SM_FOLLOWING);
}

// ------------------------------------------------------------------ fingerprint capture
static Fingerprint buildFingerprint(const WallView& v) {
  Fingerprint fp; memset(&fp, 0, sizeof(fp));
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    fp.st[d] = v.state[d];
    fp.dist[d] = v.distValid[d] ? (uint8_t)(v.dist[d] > 254 ? 254 : v.dist[d]) : 255;
  }
  if (!SENSOR_CFG[DIR_BACK].installed) {                      // no rear sensor: the side we arrived from is open by construction
    if (departNode >= 0) { fp.st[DIR_BACK] = WS_OPEN; fp.dist[DIR_BACK] = 255; fp.flags |= FPF_BACK_INFERRED; }
    else fp.st[DIR_BACK] = WS_UNKNOWN;
  }
  fp.hq = headingQuadrant(); fp.prevQ = departNode >= 0 ? departQ : 255; fp.headingDeci = (int16_t)(headingDeg() * 10.0f);
  if (!headingConfident()) fp.flags |= FPF_HEADING_UNSURE;
  return fp;
}

// ------------------------------------------------------------------ turning
static bool doTurn(int8_t sign, float deg) {
  setState(SM_TURNING);
  TurnRecord rec;
  bool ok = headingTurn(sign, deg, rec);
  if (!ok) { if (emergencyStopLatched()) setState(SM_STOPPED); else enterError("gyro turn failed (timeout / not reached)"); return false; }
  headingSnap();
  return true;
}
static bool turnToQuadrant(uint8_t from, uint8_t to) {
  uint8_t delta = (to - from) & 3;
  if (delta == 0) return true;
  if (delta == 1) return doTurn(+1, 90);
  if (delta == 3) return doTurn(-1, 90);
  stats.uturns++; return doTurn(+1, 180);
}

// ------------------------------------------------------------------ exit selection
static int8_t chooseExit(int8_t id, uint8_t hq) {
  Node& n = memNode(id);
  Dir order[3] = { PREFER_LEFT ? DIR_LEFT : DIR_RIGHT, PREFER_LEFT ? DIR_RIGHT : DIR_LEFT, DIR_FRONT };
  int8_t hyp = n.hyp >= 0 ? memFind(n.hyp) : -1;
  // While this node MIGHT be a repeat of node `hyp`, first take an exit that `hyp` already explored: following it
  // either lands on the node the map predicts (hypothesis confirmed) or on something else (refuted) - cheap and decisive.
  if (hyp >= 0)
    for (uint8_t k = 0; k < 3; k++) {
      uint8_t q = relToWorld(hq, order[k]);
      if (n.ex[q].status == EX_UNEXPLORED && memNode(hyp).ex[q].status == EX_EXPLORED && memNode(hyp).ex[q].to >= 0) {
        Serial.println(F("TESTING possible match: following an exit the earlier node already explored")); backtracking = false; return (int8_t)q;
      }
    }
  for (uint8_t k = 0; k < 3; k++) {                           // otherwise: right-hand preference among unexplored exits
    uint8_t q = relToWorld(hq, order[k]);
    if (n.ex[q].status == EX_UNEXPLORED) { backtracking = false; return (int8_t)q; }
  }
  int8_t target = -1; int8_t q = memFirstHopToUnexplored(id, &target);
  if (q >= 0) { backtracking = true; stats.backtracks++; Serial.print(F("BACKTRACK toward node ")); Serial.println((int)target); return q; }
  return -1;
}

static void enterComplete() {
  motorStop(); outcome = "EXPLORATION COMPLETE"; st = SM_COMPLETE;
  Serial.println(F("EXPLORATION COMPLETE: no unexplored exits remain")); memDump();
}

// ------------------------------------------------------------------ loop recovery
static void loopRecovery(const __FlashStringHelper* why) {
  setState(SM_RECOVERY); motorStop(); stats.recoveries++;
  Serial.print(F("LOOP RECOVERY: ")); Serial.println(why);
  logLine("RECOVERY", "%s", (const char*)why);
  Serial.println(F("  1) stop  2) re-check stored fingerprints  3) check route history  4) force-resolve pending possible matches"));
  for (uint8_t i = 0; i < memCount(); i++) {
    Node& n = memNode(i);
    if (n.alias >= 0 || n.hyp < 0) continue;
    int8_t a = i, b = memFind(n.hyp);
    if (memMergeMany(&a, &b, 1)) { stats.merges++; Serial.print(F("  forced merge node ")); Serial.print((int)a); Serial.print(F(" -> ")); Serial.println((int)b); emit(SEV_MERGED, a, b); }
    else n.hyp = -1;                                               // contradiction: it really is a different place
  }
  noDiscovery = 0; loopHistoryReset();
  if (departNode >= 0) departNode = memFind(departNode);
  if (curNode >= 0) curNode = memFind(curNode);
}

// ------------------------------------------------------------------ the heart: identify node, update graph, choose exit
static void processNode(const WallView& v) {
  stats.arrivals++;
  bool hc = headingConfident();
  Fingerprint fp = buildFingerprint(v);
  int8_t dep = departNode >= 0 ? memFind(departNode) : -1;
  float netRot = dep >= 0 ? headingDeg() - departHeading : 0;
  uint8_t hq = fp.hq, backQ = (hq + 2) & 3;
  int8_t netQ = (int8_t)floorf(netRot / 90.0f + (netRot < 0 ? -0.5f : 0.5f));
  bool dead = fp.st[DIR_FRONT] == WS_WALL && fp.st[DIR_LEFT] == WS_WALL && fp.st[DIR_RIGHT] == WS_WALL;
  bool corner = fp.st[DIR_FRONT] == WS_WALL && ((fp.st[DIR_LEFT] == WS_OPEN) != (fp.st[DIR_RIGHT] == WS_OPEN));
  // Corners are nodes too (degree 2). That lets the robot recognise the START cell and corners of a pure ring
  // when it comes back to them, instead of treating a passage through them as part of an edge.
  NodeType type = dep < 0 ? NT_START : (dead ? NT_DEAD_END : (corner ? NT_CORNER : NT_JUNCTION));
  if (corner) stats.corners++;
  int8_t id = -1; bool discovered = false, link = (dep >= 0);
  int8_t hypFor = -1, chainY = -1; uint8_t chainLen = 0;

  Serial.println(F("=== NODE ANALYSIS ===")); printFp(fp);
  Serial.print(F("EDGE: corners=")); Serial.print((int)edgeCorners); Serial.print(F(" net rotation=")); Serial.print(netRot, 0);
  Serial.print(F(" deg, moving time=")); Serial.print((unsigned long)edgeMoveMs); Serial.println(F(" ms (time only - not a distance)"));

  if (dep < 0) {
    id = memNewNode(fp, type); stats.newNodes++; discovered = true; Serial.println(F("MATCH: start node")); emit(SEV_START, id, -1);
  } else {
    ExitInfo de = memNode(dep).ex[departQ];
    if (de.status == EX_EXPLORED && de.to >= 0) {                         // re-traversing a known edge: expected node is known
      int8_t X = memFind(de.to); MatchResult r = fpCompare(memNode(X).fp, fp, hc);
      if (r.score >= FP_POSSIBLE_THRESH) {
        id = X; stats.knownEdgeArrivals++; Serial.print(F("MATCH: known edge to node ")); Serial.print((int)X); Serial.print(F(" score ")); Serial.println(r.score, 2);
        if (de.corners != edgeCorners || de.netQ != netQ) { Serial.println(F("  note: edge signature (corners / net turn) differs from the stored edge")); stats.inconsistencies++; }
        emit(SEV_NODE_KNOWN_EDGE, X, -1);
      } else {
        Serial.print(F("MAP INCONSISTENCY: expected node ")); Serial.print((int)X); Serial.print(F(" but fingerprint score is only ")); Serial.println(r.score, 2);
        stats.inconsistencies++; link = false; id = memNewNode(fp, type); stats.newNodes++; discovered = true; emit(SEV_NODE_NEW, id, -1);
      }
    } else {
      // (a) can a previous "possible match" hypothesis be tested against what the graph predicts for this edge?
      int8_t pd = memNode(dep).hyp;
      if (pd >= 0) {
        int8_t X = memFind(pd); const ExitInfo& xe = memNode(X).ex[departQ];
        if (xe.status == EX_EXPLORED && xe.to >= 0) {
          int8_t Y = memFind(xe.to); MatchResult r = fpCompare(memNode(Y).fp, fp, hc);
          const ExitInfo& yb = memNode(Y).ex[backQ];
          bool sig = (xe.corners == edgeCorners && xe.netQ == netQ);     // the passage itself must look the same too
          if (r.score >= FP_POSSIBLE_THRESH && sig && yb.status == EX_EXPLORED && memFind(yb.to) == X) { chainY = Y; chainLen = memNode(dep).chain + 1; }
          else { Serial.println(F("HYPOTHESIS REFUTED: next node does not match what the earlier match predicts")); memNode(dep).hyp = -1; }
        } else if (xe.status == EX_BLOCKED) { Serial.println(F("HYPOTHESIS REFUTED: predicted exit is blocked")); memNode(dep).hyp = -1; }
      }
      // (b) compare with all stored nodes
      IdentifyResult ir = identifyNode(fp, dep, hc, netRot);
      Serial.print(F("MATCH: candidates=")); Serial.print((int)ir.candidates);
      if (ir.node >= 0) { Serial.print(F(" best=node ")); Serial.print((int)ir.node); Serial.print(F(" score ")); Serial.print(ir.score, 2);
        Serial.print(F(" runner-up ")); Serial.print(ir.second, 2); Serial.print(F(" rot ")); Serial.print((int)ir.rot); }
      Serial.println();
      if (ir.cls == MATCH_STRONG && CONFIRM_ON_SINGLE_STRONG_MATCH) {
        id = ir.node; stats.loopClosures++; Serial.print(F("LOOP CLOSURE: confirmed - this is node ")); Serial.println((int)id); emit(SEV_LOOP_CLOSURE, id, -1);
      } else {
        id = memNewNode(fp, type); stats.newNodes++; discovered = true;
        if (id >= 0) emit(SEV_NODE_NEW, id, -1);
        if (id >= 0 && chainY >= 0) { hypFor = chainY; }
        else if (id >= 0 && ir.cls != MATCH_NONE) { hypFor = ir.node; chainLen = 1; stats.possibleMatches++; emit(SEV_POSSIBLE_MATCH, id, ir.node);
          Serial.print(F("POSSIBLE MATCH with node ")); Serial.print((int)ir.node); Serial.println(F(" - NOT merged; treated as a separate node until confirmed")); }
      }
    }
  }
  if (id < 0) { loopRecovery(F("node memory full")); id = memNewNode(fp, type); if (id < 0) { enterError("maze memory full (MAX_NODES)"); return; } }

  // ---- update the graph
  Node& N = memNode(id);
  if (discovered && id >= 0) { N.hyp = hypFor; N.hypPrev = hypFor >= 0 ? dep : -1; N.chain = chainLen; }
  else if (!memReconcile(id, fp)) { Serial.println(F("note: new reading contradicts a stored exit")); stats.inconsistencies++; }
  if (link) {
    memNode(dep).ex[departQ].status = EX_EXPLORED; memNode(dep).ex[departQ].to = id; memNode(dep).ex[departQ].corners = edgeCorners; memNode(dep).ex[departQ].netQ = netQ;
    if (!(id == dep && backQ == departQ)) { N.ex[backQ].status = EX_EXPLORED; N.ex[backQ].to = dep; N.ex[backQ].corners = edgeCorners; N.ex[backQ].netQ = -netQ; }
    loopHistoryAdd(dep, departQ, id);
  }
  N.visits++;
  // ---- confirm a hypothesis chain (several consecutive consistent nodes) -> merge atomically
  if (discovered && N.hyp >= 0 && N.chain >= CONFIRM_STEPS) {
    int8_t from[8], to[8]; uint8_t n = 0; int8_t cur = id;
    while (cur >= 0 && memNode(cur).hyp >= 0 && n < 8) { from[n] = cur; to[n] = memNode(cur).hyp; n++; cur = memNode(cur).hypPrev; }
    if (memMergeMany(from, to, n)) {
      for (uint8_t i = 0; i < n; i++) { stats.merges++; emit(SEV_MERGED, from[i], memFind(to[i])); }
      Serial.print(F("HYPOTHESIS CONFIRMED over ")); Serial.print((int)n); Serial.println(F(" consecutive nodes: merged"));
      id = memFind(id); stats.loopClosures++;
    } else { Serial.println(F("HYPOTHESIS REJECTED: merge would contradict the map")); memNode(id).hyp = -1; }
  }
  id = memFind(id); curNode = id;

  // ---- progress / loop watch
  if (discovered) noDiscovery = 0; else noDiscovery++;
  if (loopHistoryRepeated()) { stats.loopsSuspected++; Serial.println(F("ROUTE HISTORY: same sequence of intersections seen again")); }
  if (noDiscovery > NO_DISCOVERY_LIMIT || memNode(id).visits > VISIT_LIMIT) { loopRecovery(F("repeatedly returning without finding anything new")); id = memFind(id); curNode = id; }

  // ---- choose where to go
  int8_t q = chooseExit(id, hq);
  if (q < 0) { enterComplete(); return; }
  Serial.print(F("DECISION: leave through world quadrant ")); Serial.print((int)q);
  uint8_t delta = ((uint8_t)q - hq) & 3;
  Serial.println(delta == 0 ? F(" (straight on)") : delta == 1 ? F(" (turn right)") : delta == 3 ? F(" (turn left)") : F(" (turn around)"));
  logLine("DECIDE", "node=%d quadrant=%d heading_quadrant=%d delta=%d", (int)id, (int)q, (int)hq, (int)delta);
  Node& M = memNode(id);
  if (M.ex[q].status == EX_UNEXPLORED) { M.ex[q].status = EX_EXPLORED; M.ex[q].to = TO_PENDING; }
  departNode = id; departQ = (uint8_t)q; edgeCorners = 0; edgeMoveMs = 0;
  if (!turnToQuadrant(hq, (uint8_t)q)) return;
  departHeading = headingDeg();
  resumeFollowing();
}

// ------------------------------------------------------------------ arrival (stop, measure, classify)
static void arrive() {
  setState(SM_ARRIVED); motorStop(); delayMs(MOTOR_SETTLE_MS);
  headingZeroRateUpdate();                                    // stationary: refine gyro bias
  sensorsFillWindow();                                        // several fresh readings -> stable fingerprint
  if (emergencyStopLatched()) { setState(SM_STOPPED); return; }
  headingSnap();
  // The stopped robot is not moving through a hysteresis band, so decide side walls with a plain midpoint rule.
  // (The held "open/wall" state can be stale: e.g. 13 cm from a wall while the previous state was OPEN.)
  WallView v = sensorsView();
  for (uint8_t d = DIR_LEFT; d <= DIR_RIGHT; d++)
    if (v.distValid[d]) v.state[d] = v.dist[d] <= 0.5f * (SENSOR_CFG[d].wallCm + SENSOR_CFG[d].openCm) ? WS_WALL : WS_OPEN;
  WallState F_ = v.state[DIR_FRONT], L_ = v.state[DIR_LEFT], R_ = v.state[DIR_RIGHT];
  if (F_ == WS_UNKNOWN || L_ == WS_UNKNOWN || R_ == WS_UNKNOWN) { enterError("ultrasonic sensors unusable at a decision point"); return; }
  bool lOpen = L_ == WS_OPEN, rOpen = R_ == WS_OPEN;
  uint8_t hq = headingQuadrant();
  if (departNode >= 0 && F_ == WS_OPEN && !lOpen && !rOpen) { resumeFollowing(); return; }   // opening vanished again
  (void)hq;
  processNode(v);
}

// ------------------------------------------------------------------ driving between nodes
static void followTick() {
  sensorsReadAll();
  if (emergencyStopLatched()) { setState(SM_STOPPED); return; }
  uint32_t now = nowMs(); edgeMoveMs += now - lastTickMs; lastTickMs = now;
  const WallView& v = sensorsView();
  updateTrackers(v, now);
  if (v.state[DIR_FRONT] == WS_UNKNOWN) {                      // never drive blind
    motorStop();
    if (++frontInvalidTicks > 12) enterError("front sensor invalid");
    delayMs(SENSOR_INTERVAL_MS); return;
  }
  frontInvalidTicks = 0;
  if (v.state[DIR_FRONT] == WS_WALL) { arrive(); return; }
  bool conf = trk[0].confirmed || trk[1].confirmed;
  bool pend = (trk[0].active && !trk[0].confirmed) || (trk[1].active && !trk[1].confirmed);
  if (conf && !pend) { Serial.println(F("OPENING DETECTED: stopping to fingerprint this intersection")); arrive(); return; }
  float base = (v.distValid[DIR_FRONT] && v.dist[DIR_FRONT] < FRONT_SLOW_CM) ? SLOW_SPEED_PCT : BASE_SPEED_PCT;
  float c = wallCenteringCorrectionPct(v);
  setMotorSpeeds(base + c, base - c);
  delayMs(SENSOR_INTERVAL_MS);
}

// ------------------------------------------------------------------ public API
void smartInit() { st = SM_INITIALISING; outcome = "RUNNING"; }
void smartHalt() { motorStop(); platformSetTickHook(0); if (st != SM_ERROR && st != SM_COMPLETE) { st = SM_STOPPED; outcome = "STOPPED"; } }

static void initialise() {
  const char* why = "";
  Serial.println(F("=== V2 SMART maze solver (MPU + fingerprints + maze graph) ==="));
  motorsInit(); sensorsInit(); motorStop();
  if (!sensorsConfigOk(&why)) { enterError("bad sensor configuration"); return; }
  if (!imuInit()) { enterError("MPU not found / not responding"); return; }
  Serial.println(F("Calibrating gyro - keep the robot still..."));
  platformSetTickHook(0);
  if (!headingCalibrate()) { enterError("gyro calibration failed (robot moving or MPU noisy)"); return; }
  platformSetTickHook(headingUpdate);                         // from now on the heading is integrated continuously
  memset(&stats, 0, sizeof(stats)); memReset(); loopHistoryReset();
  curNode = departNode = -1; noDiscovery = 0; backtracking = false; outcome = "RUNNING";
  arrive();                                                    // the start position is the first node
}

void smartStep() {
  platformPoll();
  if (emergencyStopLatched()) {
    if (!estopHandled) { estopHandled = true; motorStop(); Serial.println(F("EMERGENCY STOP")); outcome = "EMERGENCY STOP"; st = SM_STOPPED; }
    if (platformResetRequested()) { emergencyStopClear(); estopHandled = false; st = SM_INITIALISING; }
    return;
  }
  if (platformResetRequested() && (st == SM_STOPPED || st == SM_ERROR || st == SM_COMPLETE)) st = SM_INITIALISING;
  switch (st) {
    case SM_INITIALISING: initialise(); break;
    case SM_FOLLOWING:    followTick(); break;
    default: motorStop(); break;                               // COMPLETE / ERROR / STOPPED
  }
}

// =============================================================================
//  section: nav_selector (code)
// =============================================================================
// Exactly one algorithm is active. The inactive one is halted and is never stepped.
static uint8_t active = 1;

void navInit(uint8_t algo) {
  static bool displayStarted = false;
  if (!displayStarted) {                       // once: OLED status screen, and the log feeds it
    displayStarted = true;
    displayInit();
    logSetLineHook(displayPushLog);
  }
  platformSetTickHook(0);
  motorStop();
  active = (algo == 2) ? 2 : 1;
  logLine("NAV", "start algorithm=%d", (int)active);
  if (active == 1) origInit(); else smartInit();
}

bool navSwitch(uint8_t algo) {
  if (algo != 1 && algo != 2) return false;
  if (algo == active) return true;
  if (!navFinished() && !emergencyStopLatched()) { Serial.println(F("SWITCH REFUSED: stop the robot first (send 'x')")); return false; }
  origHalt(); smartHalt(); emergencyStopClear();
  Serial.print(F("SWITCHING to algorithm ")); Serial.println((int)algo);
  logLine("NAV", "switch to algorithm=%d", (int)algo);
  navInit(algo);
  return true;
}

void navStep() {
  displayService();                            // throttled: redraws the status page only now and then
  uint8_t req = platformAlgoRequested();
  if (req) navSwitch(req);
  if (active == 1) origStep(); else smartStep();
}

bool        navFinished()  { return active == 1 ? origFinished() : smartFinished(); }
uint8_t     navActive()    { return active; }
const char* navStateName() { return active == 1 ? origStateName() : smartStateName(); }
const char* navOutcome()   { return active == 1 ? origOutcome() : smartOutcome(); }

// =============================================================================
//  setup / loop
// =============================================================================
void setup() {
  platformInit();
#if SIMULATION_MODE
  simInit(0);
  Serial.println(F("*** SIMULATION MODE - virtual maze, no hardware is driven ***"));
#endif
  navInit(NAV_ALGORITHM);
}

void loop() {
  navStep();
}
