#include "sensor_manager.h"
#include "platform.h"
#include "sim_world.h"
#include "data_log.h"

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
