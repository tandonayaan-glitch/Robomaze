#include "heading_tracker.h"
#include "imu_mpu.h"
#include "motor_control.h"
#include "platform.h"
#include "maze_smart_config.h"
#include "data_log.h"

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
