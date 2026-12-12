#include "imu_mpu.h"
#include "sim_world.h"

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
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN); Wire.setClock(400000);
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
