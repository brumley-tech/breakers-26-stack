/***************************************************************
   IMU Driver Implementation for MPU6050
 ***************************************************************/
#include "imu_driver.h"
#include <Wire.h>

static const uint8_t MPU_addr = 0x68;

float q_w = 1.0f, q_x = 0.0f, q_y = 0.0f, q_z = 0.0f;
float madgwick_beta = 0.1f;

// Explicit byte order: "Wire.read() << 8 | Wire.read()" has unspecified
// evaluation order in C++ and can swap the bytes.
static int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

void initIMU() {
  Wire.begin();
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0);     // wake up
  Wire.endTransmission(true);
}

void readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  Wire.endTransmission(false);

  if (Wire.requestFrom(MPU_addr, (uint8_t)14, (uint8_t)true) != 14) {
    ax = ay = az = gx = gy = gz = 0.0f;   // IMU missing / bus error
    return;
  }

  int16_t ax_raw = read16();
  int16_t ay_raw = read16();
  int16_t az_raw = read16();
  read16();                                // skip temperature
  int16_t gx_raw = read16();
  int16_t gy_raw = read16();
  int16_t gz_raw = read16();

  ax = ((float)ax_raw / 16384.0f) * 9.80665f;
  ay = ((float)ay_raw / 16384.0f) * 9.80665f;
  az = ((float)az_raw / 16384.0f) * 9.80665f;

  gx = ((float)gx_raw / 131.0f) * 0.0174533f;
  gy = ((float)gy_raw / 131.0f) * 0.0174533f;
  gz = ((float)gz_raw / 131.0f) * 0.0174533f;
}

void getQuaternion(float &qw, float &qx, float &qy, float &qz) {
  qw = q_w; qx = q_x; qy = q_y; qz = q_z;
}

void setMadgwickBeta(float b) {
  madgwick_beta = b;
}
