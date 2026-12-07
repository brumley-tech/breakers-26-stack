#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <Arduino.h>

void initIMU();
void readIMU(float &ax, float &ay, float &az,
             float &gx, float &gy, float &gz);

// NOTE: the Madgwick filter is not implemented, so this is always (1,0,0,0).
void getQuaternion(float &qw, float &qx, float &qy, float &qz);
void setMadgwickBeta(float b);

#endif
