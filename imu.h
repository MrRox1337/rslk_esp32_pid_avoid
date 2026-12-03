#pragma once
// BNO055 heading, turn rate and linear acceleration.
// IMUPLUS fusion (gyro + accelerometer) by default; IMU_USE_MAG adds the magnetometer (NDOF mode).
// If the sensor is missing or stops answering, imuOk goes false and odometry uses the encoders.
#include <Arduino.h>

extern bool imuOk;

void  imuBegin(Print &out);    // call once in setup(); keep the robot still for ~1 s
void  imuUpdate();             // call every loop; reads every IMU_MS
float imuHeading();            // rad since boot, unwrapped, + = turned right (clockwise from above)
float imuRate();               // rad/s, + = turning right
// New linear-acceleration sample (gravity removed, m/s^2, sensor frame) and the gravity vector,
// with the time since the previous sample. False when there's no new sample.
bool  imuAccel(float a[3], float g[3], float &dt);
void  imuStatus(Print &out);   // heading and calibration levels
