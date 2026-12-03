#pragma once
// Position relative to the start point, from the wheel encoders, the BNO055 gyro and the BNO055
// accelerometer together (a complementary filter):
//   - heading from the gyro (encoders if there is no IMU)
//   - while the wheels drive or roll, velocity follows the encoders (precise, no drift)
//   - when the robot is moved without its wheels turning (picked up and carried, slid sideways),
//     the accelerometer's linear acceleration is integrated twice, and velocity is reset to zero
//     whenever the IMU says the robot is still, so accelerometer drift can't build up while parked.
// The accelerometer's axes are matched to the robot's forward and right directions automatically,
// by correlating them with the commanded acceleration and the centripetal acceleration while driving.
#include <Arduino.h>

extern float odoX, laneY;         // cm from the start point: along the start heading, and sideways (+ = right)
extern float odoPsi, encPsi;      // rad from the start heading (+ = right): heading used, encoder-only heading
extern float odoVx, odoVy;        // fused velocity, cm/s, in the same frame

void odoSetStart();               // current pose becomes the start point: x = y = heading = 0
void odoUpdate(bool driving);     // call every loop; driving = motors under control (not IDLE)
bool odoMoving();                 // moving by any measure (wheels or IMU)
void odoStatus(Print &out);       // learned axes, velocity, stillness
bool odoAxesLearned();
void odoAxesGet(float f[3], float r[3]);   // robot forward / right as unit vectors in the IMU's frame
void odoAxesSet(const float f[3], const float r[3]);
