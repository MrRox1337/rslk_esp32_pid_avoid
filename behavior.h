#pragma once
#include <stddef.h>
// High-level modes: IDLE, AUTO (obstacle avoidance), MANUAL (speed/turn command).

enum Mode { IDLE, AUTO, MANUAL };
// CRUISE: hold the lane. PASS_OUT: pull out and pass. PASS_BACK: merge back.
enum AvoidState { CRUISE, PASS_OUT, PASS_BACK };

extern Mode mode;
extern AvoidState avoidState;
extern float laneY;      // odometry: sideways offset from the lane in cm (+ = right)
extern float odoX;       // odometry: distance along the lane in cm
extern float odoPsi;     // odometry: heading from the lane direction in rad (+ = right)

void stopRobot();
void startAuto();
// deadman = true: robot stops unless setManual is called again within WEB_DRIVE_TIMEOUT_MS
void setManual(float speed, float turn, bool deadman = false);
void behaviorStep();     // call every loop
const char *modeName();  // e.g. "IDLE", "MANUAL", "AUTO/merge"

// Flight recorder: up to REC_SECONDS of driving, sampled every REC_MS while the robot drives.
// Cleared each time AUTO mode starts (or by "clearlog"); manual drives are added to the current log.
// Read it as CSV, one line at a time, or as live JSON rows by absolute sample index.
int  recCount();                              // samples held (oldest first for recLine)
void recHeader(char *buf, size_t n);
void recLine(int i, char *buf, size_t n);
long recTotal();                              // samples written since the last clear
long recOldest();                             // oldest absolute index still held
int  recRun();                                // log number, +1 on every clear
// [t_ms, mode(0 idle,1 cruise,2 overtake,3 merge,4 manual), tgtL, velL, tgtR, velR, outL, outR, y_mm, x_mm]
bool recLive(long k, char *buf, size_t n);
void recClear();                              // empty the log (also done when AUTO starts)
