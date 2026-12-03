#include "odometry.h"
#include "config.h"
#include "control.h"
#include "imu.h"

float odoX = 0, laneY = 0, odoPsi = 0, encPsi = 0, odoVx = 0, odoVy = 0;

static long  odoL = 0, odoR = 0;
static float lastImu = 0;
static float encDx = 0, encDy = 0, encDs = 0;   // encoder travel since the last fusion step (lane frame)
static unsigned long quietSince = 0;
static bool  still = true;
static float prevTgt = 0;
static float aSlow[3] = {0, 0, 0};   // slow average of the raw linear acceleration (m/s^2)
static float bias[3] = {0, 0, 0};    // accelerometer offset, learned while still (m/s^2)
static bool  aInit = false;

// Learned IMU axes: running sums of (linear acceleration x reference acceleration).
// Forward: reference = commanded forward acceleration. Right: reference = centripetal v * omega.
static float sumF[3] = {0, 0, 0}, sumR[3] = {0, 0, 0};
static int   nF = 0, nR = 0;
static constexpr int LEARN_MIN = 25;            // samples (0.5 s of acceleration) before trusting them

static float dot(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static bool unit(float v[3]) {
  float n = sqrtf(dot(v, v));
  if (n < 1e-6f) return false;
  for (int i = 0; i < 3; i++) v[i] /= n;
  return true;
}
// v minus its component along u (u is a unit vector)
static void reject(float v[3], const float u[3]) {
  float d = dot(v, u);
  for (int i = 0; i < 3; i++) v[i] -= d * u[i];
}

// Robot forward and right axes in the IMU frame, made horizontal using the gravity direction.
static void axes(const float g[3], float f[3], float r[3]) {
  for (int i = 0; i < 3; i++) {
    f[i] = nF >= LEARN_MIN ? sumF[i] : IMU_FWD_AXIS[i];
    r[i] = nR >= LEARN_MIN ? sumR[i] : IMU_RIGHT_AXIS[i];
  }
  float up[3] = {g[0], g[1], g[2]};
  if (unit(up)) { reject(f, up); reject(r, up); }
  unit(f);
  reject(r, f);
  unit(r);
}

void odoSetStart() {
  odoX = laneY = odoPsi = encPsi = 0;
  odoVx = odoVy = 0;
  encDx = encDy = encDs = 0;
  getPositions(odoL, odoR);
  lastImu = imuHeading();
}

void odoUpdate(bool driving) {
  long l, r;
  getPositions(l, r);
  float dL = (l - odoL) / TICKS_PER_CM, dR = (r - odoR) / TICKS_PER_CM;
  odoL = l; odoR = r;
  float ds = (dL + dR) / 2, dEnc = (dL - dR) / TRACK_CM;
  encPsi += dEnc;
  float imu = imuHeading();
  float dPsi = imuOk ? imu - lastImu : dEnc;
  lastImu = imu;
  float mid = odoPsi + dPsi / 2;
  float dx = ds * cosf(mid), dy = ds * sinf(mid);
  odoPsi += dPsi;

  if (!imuOk) {                       // encoders + encoder heading only
    odoX += dx; laneY += dy;
    odoVx = odoVy = 0;
    return;
  }
  encDx += dx; encDy += dy; encDs += ds;

  float a[3], g[3], dt;
  if (!imuAccel(a, g, dt)) return;    // fuse at the accelerometer rate (IMU_ACC_MS)
  if (dt <= 0 || dt > 0.2f) {         // stale sample: fall back to the encoders for this step
    odoX += encDx; laneY += encDy;
    encDx = encDy = encDs = 0;
    return;
  }

  // --- accelerometer offset: the BNO055's linear acceleration isn't zero at rest (often 0.1-0.5 m/s^2).
  // Stillness is judged from the jitter around a slow average, not the absolute value, so the offset
  // can't hide it; while still, the slow average is the offset.
  if (!aInit) { for (int i = 0; i < 3; i++) aSlow[i] = bias[i] = a[i]; aInit = true; }
  float dev2 = 0;
  for (int i = 0; i < 3; i++) {
    aSlow[i] += dt / 1.0f * (a[i] - aSlow[i]);           // ~1 s average
    dev2 += (a[i] - aSlow[i]) * (a[i] - aSlow[i]);
  }
  unsigned long now = millis();
  float w = imuRate();                                   // rad/s, + = turning right
  bool wheelsMoving = fabsf(encDs) / dt > 1.0f;
  bool quiet = sqrtf(dev2) < STILL_ACC && fabsf(w) < 0.05f && !wheelsMoving && !driving;
  if (!quiet) quietSince = now;
  still = quiet && now - quietSince >= STILL_MS;
  if (still) for (int i = 0; i < 3; i++) bias[i] += dt / 0.5f * (aSlow[i] - bias[i]);
  for (int i = 0; i < 3; i++) a[i] -= bias[i];

  // --- learn which IMU axes are the robot's forward and right (only while driving) ---
  float tgt = (tgtL + tgtR) / 2 / TICKS_PER_CM;                    // cm/s
  float aCmd = (tgt - prevTgt) / dt;                               // commanded acceleration, cm/s^2
  prevTgt = tgt;
  float v = (velL + velR) / 2 / TICKS_PER_CM;                      // cm/s
  if (driving && fabsf(aCmd) > 20 && fabsf(w) < 0.3f) {
    for (int i = 0; i < 3; i++) sumF[i] += a[i] * aCmd / 100;
    nF++;
  }
  float aCen = v * w;                                              // centripetal, cm/s^2, + = to the right
  if (driving && fabsf(aCen) > 10 && fabsf(aCmd) < 5) {
    for (int i = 0; i < 3; i++) sumR[i] += a[i] * aCen / 100;
    nR++;
  }

  // --- linear acceleration in the lane frame, cm/s^2 ---
  float f[3], rt[3];
  axes(g, f, rt);
  float af = dot(a, f) * 100, ar = dot(a, rt) * 100;
  float c = cosf(odoPsi), s = sinf(odoPsi);
  float ax = af * c - ar * s, ay = af * s + ar * c;

  // --- complementary filter on velocity ---
  float vex = encDx / dt, vey = encDy / dt;
  odoVx += ax * dt;
  odoVy += ay * dt;
  if (driving || wheelsMoving) {      // wheels on the ground and turning: trust the encoders
    odoVx += ODO_ENC_TRUST * (vex - odoVx);
    odoVy += ODO_ENC_TRUST * (vey - odoVy);
  } else if (still) {                 // at rest: velocity is zero
    odoVx = odoVy = 0;
  } else {                            // carried: accelerometer only, with a slow leak so drift can't run away
    float k = 1 - dt / ODO_IMU_LEAK_S;
    odoVx *= k; odoVy *= k;
  }

  // Position: encoder travel, plus whatever the IMU says happened beyond it
  odoX  += encDx + (odoVx - vex) * dt;
  laneY += encDy + (odoVy - vey) * dt;
  encDx = encDy = encDs = 0;
}

bool odoMoving() { return !still || fabsf(odoVx) > 0.5f || fabsf(odoVy) > 0.5f; }

bool odoAxesLearned() { return nF >= LEARN_MIN && nR >= LEARN_MIN; }

void odoAxesGet(float f[3], float r[3]) {
  float up[3] = {0, 0, 0};             // no tilt correction for storage
  axes(up, f, r);
}

void odoAxesSet(const float f[3], const float r[3]) {
  // Seed the sums with the weight of ~200 samples, so further driving refines them slowly
  for (int i = 0; i < 3; i++) { sumF[i] = f[i] * 40; sumR[i] = r[i] * 40; }
  nF = nR = 200;
}

void odoStatus(Print &out) {
  float f[3], r[3];
  odoAxesGet(f, r);
  out.printf("Position x %.1f cm, offset %.1f cm, heading %.1f deg, velocity %.1f / %.1f cm/s, %s\n",
             odoX, laneY, degrees(odoPsi), odoVx, odoVy, still ? "still" : "moving");
  out.printf("Accelerometer offset %.2f %.2f %.2f m/s^2 (learned while still)\n", bias[0], bias[1], bias[2]);
  out.printf("IMU axes: forward (%.2f, %.2f, %.2f) %s, right (%.2f, %.2f, %.2f) %s\n",
             f[0], f[1], f[2], nF >= LEARN_MIN ? "learned" : "default (drive to learn)",
             r[0], r[1], r[2], nR >= LEARN_MIN ? "learned" : "default (drive and turn to learn)");
}
