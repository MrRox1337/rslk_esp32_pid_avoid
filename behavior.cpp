#include "behavior.h"
#include "config.h"
#include "control.h"
#include "sonar.h"
#include "imu.h"

Mode mode = IDLE;
AvoidState avoidState = CRUISE;
float laneY = 0;

static unsigned long stateT0 = 0;
static unsigned long countT0 = 0;       // start of the count to the next event: GO, then the end of each event
static uint8_t eventsDone = 0;          // events finished in this AUTO run
static int8_t  eventNo = 0;             // event in progress (1..EVENT_COUNT), 0 = none
static unsigned long eventT0 = 0;
static bool    eventResumed = false;    // recovery part of the event has started
static unsigned long holdT0 = 0;        // when the wheels stopped in this event (0 = not yet)
static unsigned long resumeT0 = 0;      // when speeding up started
static float manSpeed = 0, manTurn = 0;
static bool  deadmanOn = false;
static unsigned long lastManual = 0;

// ---------- lane odometry ----------
// x = distance along the lane, laneY = sideways offset, psi = heading. cm / rad, + = right.
// Distance comes from the encoders; heading from the BNO055 gyro if present (wheel slip and
// gearbox play fool the encoders, not the gyro). encPsi is the encoder-only heading, for the log.
float odoX = 0, odoPsi = 0;
static float encPsi = 0, lastImu = 0;
static long  odoL = 0, odoR = 0;

static void odoReset() {
  odoX = laneY = odoPsi = encPsi = 0;
  getPositions(odoL, odoR);
  lastImu = imuHeading();
}

static void odoUpdate() {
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
  odoX  += ds * cosf(mid);
  laneY += ds * sinf(mid);
  odoPsi += dPsi;
}

// ---------- overtake ----------
static float passEndX = 0;        // odoX at which the obstacle is cleared
static float outSec = 1, backSec = 1, backFromY = 0;

static float cmPerSec(float speed) { return speed / 255.0f * MAX_TPS / TICKS_PER_CM; }

// smooth 0->1 over u = 0..1, zero slope at both ends
static float ease(float u)  { u = constrain(u, 0.0f, 1.0f); return u * u * (3 - 2 * u); }
static float easeD(float u) { return (u <= 0 || u >= 1) ? 0 : 6 * u * (1 - u); }

// Follow a sideways target yRef (moving at yRate cm/s). The turn is proportional to the
// speed, so the robot traces the same path whatever the cruise speed.
static void steer(float speed, float yRef, float yRate) {
  float v = max(cmPerSec(speed), 1.0f);
  float psiRef = atan2f(yRate, v) + atan2f(yRef - laneY, LOOK_CM);
  psiRef = constrain(psiRef, -MAX_HEAD_RAD, MAX_HEAD_RAD);
  float turn = speed * STEER_GAIN * (psiRef - odoPsi);
  float lim = TURN_FRAC * fabsf(speed);              // inner wheel keeps rolling forwards
  turn = constrain(turn, -lim, lim);
  float sum = fabsf(speed) + fabsf(turn);            // scale down together, never clip one,
  if (sum > 255) { speed *= 255 / sum; turn *= 255 / sum; }   // so the curve is kept
  drive(speed, turn);
}

static void setAvoidState(AvoidState s) {
  avoidState = s;
  stateT0 = millis();
  resetSync();
}

void stopRobot() {
  mode = IDLE;
  deadmanOn = false;
  eventNo = 0;
  setAccelOverride(0);
}

void startAuto() {
  recClear();                 // every AUTO run starts a fresh log
  mode = AUTO;
  deadmanOn = false;
  odoReset();                 // the lane is wherever the robot is pointing now
  setAvoidState(CRUISE);
  countT0 = millis();
  eventsDone = 0;
  eventNo = 0;
  setAccelOverride(0);
}

void setManual(float speed, float turn, bool deadman) {
  if (mode != MANUAL || speed != manSpeed || turn != manTurn) resetSync();
  mode = MANUAL;
  manSpeed = speed;
  manTurn = turn;
  deadmanOn = deadman;
  lastManual = millis();
}

static void avoidStep() {
  float t = (millis() - stateT0) * 1e-3f;
  float sp = CRUISE_SPEED;
  switch (avoidState) {
    case CRUISE:
      if (distCm < PASS_CM) {
        // Obstacle ahead: be in the passing lane PASS_MARGIN_CM before reaching it,
        // and stay there until the robot is past its far end.
        passEndX = odoX + distCm + OBST_LEN_CM + ROBOT_LEN_CM;
        outSec = constrain((distCm - PASS_MARGIN_CM) / max(cmPerSec(sp), 1.0f), 0.5f, 5.0f);
        setAvoidState(PASS_OUT);
        break;
      }
      steer(sp, 0, 0);                         // hold the lane
      break;

    case PASS_OUT: {                           // sonar ignored: it can't see the obstacle from here
      float yRef = PASS_SIDE * LANE_CM * ease(t / outSec);
      float rate = PASS_SIDE * LANE_CM * easeD(t / outSec) / outSec;
      steer(sp, yRef, rate);
      if (odoX >= passEndX) {
        backSec = max(t, 0.5f);                // merge back over the same time it took to pass
        backFromY = yRef;
        setAvoidState(PASS_BACK);
      }
    } break;

    case PASS_BACK: {
      float u = t / backSec;
      steer(sp, backFromY * (1 - ease(u)), -backFromY * easeD(u) / backSec);
      if (u >= 1) setAvoidState(CRUISE);
    } break;
  }
}

// ---------- event rule ----------
// EVENT_COUNT times, the robot stops for one event. The first comes EVENT_PERIOD_MS after GO,
// each next one EVENT_PERIOD_MS after the previous event ends:
//   brake: speed ramps down to 0 (no step to zero), in EVENT_RAMP_MS
//   stop:  held at 0 for EVENT_STOP_MS, timed from when both wheels have stopped
//   resume: the overtake logic runs again and the speed ramps back up, in EVENT_RAMP_MS
// The overtake clock is frozen while stopped, so a pull-out or merge carries on where it left off.
static void autoStep() {
  unsigned long now = millis();
  if (!eventNo && eventsDone < EVENT_COUNT && now - countT0 >= EVENT_PERIOD_MS) {
    eventNo = eventsDone + 1;
    eventT0 = now;
    eventResumed = false;
    holdT0 = 0;
    float rampSec = EVENT_RAMP_MS / 1000.0f;
    float v0 = max(fabsf(rampSpeed()), CRUISE_SPEED / 255.0f * MAX_TPS);   // speed to brake from / return to
    setAccelOverride(v0 / rampSec);
  }
  if (!eventNo) { avoidStep(); return; }

  if (!eventResumed) {                   // brake and hold: ramp to zero, overtake clock frozen
    if (!holdT0 && ((rampSpeed() == 0 && fabsf(velL) < STOP_VEL_TPS && fabsf(velR) < STOP_VEL_TPS) ||
                    now - eventT0 >= EVENT_STOP_WAIT_MS))
      holdT0 = now;                      // wheels have stopped: the stop timer starts
    if (!holdT0 || now - holdT0 < EVENT_STOP_MS) { drive(0, 0); return; }
    eventResumed = true;                 // start of recovery: unfreeze the overtake clock
    resumeT0 = now;
    stateT0 += now - eventT0;
  }
  avoidStep();                           // drives again; the override ramps the speed back up
  if (now - resumeT0 >= EVENT_RAMP_MS) { // event over: normal ramp again
    eventNo = 0;
    eventsDone++;
    countT0 = now;                       // the count to the next event starts now
    setAccelOverride(0);
  }
}

// ---------- flight recorder ----------
struct Sample {
  uint32_t ms;
  uint8_t  mode, state, event;           // event: 0, or the event number in progress
  int16_t  x, y, psi, encPsi;            // mm, mm, 0.1 deg (heading used, encoder-only heading)
  int16_t  tgtL, velL, tgtR, velR;       // ticks/s
  int16_t  outL, outR, sync, dist;       // PWM, ticks, mm
};
static constexpr int REC_N = REC_SECONDS * 1000 / REC_MS;
static Sample rec[REC_N];
static int recHead = 0, recLen = 0;
static long recTot = 0;                  // samples written since the log was cleared (absolute index)
static uint16_t recRunNo = 0;            // increments every time the log is cleared
static uint32_t recT0 = 0;               // millis() when the log was cleared

void recClear() {
  recHead = recLen = 0;
  recTot = 0;
  recRunNo++;
  recT0 = millis();
}

static void recordStep() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (mode == IDLE || now - last < REC_MS) return;
  last = now;
  Sample &s = rec[recHead];
  s = {now, (uint8_t)mode, (uint8_t)avoidState, (uint8_t)eventNo,
       (int16_t)constrain(odoX * 10, -32000, 32000), (int16_t)constrain(laneY * 10, -32000, 32000),
       (int16_t)constrain(degrees(odoPsi) * 10, -32000, 32000),
       (int16_t)constrain(degrees(encPsi) * 10, -32000, 32000),
       (int16_t)tgtL, (int16_t)velL, (int16_t)tgtR, (int16_t)velR,
       (int16_t)outL, (int16_t)outR, (int16_t)constrain(syncErr, -32000, 32000), (int16_t)(distCm * 10)};
  recHead = (recHead + 1) % REC_N;
  if (recLen < REC_N) recLen++;
  recTot++;
}

int  recCount()  { return recLen; }
long recTotal()  { return recTot; }
long recOldest() { return recTot - recLen; }
int  recRun()    { return recRunNo; }

bool recLive(long k, char *buf, size_t n) {
  if (k < recOldest() || k >= recTot) return false;
  const Sample &s = rec[(recHead - (int)(recTot - k) + REC_N) % REC_N];
  int m = s.mode == AUTO ? 1 + s.state : s.mode == MANUAL ? 4 : 0;
  snprintf(buf, n, "[%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d]", (unsigned long)(s.ms - recT0), m,
           s.tgtL, s.velL, s.tgtR, s.velR, s.outL, s.outR, s.y, s.x);
  return true;
}

void recHeader(char *buf, size_t n) {
  snprintf(buf, n, "t_s,mode,x_cm,y_cm,heading_deg,enc_heading_deg,tgtL,velL,tgtR,velR,outL,outR,syncErr,dist_cm,event\n");
}

void recLine(int i, char *buf, size_t n) {
  static const char *names[] = {"idle", "cruise", "overtake", "merge", "manual"};
  const Sample &s = rec[(recHead - recLen + i + REC_N) % REC_N];
  int m = s.mode == AUTO ? 1 + s.state : s.mode == MANUAL ? 4 : 0;
  snprintf(buf, n, "%.2f,%s,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%.1f,%d\n",
           (s.ms - recT0) / 1000.0, names[m], s.x / 10.0, s.y / 10.0, s.psi / 10.0, s.encPsi / 10.0,
           s.tgtL, s.velL, s.tgtR, s.velR, s.outL, s.outR, s.sync, s.dist / 10.0, s.event);
}

void behaviorStep() {
  odoUpdate();
  if (deadmanOn && millis() - lastManual > WEB_DRIVE_TIMEOUT_MS) stopRobot();

  if (mode == AUTO) {
    autoStep();
  } else if (mode == MANUAL) {
    // Straight commands hold the heading they started with (gyro), so forward and reverse
    // stay straight even when a wheel slips. Works the same in reverse: turn > 0 always turns right.
    static bool holding = false;
    static float holdPsi = 0;
    bool straight = imuOk && manTurn == 0 && manSpeed != 0;
    if (straight && !holding) holdPsi = odoPsi;
    holding = straight;
    float turn = straight ? fabsf(manSpeed) * HOLD_GAIN * (holdPsi - odoPsi) : manTurn;

    if (distCm < STOP_CM && manSpeed > 0) drive(0, manTurn);   // don't drive into things
    else                                  drive(manSpeed, turn);
  } else {
    drive(0, 0);
  }
  recordStep();
}

const char *modeName() {
  static const char *names[] = {"IDLE", "AUTO", "MANUAL"};
  static const char *avoid[] = {"AUTO/cruise", "AUTO/overtake", "AUTO/merge"};
  static char ev[24];
  if (mode == AUTO && eventNo) { snprintf(ev, sizeof(ev), "AUTO/event %d/%d", eventNo, EVENT_COUNT); return ev; }
  return mode == AUTO ? avoid[avoidState] : names[mode];
}
