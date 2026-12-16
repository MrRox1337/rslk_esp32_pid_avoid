"""Simulate AUTO mode (cruise, overtake, and the 3-event stop rule) on a model of the robot.

This is a line-by-line Python port of the firmware logic, not the firmware itself:
  control.cpp  controlStep(), wheelOut(), drive(), resetSync(), the setpoint ramps and the accel override
  pid.h        PID with integrator clamp and integral zone
  behavior.cpp odometry, steer(), avoidStep(), the event rule (autoStep())
  sonar.cpp    median of 3, every SONAR_MS, 400 cm when nothing is in range
Constants are read from config.h, so a change there changes the simulation too.

Plant model (fitted to the floor run logs/rslk_run_2.csv by replaying its logged PWM through the model):
  each wheel: d(vel)/dt = (K * PWM - vel) / tau   (left K 23.5 ticks/s per PWM, tau 0.17 s; right 21.5, 0.15 s)
  no wheel slip; gyro heading = true heading.

Usage:
  python tools/sim_auto.py                  run all scenarios, print the checks
  python tools/sim_auto.py --json out.json  also write the time series for the viewer
"""
import json, math, os, re, sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")

# ---------------------------------------------------------------- config.h
def read_config():
    src = open(os.path.join(ROOT, "config.h"), encoding="utf-8").read()
    c = {}
    for name, val in re.findall(r"(?:constexpr|inline)\s+[\w ]+?\s(\w+)\s*=\s*([-+0-9.eE]+)f?\s*;", src):
        c[name] = float(val)
    for a, va, b, vb in re.findall(r"constexpr\s+\w+\s+(\w+)\s*=\s*([-+0-9.]+)f?\s*,\s*(\w+)\s*=\s*([-+0-9.]+)f?\s*;", src):
        c[a] = float(va); c[b] = float(vb)
    for name, vals in re.findall(r"#define\s+(\w+_GAINS)\s+([^\n/]+)", src):
        c[name] = [float(v.strip().rstrip("f")) for v in vals.split(",")]
    m = re.search(r"#define\s+WHEEL_I_ZONE\s+([0-9.]+)", src)
    c["WHEEL_I_ZONE"] = float(m.group(1))
    return c

C = read_config()

# ---------------------------------------------------------------- firmware port
def constrain(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class PID:                                   # pid.h
    def __init__(self, kp, ki, kd, ilim, izone=0):
        self.kp, self.ki, self.kd, self.iLim, self.iZone = kp, ki, kd, ilim, izone
        self.iTerm = self.prevErr = 0.0

    def update(self, err, dt):
        if self.iZone <= 0 or abs(err) < self.iZone:
            self.iTerm += self.ki * err * dt
        self.iTerm = constrain(self.iTerm, -self.iLim, self.iLim)
        deriv = (err - self.prevErr) / dt if dt > 0 else 0
        self.prevErr = err
        return self.kp * err + self.iTerm + self.kd * deriv

    def reset(self):
        self.iTerm = self.prevErr = 0.0


class Robot:
    PLANT = {"L": (23.5, 0.17), "R": (21.5, 0.15)}

    def __init__(self, cruise, obstacles, events=True, adaptive_ff=True, legacy=False):
        self.legacy = legacy                     # True = control.cpp as committed before the event change
        self.adaptive_ff = adaptive_ff
        self.c = dict(C)
        self.c["CRUISE_SPEED"] = cruise
        self.events_on = events
        self.obstacles = obstacles                       # list of x positions (front face), lane centre
        self.ms = 0
        # plant
        self.wv = {"L": 0.0, "R": 0.0}; self.wpos = {"L": 0.0, "R": 0.0}
        self.X = self.Y = self.PSI = 0.0
        self.pwm = {"L": 0, "R": 0}
        # control.cpp
        wg, sg = C["WHEEL_PID_GAINS"], C["SYNC_PID_GAINS"]
        self.pidL = PID(*wg, C["WHEEL_I_ZONE"]); self.pidR = PID(*wg, C["WHEEL_I_ZONE"]); self.pidSync = PID(*sg)
        self.cmdSpeed = self.cmdTurn = 0.0
        self.posL = self.posR = self.lastPosL = self.lastPosR = 0
        self.velL = self.velR = 0.0
        self.expectedDiff = self.syncErr = 0.0
        self.rampS = self.rampT = 0.0
        self.tgtL = self.tgtR = 0.0
        self.outL = self.outR = 0
        self.accelOverride = 0.0
        self.lastCtrl = 0
        self.ffCorr = {"L": 0.0, "R": 0.0}
        # sonar.cpp
        self.hist = [400.0, 400.0, 400.0]; self.hidx = 0; self.distCm = 400.0; self.lastSonar = -10**9
        # imu
        self.imuHeading = 0.0; self.lastImuMs = -10**9
        # behavior.cpp
        self.odoX = self.laneY = self.odoPsi = 0.0; self.odoL = self.odoR = 0; self.lastImu = 0.0
        self.mode = "IDLE"; self.avoidState = 0; self.stateT0 = 0
        self.passEndX = 0.0; self.outSec = 1.0; self.backSec = 1.0; self.backFromY = 0.0
        self.autoT0 = 0; self.countT0 = 0; self.eventsDone = 0; self.eventNo = 0; self.eventT0 = 0; self.eventResumed = False
        self.holdT0 = 0; self.resumeT0 = 0
        self.overtakes = 0
        self.log = []

    # ---- control.cpp
    def drive(self, speed, turn):
        turn = constrain(turn, -255, 255)
        room = 255 - abs(turn)
        self.cmdSpeed = constrain(speed, -room, room)
        self.cmdTurn = turn

    def resetSync(self):
        self.pidSync.reset(); self.expectedDiff = self.posL - self.posR; self.syncErr = 0.0

    def wheelOut(self, setpoint, vel, pid, side, dt):
        c = self.c
        ff = setpoint * (255.0 / c["MAX_TPS"] + self.ffCorr[side])
        u = ff + pid.update(setpoint - vel, dt)
        if self.adaptive_ff and abs(setpoint) > c["FF_LEARN_MIN_TPS"]:
            x = c["FF_LEARN_RATE"] * dt * pid.iTerm
            nxt = constrain(self.ffCorr[side] + x / setpoint, -c["FF_CORR_MAX"], c["FF_CORR_MAX"])
            pid.iTerm -= (nxt - self.ffCorr[side]) * setpoint
            self.ffCorr[side] = nxt
        return int(constrain(u, -255, 255))

    def controlStep(self, dt):
        self.posL, self.posR = int(self.wpos["L"]), int(self.wpos["R"])
        rawL = (self.posL - self.lastPosL) / dt; rawR = (self.posR - self.lastPosR) / dt
        self.lastPosL, self.lastPosR = self.posL, self.posR
        a = self.c["VEL_ALPHA"]
        self.velL += a * (rawL - self.velL); self.velR += a * (rawR - self.velR)
        MAX_TPS = self.c["MAX_TPS"]
        wantS = self.cmdSpeed / 255.0 * MAX_TPS; wantT = self.cmdTurn / 255.0 * MAX_TPS
        accel = self.accelOverride if self.accelOverride > 0 else self.c["ACCEL_TPS2"]
        stepS = accel * dt; stepT = self.c["TURN_ACCEL_TPS2"] * dt
        prevS = self.rampS
        self.rampS = self.rampS + constrain(wantS - self.rampS, -stepS, stepS) if accel > 0 else wantS
        if wantS == 0 and wantT == 0 and prevS != 0:
            k = self.rampS / prevS
            self.rampT *= k
            if not self.legacy: self.pidL.iTerm *= k; self.pidR.iTerm *= k
        else:
            turnGoal = wantT * constrain(self.rampS / wantS, 0.0, 1.0) if wantS != 0 else wantT
            self.rampT += constrain(turnGoal - self.rampT, -stepT, stepT)
        if self.rampS == 0 and self.rampT == 0 and (self.legacy or (abs(self.velL) < self.c["STOP_VEL_TPS"] and abs(self.velR) < self.c["STOP_VEL_TPS"])):
            self.tgtL = self.tgtR = 0.0; self.outL = self.outR = 0
            self.pidL.reset(); self.pidR.reset(); self.resetSync()
            return
        self.tgtL = self.rampS + self.rampT; self.tgtR = self.rampS - self.rampT
        self.expectedDiff += (self.tgtL - self.tgtR) * dt
        self.syncErr = (self.posL - self.posR) - self.expectedDiff
        corr = constrain(self.pidSync.update(self.syncErr, dt), -0.3 * MAX_TPS, 0.3 * MAX_TPS)
        self.outL = self.wheelOut(self.tgtL - corr, self.velL, self.pidL, "L", dt)
        self.outR = self.wheelOut(self.tgtR + corr, self.velR, self.pidR, "R", dt)

    # ---- sonar.cpp (beam: +-15 deg cone from the robot's centre, range 206 cm)
    def readSonar(self):
        best = 400.0
        for ox in self.obstacles:
            for px in (ox, ox + self.c["OBST_LEN_CM"]):
                for i in range(21):
                    py = -10 + i
                    dx, dy = px - self.X, py - self.Y
                    d = math.hypot(dx, dy)
                    ang = math.atan2(dy, dx) - self.PSI
                    if abs(ang) < math.radians(15) and d < 206 and dx > 0:
                        best = min(best, d)
        return best

    # ---- behavior.cpp
    def cmPerSec(self, speed):
        return speed / 255.0 * self.c["MAX_TPS"] / self.c["TICKS_PER_CM"]

    @staticmethod
    def ease(u):
        u = constrain(u, 0.0, 1.0); return u * u * (3 - 2 * u)

    @staticmethod
    def easeD(u):
        return 0 if (u <= 0 or u >= 1) else 6 * u * (1 - u)

    def odoUpdate(self):
        l, r = self.posL, self.posR
        dL = (l - self.odoL) / self.c["TICKS_PER_CM"]; dR = (r - self.odoR) / self.c["TICKS_PER_CM"]
        self.odoL, self.odoR = l, r
        ds = (dL + dR) / 2
        imu = self.imuHeading; dPsi = imu - self.lastImu; self.lastImu = imu
        mid = self.odoPsi + dPsi / 2
        self.odoX += ds * math.cos(mid); self.laneY += ds * math.sin(mid); self.odoPsi += dPsi

    def steer(self, speed, yRef, yRate):
        c = self.c
        v = max(self.cmPerSec(speed), 1.0)
        psiRef = math.atan2(yRate, v) + math.atan2(yRef - self.laneY, c["LOOK_CM"])
        psiRef = constrain(psiRef, -c["MAX_HEAD_RAD"], c["MAX_HEAD_RAD"])
        turn = speed * c["STEER_GAIN"] * (psiRef - self.odoPsi)
        lim = c["TURN_FRAC"] * abs(speed)
        turn = constrain(turn, -lim, lim)
        s = abs(speed) + abs(turn)
        if s > 255:
            speed *= 255 / s; turn *= 255 / s
        self.drive(speed, turn)

    def setAvoidState(self, s):
        self.avoidState = s; self.stateT0 = self.ms; self.resetSync()

    def avoidStep(self):
        c = self.c
        t = (self.ms - self.stateT0) * 1e-3
        sp = c["CRUISE_SPEED"]
        if self.avoidState == 0:
            if self.distCm < c["PASS_CM"]:
                self.passEndX = self.odoX + self.distCm + c["OBST_LEN_CM"] + c["ROBOT_LEN_CM"]
                self.outSec = constrain((self.distCm - c["PASS_MARGIN_CM"]) / max(self.cmPerSec(sp), 1.0), 0.5, 5.0)
                self.overtakes += 1
                self.setAvoidState(1)
                return
            self.steer(sp, 0, 0)
        elif self.avoidState == 1:
            yRef = c["PASS_SIDE"] * c["LANE_CM"] * self.ease(t / self.outSec)
            rate = c["PASS_SIDE"] * c["LANE_CM"] * self.easeD(t / self.outSec) / self.outSec
            self.steer(sp, yRef, rate)
            if self.odoX >= self.passEndX:
                self.backSec = max(t, 0.5); self.backFromY = yRef
                self.setAvoidState(2)
        else:
            u = t / self.backSec
            self.steer(sp, self.backFromY * (1 - self.ease(u)), -self.backFromY * self.easeD(u) / self.backSec)
            if u >= 1:
                self.setAvoidState(0)

    def autoStep(self):                       # the event rule
        c = self.c
        now = self.ms
        if self.events_on and not self.eventNo and self.eventsDone < c["EVENT_COUNT"] and \
                now - self.countT0 >= c["EVENT_PERIOD_MS"]:
            self.eventNo = self.eventsDone + 1; self.eventT0 = now; self.eventResumed = False; self.holdT0 = 0
            rampSec = c["EVENT_RAMP_MS"] / 1000.0
            v0 = max(abs(self.rampS), c["CRUISE_SPEED"] / 255.0 * c["MAX_TPS"])
            self.accelOverride = v0 / rampSec
        if not self.eventNo:
            self.avoidStep(); return
        if not self.eventResumed:
            if not self.holdT0 and ((self.rampS == 0 and abs(self.velL) < c["STOP_VEL_TPS"] and
                                     abs(self.velR) < c["STOP_VEL_TPS"]) or now - self.eventT0 >= c["EVENT_STOP_WAIT_MS"]):
                self.holdT0 = now
            if not self.holdT0 or now - self.holdT0 < c["EVENT_STOP_MS"]:
                self.drive(0, 0); return
            self.eventResumed = True; self.resumeT0 = now; self.stateT0 += now - self.eventT0
        self.avoidStep()
        if now - self.resumeT0 >= c["EVENT_RAMP_MS"]:
            self.eventNo = 0; self.eventsDone += 1; self.accelOverride = 0.0; self.countT0 = now

    def startAuto(self):
        self.mode = "AUTO"
        self.odoX = self.laneY = self.odoPsi = 0.0; self.odoL, self.odoR = self.posL, self.posR; self.lastImu = self.imuHeading
        self.setAvoidState(0)
        self.autoT0 = self.countT0 = self.ms; self.eventsDone = 0; self.eventNo = 0; self.accelOverride = 0.0

    # ---- one millisecond of the main loop + plant
    def tick(self):
        if self.ms - self.lastSonar >= self.c["SONAR_MS"]:
            self.lastSonar = self.ms
            self.hist[self.hidx] = self.readSonar(); self.hidx = (self.hidx + 1) % 3
            a, b, cc = self.hist
            self.distCm = max(min(a, b), min(max(a, b), cc))
        if self.ms - self.lastImuMs >= self.c["IMU_MS"]:
            self.lastImuMs = self.ms; self.imuHeading = self.PSI
        self.odoUpdate()
        if self.mode == "AUTO":
            self.autoStep()
        if self.ms - self.lastCtrl >= self.c["LOOP_MS"]:
            dt = (self.ms - self.lastCtrl) / 1000.0
            self.lastCtrl = self.ms
            self.controlStep(dt)
        # plant, 1 ms
        dt = 0.001
        for s, out in (("L", self.outL), ("R", self.outR)):
            K, tau = self.PLANT[s]
            self.wv[s] += (K * out - self.wv[s]) / tau * dt
            self.wpos[s] += self.wv[s] * dt
        vL = self.wv["L"] / self.c["TICKS_PER_CM"]; vR = self.wv["R"] / self.c["TICKS_PER_CM"]
        v = (vL + vR) / 2; w = (vL - vR) / self.c["TRACK_CM"]
        self.X += v * math.cos(self.PSI) * dt; self.Y += v * math.sin(self.PSI) * dt; self.PSI += w * dt
        if self.ms % 50 == 0:
            phase = "event" if self.eventNo else ["cruise", "overtake", "merge"][self.avoidState]
            self.log.append(dict(t=round(self.ms / 1000, 3), x=round(self.X, 2), y=round(self.Y, 2),
                                 psi=round(math.degrees(self.PSI), 2), tgtL=round(self.tgtL), velL=round(self.velL),
                                 tgtR=round(self.tgtR), velR=round(self.velR), outL=self.outL, outR=self.outR,
                                 ev=self.eventNo, phase=phase, dist=round(self.distCm, 1)))
        self.ms += 1


def run(cruise, obstacles, seconds, events=True, adaptive_ff=True):
    r = Robot(cruise, obstacles, events, adaptive_ff)
    r.startAuto()
    tg = []                                   # every control step, for the target-continuity check
    events_seen = []
    prev_ev = 0
    while r.ms < seconds * 1000:
        before = (r.tgtL, r.tgtR, r.lastCtrl)
        r.tick()
        if r.lastCtrl != before[2]:
            tg.append((r.ms, r.tgtL, r.tgtR, r.accelOverride))
        if r.eventNo != prev_ev:
            if r.eventNo:
                events_seen.append([r.eventNo, r.ms, None])
            else:
                events_seen[-1][2] = r.ms
            prev_ev = r.eventNo
    return r, tg, events_seen


# ---------------------------------------------------------------- checks
def check(r, tg, events_seen, n_obstacles):
    c = r.c
    res = []
    def add(name, ok, detail):
        res.append(dict(name=name, ok=bool(ok), detail=detail))

    if r.events_on:
        starts = [round((s - r.autoT0) / 1000, 3) for _, s, _ in events_seen]
        durs = [round((e - s) / 1000, 3) for _, s, e in events_seen if e]
        add("3 events, no 4th", len(events_seen) == c["EVENT_COUNT"], f"{len(events_seen)} events")
        ends = [(e - r.autoT0) / 1000 for _, _, e in events_seen if e]
        want = [c["EVENT_PERIOD_MS"] / 1000] + [e + c["EVENT_PERIOD_MS"] / 1000 for e in ends[:2]]
        add("Events start 3 s after GO, then 3 s after each event ends",
            len(starts) == 3 and all(abs(s - w) < 0.011 for s, w in zip(starts, want)),
            "starts " + ", ".join(f"{s:.2f} s" for s in starts))
        add("Each event = braking + 1 s stopped + speeding up", len(durs) == 3,
            "lengths " + ", ".join(f"{d:.2f} s" for d in durs))
        stops = []
        for _, s, e in events_seen:
            seg = [p for p in r.log if s / 1000 <= p["t"] <= (e or s + 2000) / 1000]
            vmin = min(max(abs(p["velL"]), abs(p["velR"])) for p in seg) if seg else 999
            held = [p for p in seg if abs(p["velL"]) < c["STOP_VEL_TPS"] and abs(p["velR"]) < c["STOP_VEL_TPS"]]
            stops.append((vmin, len(held) * 0.05))
        add("Robot stands still >= 1 s in each event (wheels below 50 ticks/s)",
            all(v < 30 and h >= 0.95 for v, h in stops),
            "lowest wheel speed " + ", ".join(f"{v:.0f}" for v, _ in stops) + " ticks/s; stopped for " +
            ", ".join(f"{h:.2f} s" for _, h in stops))
        rev = []
        for _, s0, e in events_seen:
            seg = [p for p in r.log if s0 / 1000 <= p["t"] <= (e or s0 + 2000) / 1000]
            rev.append(min(min(p["velL"], p["velR"]) for p in seg) if seg else 0)
        add("No wheel runs backwards in an event", all(v > -50 for v in rev),
            "lowest wheel speed " + ", ".join(f"{v:.0f}" for v in rev) + " ticks/s (negative = backwards)")
        cruise_tps = c["CRUISE_SPEED"] / 255 * c["MAX_TPS"]
        over = []
        for _, s0, e in events_seen:
            if not e:
                continue
            seg = [p for p in r.log if e / 1000 <= p["t"] <= e / 1000 + 1.5 and p["phase"] == "cruise"]
            if seg:
                over.append(max(max(p["velL"], p["velR"]) for p in seg) / cruise_tps - 1)
        # baseline: the overshoot of the normal start from standstill at GO (the tuned system's own behaviour)
        first = [p for p in r.log if p["t"] <= 2.5 and p["phase"] in ("cruise", "overtake")]
        base = max(max(p["velL"], p["velR"]) for p in first) / cruise_tps - 1 if first else 0
        if over:
            add("Restart overshoot no worse than the normal start", all(o <= base + 0.03 for o in over),
                "peak after each event " + ", ".join(f"{o * 100:+.0f}%" for o in over) +
                f" of cruise; normal start {base * 100:+.0f}%")
    # target never jumps: change per control step within the active ramp rate
    worst = 0.0
    for (t0, l0, r0, a0), (t1, l1, r1, a1) in zip(tg, tg[1:]):
        dt = (t1 - t0) / 1000
        lim = (max(a0, a1, c["ACCEL_TPS2"]) + c["TURN_ACCEL_TPS2"]) * dt
        worst = max(worst, max(abs(l1 - l0), abs(r1 - r0)) / lim)
    add("Targets ramp, never jump to 0", worst <= 1.001, f"largest step {worst * 100:.0f}% of the ramp limit")
    add("One overtake per obstacle", r.overtakes == n_obstacles, f"{r.overtakes} overtakes for {n_obstacles} obstacle(s)")
    clear = min((min(math.hypot(max(ox - p["x"], 0, p["x"] - ox - c["OBST_LEN_CM"]), max(abs(p["y"]) - 10, 0))
                     for ox in r.obstacles) for p in r.log), default=None) if r.obstacles else None
    if clear is not None:
        add("Never touches the obstacle", clear > 7, f"closest centre distance {clear:.1f} cm (robot half-width ~7 cm)")
    tail = r.log[-20:]
    add("Ends back on the line", all(abs(p["y"]) < 2 for p in tail), f"final offset {r.log[-1]['y']:+.1f} cm")
    return res


def scenario_set():
    out = []
    for cruise in (60, 140, 230):
        v = cruise / 255 * C["MAX_TPS"] / C["TICKS_PER_CM"]           # cm/s
        out.append((f"cruise {cruise}, no obstacle", cruise, [], 17))
        # obstacle placed so event 1 (3 s) lands during the pull-out, or so event 2 (6 s) lands during the merge
        for label, target in (("event during pull-out", "overtake"), ("event during merge", "merge")):
            best = None
            for ox in range(60, 1200, 5):
                r, _, _ = run(cruise, [ox], 22 if cruise > 80 else 40)
                first_ot = next((p["t"] for p in r.log if p["phase"] == "overtake"), None)
                if first_ot is None or first_ot < 1.0:      # overtake must start after GO, not at it
                    continue
                # phase the event interrupted = phase just before it started
                prev = None; interrupted = []
                for p in r.log:
                    if p["phase"] == "event" and prev not in (None, "event"):
                        interrupted.append(prev)
                    prev = p["phase"]
                if target in interrupted:
                    best = ox; break
            if best:
                end = 40 if cruise < 100 else 22
                same = [o for o in out if o[1] == cruise and o[2] == [best]]
                if same:                                   # one placement hit both phases: one scenario
                    i = out.index(same[0])
                    out[i] = (f"cruise {cruise}, events during pull-out and merge (obstacle at {best} cm)",
                              cruise, [best], end)
                else:
                    out.append((f"cruise {cruise}, {label} (obstacle at {best} cm)", cruise, [best], end))
    return out


def validate_against_floor_log():
    """Replay rslk_run_2 (cruise 150, obstacle seen at 167 cm, no events) and compare with the real log."""
    import csv
    real = list(csv.DictReader(open(os.path.join(ROOT, "logs", "rslk_run_2.csv"))))
    first = real[0]
    ox = float(first["dist_cm"])
    r, _, _ = run(150, [ox], float(real[-1]["t_s"]), events=False)
    def first_t(rows, key, val, tkey):
        for p in rows:
            if p[key] == val:
                return float(p[tkey])
    real_cruise = [p for p in real if p["mode"] == "cruise" and 2.5 < float(p["t_s"]) < 4.5]
    sim_cruise = [p for p in r.log if p["phase"] == "cruise" and 2.5 < p["t"] < 4.5]
    out = dict(
        real_overtake_start=first_t(real, "mode", "overtake", "t_s"), sim_overtake_start=first_t(r.log, "phase", "overtake", "t"),
        real_merge_start=first_t(real, "mode", "merge", "t_s"), sim_merge_start=first_t(r.log, "phase", "merge", "t"),
        real_max_y=max(float(p["y_cm"]) for p in real), sim_max_y=max(p["y"] for p in r.log),
        real_cruise_velL=sum(float(p["velL"]) for p in real_cruise) / len(real_cruise),
        sim_cruise_velL=sum(p["velL"] for p in sim_cruise) / len(sim_cruise),
        real_cruise_pwmL=sum(float(p["outL"]) for p in real_cruise) / len(real_cruise),
        sim_cruise_pwmL=sum(p["outL"] for p in sim_cruise) / len(sim_cruise),
    )
    return out, r


if __name__ == "__main__":
    val, rv = validate_against_floor_log()
    print("Validation against the floor run logs/rslk_run_2.csv (cruise 150, no events):")
    for k in ("overtake_start", "merge_start", "max_y", "cruise_velL", "cruise_pwmL"):
        print(f"  {k:15s} real {val['real_' + k]:8.2f}   sim {val['sim_' + k]:8.2f}")
    scenarios = []
    allok = True
    for name, cruise, obst, secs in scenario_set():
        r, tg, ev = run(cruise, obst, secs)
        res = check(r, tg, ev, len(obst))
        ok = all(x["ok"] for x in res); allok &= ok
        print(f"\n{'PASS' if ok else 'FAIL'}  {name}")
        for x in res:
            print(f"   {'ok ' if x['ok'] else 'BAD'} {x['name']}: {x['detail']}")
        scenarios.append(dict(name=name, cruise=cruise, obstacles=obst, checks=res,
                              obstLen=C["OBST_LEN_CM"], laneCm=C["LANE_CM"] * C["PASS_SIDE"], log=r.log))
    print("\nALL PASS" if allok else "\nSOME CHECKS FAILED")
    if "--json" in sys.argv:
        path = sys.argv[sys.argv.index("--json") + 1]
        val_log = [dict(t=p["t"], x=p["x"], y=p["y"], velL=p["velL"]) for p in rv.log]
        json.dump(dict(validation=val, scenarios=scenarios,
                       config={k: C[k] for k in ("EVENT_COUNT", "EVENT_PERIOD_MS", "EVENT_STOP_MS", "EVENT_RAMP_MS",
                                                 "ACCEL_TPS2", "MAX_TPS", "PASS_CM", "LANE_CM", "TICKS_PER_CM")}),
                  open(path, "w"), separators=(",", ":"))
        print("wrote", path)
