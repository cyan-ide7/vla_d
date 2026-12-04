"""Follow policy v2 for the test relay (untracked; pure Python so it can be replayed offline).

Used by vla_relay.py only when --policy v2 is given; without the flag the relay's original
live logic runs unchanged (S3 / S4a behaviour stays reproducible). The relay keeps: the 5 m
standoff, the 3 m altitude, the epoch throttle, the host-silence hold, the hold on a LOST
track, the foreign-objective stand-down, the clamps and the 3 m/s cap. No world names or
coordinates and no simulator truth here: inputs are the host tracker's estimate and the
vehicle's own state.

Rules (user, 2026-11-12):
  R1  target inside the standoff but farther than R1_MIN_M: send no goal that moves the drone
      away (position and heading stay, the camera stays on the target).
  R2  the tracked target closes faster than CLOSING_MPS and its predicted straight path passes
      within MISS_M of the drone within TCA_S: step aside to the nearest point SIDE_M to the
      side of that path. Outranks R1.
  R3  a stale track does not stop a step-aside that has begun; it is finished first.
  R4  detections stopped (COASTING / REACQUIRING, host alive) for more than STALE_S: re-acquire
      instead of holding. If the camera already points at the predicted position from at least
      REACQ_NEAR_M away, wait there. Otherwise fly so that the last motion is TOWARD the
      prediction and ends REACQ_STANDOFF_M short of it on the drone's side: directly when the
      drone is at least REACQ_DIRECT_M away, else via a back-off point REACQ_BACKOFF_M away.
      Never a goal within REACQ_STANDOFF_M of the prediction. The prediction runs PREDICT_MAX_S
      after the last detection, then freezes. REACQ_TIMEOUT_S after the last detection: hold.
  LEAD_S > 0: the standoff goal is computed from the target position predicted LEAD_S ahead
      with the tracked velocity; no lead under LEAD_MIN_SPEED_MPS. DROPPED (supervisor 2026-11-12):
      kept in the code, default 0; it collides with the relay's 4 m separation guard (S4c).

Additions approved 2026-11-12 (third brief):
  (a) MIN_STEP_M: no new epoch for a goal closer than this to the drone; the relay re-sends the
      last goal instead (min_step_blocks(); holds and step-asides exempt). Planner trace: a short
      goal is routed through a stale lattice anchor up to 2.83 m away.
  (b) the calm-velocity rule also rejects estimates taken while the drone's own horizontal speed
      exceeds CALM_MAX_DRONE_SPEED_MPS (S4c: a false R2 on a velocity estimated while the drone flew
      in at up to 3.6 m/s).
  (c) class "car": R2's miss distance is measured to the car footprint (MISS_M + CAR_FOOTPRINT_M);
      step-aside SIDE_M (6 m) as for persons. (The tracker caps the car's re-acquire gate at 6 m.)
  (d) S5a attempt 1 (2026-11-12): a PARKED car's tracked speed read p50 0.46, p95 4.1 m/s while the
      drone moved around it (standing person: p95 0.08), and fired R2 on it. For class car the
      velocity counts only when the car is MOVING: track at least CAR_MIN_AGE_S old (since its last
      start) and its tracked speed >= CAR_MOVING_MPS over the last CAR_MOVING_WINDOW_S; otherwise the
      car's velocity is taken as zero (for R2, the prediction and the calm-velocity memory).
      REPLACED 2026-11-12 (supervisor step 2) by the MotionVerdict below; attempt-2 code kept in
      scratch vla_follow_policy.s5a_attempt2.py.
  (e) MOVING VERDICT with hysteresis (MotionVerdict, per class; supervisor 2026-11-12):
      ON  when the last N fresh, calm-accepted measurements all have tracked speed >= ON with a
          consistent heading (every velocity within SPREAD of their circular mean), within 2 s;
          or when the last >= 4 fresh positions (>= 0.6 s, <= 1.5 s) move steadily AWAY from the
          drone (net speed >= ON, monotonic along the net direction, range grows >= 0.5 m).
      OFF when the last N_OFF fresh, calm-accepted measurements all have speed < OFF.
      Reset (not moving) when the track restarts; frozen while COASTING / REACQUIRING.
      R2 starts only with the verdict ON and a velocity from the current, fresh, calm-accepted
      estimate (never a stale one or the calm memory). Class car: the velocity is zero unless
      the verdict is ON (as d). Class pedestrian: the verdict gates R2 only.
      After S5a attempt 3 (R2 on ONE velocity sample pointing at the drone while the car drove away
      after a 90 deg turn): R2 also needs the ON criterion to hold NOW on the last N calm velocities
      ending with the current one (r2_ok), and no R2 while fresh positions show the target moving
      away (range +0.3 m in 1 s). Rule (a) exempts follow goals while the target's verdict is ON.
  D1 (supervisor 2026-11-12, S5d): class car. When a moving car's verdict goes OFF (it stops) while
      tracked, the drone moves to an offset D1_LAT_M lateral to the car's last heading and D1_ALONG_M
      back along it (behind the stop, on the drone's own side of the car's path: the relay has no map,
      so "more clearance" is not judged here), via a point D1_PRE_M farther out so that the last motion
      faces the car (the camera follows the motion). Heading from fresh POSITIONS (last D1_HEAD_S s).
      Held while the car stands (at most D1_MAX_S, then the normal 5 m standoff resumes). When the car
      moves again: R2 first (unchanged backup); otherwise, while it closes on the drone, the offset is
      kept until it stops closing plus PASS_MARGIN_S; then normal following.
      D1 dodge (model gate 2026-11-12: R2 needs ~1.3 s of velocity build-up and 5 consistent samples, too
      late for a car that drives straight back at the offset): while D1 holds, as soon as D1_DODGE_HITS
      consecutive fresh POSITIONS lie >= D1_DODGE_M from the car's stop point on a line whose forward
      extension passes within MISS_M + CAR_FOOTPRINT_M of the drone, step aside SIDE_M perpendicular to
      that line on the drone's side (logged as rule R2, why d1_dodge, so every R2 exemption applies).
"""
from __future__ import annotations

import math


class MotionVerdict:
    """(e) Is the target moving? Hysteresis on fresh measurements; positions only for 'moving away'."""
    PARAMS = {  # class: (ON m/s, OFF m/s, N on, N off, heading spread deg)
        "car": (1.0, 0.5, 5, 5, 30.0),
        # person: S4b attempt 4's passing R2 fired on the 2nd fresh sample after the person
        # started walking from 4.8 m (0.32, 0.56 m/s); a standing person reads p95 0.08 m/s.
        "pedestrian": (0.3, 0.15, 2, 5, 30.0),
    }
    WINDOW_S = 2.0
    POS_MIN_N, POS_MIN_SPAN_S, POS_MAX_SPAN_S, POS_RANGE_GAIN_M = 4, 0.6, 1.5, 0.5
    R2_AWAY_GAIN_M = 0.3

    def __init__(self, cls):
        self.on, self.off, self.n_on, self.n_off, spread = self.PARAMS.get(cls, self.PARAMS["car"])
        self.spread = math.radians(spread)
        self.moving, self.why = False, "init"
        self.hist = []  # fresh, calm-accepted (t, vx, vy)
        self.pos = []   # fresh (t, x, y, range to drone)

    def reset(self):
        self.moving, self.why, self.hist, self.pos = False, "reset", [], []

    def update(self, t, v, xy, drone, calm):
        """One fresh measurement (a new tracker update). calm: velocity accepted by the calm rules."""
        self.pos = [p for p in self.pos if t - p[0] <= self.POS_MAX_SPAN_S] + [
            (t, xy[0], xy[1], math.hypot(xy[0] - drone[0], xy[1] - drone[1]))]
        if calm:
            self.hist = [h for h in self.hist if t - h[0] <= self.WINDOW_S] + [(t, v[0], v[1])]
        if not self.moving:
            last = self.hist[-self.n_on:]
            if len(last) == self.n_on and min(math.hypot(h[1], h[2]) for h in last) >= self.on:
                ang = [math.atan2(h[2], h[1]) for h in last]
                mean = math.atan2(sum(map(math.sin, ang)), sum(map(math.cos, ang)))
                if max(abs(math.remainder(a - mean, 2.0 * math.pi)) for a in ang) <= self.spread:
                    self.moving, self.why = True, "velocity"
                    return
            if self._moving_away():
                self.moving, self.why = True, "positions_away"
        elif calm:
            last = self.hist[-self.n_off:]
            if len(last) == self.n_off and max(math.hypot(h[1], h[2]) for h in last) < self.off:
                self.moving, self.why = False, "slow"

    def _moving_away(self):
        p = self.pos
        if len(p) < self.POS_MIN_N or p[-1][0] - p[0][0] < self.POS_MIN_SPAN_S:
            return False
        dt = p[-1][0] - p[0][0]
        dx, dy = p[-1][1] - p[0][1], p[-1][2] - p[0][2]
        net = math.hypot(dx, dy)
        if net / dt < self.on or p[-1][3] - p[0][3] < self.POS_RANGE_GAIN_M:
            return False
        ux, uy = dx / net, dy / net
        along = [(q[1] - p[0][1]) * ux + (q[2] - p[0][2]) * uy for q in p]
        return all(b >= a - 0.05 for a, b in zip(along, along[1:]))

    def r2_ok(self, t_now):
        """(e, after S5a 3) R2 may start only if the ON criterion holds NOW: the last N calm, fresh
        velocities, ending with the current update, all >= ON with a consistent heading; and the
        fresh positions of the last second do not show the target moving away (range +0.3 m)."""
        last = self.hist[-self.n_on:]
        if len(last) < self.n_on or abs(last[-1][0] - t_now) > 1e-6:
            return False
        if min(math.hypot(h[1], h[2]) for h in last) < self.on:
            return False
        ang = [math.atan2(h[2], h[1]) for h in last]
        mean = math.atan2(sum(map(math.sin, ang)), sum(map(math.cos, ang)))
        if max(abs(math.remainder(a - mean, 2.0 * math.pi)) for a in ang) > self.spread:
            return False
        p = [q for q in self.pos if self.pos[-1][0] - q[0] <= 1.0]
        return not (len(p) >= 2 and p[-1][3] - p[0][3] >= self.R2_AWAY_GAIN_M)

    def velocity_from_positions(self):
        p = self.pos
        if len(p) < 2 or p[-1][0] - p[0][0] <= 0.0:
            return None
        dt = p[-1][0] - p[0][0]
        return ((p[-1][1] - p[0][1]) / dt, (p[-1][2] - p[0][2]) / dt)


class FollowPolicy:
    R1_MIN_M = 3.5
    CLOSING_MPS = 0.35      # attempt 2: 0.5 fired 0.67 s after the turn
    MISS_M = 3.0
    TCA_S = 5.0
    SIDE_M = 6.0            # "at least 4 m to the side"; attempt 1 (5 m, recomputed) ended 2 m off the path
    PASS_MARGIN_S = 1.5     # stay at the side goal until the target should be past, plus this
    PASS_MIN_SPEED_MPS = 0.8
    CALM_YAW_RATE = 0.35    # rad/s: above this the camera swings and the tracked velocity is not trusted
    CALM_MAX_AGE_S = 10.0
    SIDE_DONE_M = 0.8       # step-aside finished: this close to its goal ...
    SIDE_DONE_MPS = 0.5     # ... and this slow, or after SIDE_MAX_S
    SIDE_MAX_S = 10.0
    STALE_S = 2.0           # the relay's own staleness line (STALE_SILENT_S)
    STALE_SIGMA_M = 3.0
    START_SIGMA_M = 1.5
    PREDICT_TRACK_S = 1.0   # prediction while TRACKING (the relay's PREDICT_MAX_S)
    PREDICT_MAX_S = 8.0
    REACQ_TIMEOUT_S = 15.0
    REACQ_STANDOFF_M = 5.0
    REACQ_NEAR_M = 4.5
    REACQ_DIRECT_M = 6.0
    REACQ_BACKOFF_M = 8.0
    REACQ_POINTING_RAD = math.radians(40.0)
    # S12-6 W4 (R4 corner clip; relay --r4-clip, default OFF so today's relay is unchanged): once the target has been
    # silent R4_CLIP_AFTER_S (the tracker's REACQUIRING), the predicted displacement from the last measurement grows
    # with the tracker's own coasted-velocity decay (R4_COAST_TAU_S = vla_track coast_velocity_decay_tau_s) and is
    # clipped to the re-acquire gate R4_CLIP_GATE_M around that measurement (s11_design E5 "Lost target"). Before that
    # the prediction is today's. Cars only (the 6 m gate is the car's; persons keep theirs). s12_lad_hide_b: a car turning on the spot left a stale velocity that carried R4's
    # goal 16.2 m from the car (ABORT wrong target).
    R4_CLIP = False
    R4_CLIP_AFTER_S = 2.0
    R4_CLIP_GATE_M = 6.0
    R4_COAST_TAU_S = 6.0
    LEAD_MIN_SPEED_MPS = 0.3
    MIN_STEP_M = 3.0               # (a)
    MIN_STEP_REST_MPS = 0.5        # (a) applies only while the drone is at rest (replay 2026-11-12:
                                   # while following, goals sit 1.5-1.8 m ahead of a moving drone)
    CALM_MAX_DRONE_SPEED_MPS = 1.5  # (b)
    CAR_FOOTPRINT_M = 2.2          # (c): half-diagonal of the 4.00 x 2.14 m car
    D1_ENABLED = False  # opt-in (relay --d1): without a map D1 can aim at a building (S5c replay: inside B3)
    D1_LAT_M, D1_ALONG_M, D1_PRE_M = 6.0, 5.0, 2.5
    D1_HEAD_S, D1_MIN_DISP_M = 5.0, 2.0
    D1_MAX_S = 20.0
    D1_ARRIVE_M = 0.8
    D1_EDGE_M = 9.0  # D1 side choice: the offset needs this much room to the relay's clamp box (6 m dodge + margin)
    D1_DODGE_BACK_DEG = 45.0  # model sweep 2026-11-12: 0 deg -> 2.46 m box head-on at 1.5 m/s, 45 deg -> 3.20
    # S10 (D): while D1 holds, the D1 dodge is checked before the plain R2 (s9_dodge: R2 fired 0.69 s
    # after the car set off, before the dodge, and the box fell to 3.09 m). Chosen by the model
    # (s10_dodge_variants.py): the variant with the larger minimum box over path offsets 0/+-1/+-2 m.
    # REVERTED after s10_dodge (abort 1.98 m, box 1.31): dodge-first fired the D1 dodge, whose direction comes from the
    # car's first 1.3 m from its stop (10.6 deg off the true path there) and whose 45 deg downstream tilt put the goal
    # 3.07 m beside the car's path; R2's line-of-sight step-aside (s9_dodge, box 3.09) stays first.
    D1_DODGE_FIRST = False
    D1_DODGE_M, D1_DODGE_HITS = 1.0, 2  # D1 dodge: the standing car has moved this far from its stop, on
                                        # this many consecutive fresh positions, on a line toward the drone

    def __init__(self, standoff_m: float, lead_s: float = 0.0):
        self.drone_speed = 0.0
        self.prev_state = None
        self.verdicts = {}          # (e) class -> MotionVerdict
        self.last_update_t = None   # (e) tracker update stamp of the last fresh estimate seen
        self.v_current = False      # (e) this estimate's velocity is fresh and calm-accepted
        self.car_moving = False     # kept for logs: the car verdict
        self.d1 = None              # D1 offset state
        self.bounds = None          # (x0, x1, y0, y1): the relay's goal clamp box, set by the relay (D1 side choice)
        self.d1_prev_moving = False
        self.d1_pos = []            # fresh car positions (t, x, y) for the D1 heading
        self.calm_rejected = 0  # estimates rejected by (b) only (counter for the logs)
        self.standoff_m = standoff_m
        self.lead_s = lead_s
        self.mode = "NORMAL"  # NORMAL | STEPASIDE | REACQ_BACKOFF | REACQ_APPROACH | D1_PRE | D1_HOLD | POST_DODGE
        self.dodge_u = None
        self.post_dodge_u = None
        self.side_goal = None
        self.side_t0 = 0.0
        self.backoff = None
        self.side_sgn = 1.0
        self.side_until = 0.0
        self.use_last_seen = False  # R4 second try: aim at the last SEEN position, not the prediction
        self.v_calm, self.v_calm_wall = None, -1e9
        self.prev_yaw, self.prev_wall = None, None

    # ---------------------------------------------------------------- helpers
    def calm(self, e, wall, yaw):
        """Is this estimate's velocity trustworthy: camera not swinging, track fresh, drone not fast (b)?"""
        rate = 0.0
        if self.prev_yaw is not None and wall > self.prev_wall:
            rate = abs(math.remainder(yaw - self.prev_yaw, 2.0 * math.pi)) / (wall - self.prev_wall)
        if self.prev_wall is None or wall - self.prev_wall >= 0.1:
            self.prev_yaw, self.prev_wall = yaw, wall
            self.yaw_rate = rate
        calm = getattr(self, "yaw_rate", 0.0) <= self.CALM_YAW_RATE and e["state"] == "TRACKING" and e["silent_s"] <= 0.4
        if calm and self.drone_speed > self.CALM_MAX_DRONE_SPEED_MPS:  # (b)
            calm = False
            self.calm_rejected += 1
        return calm

    def velocity(self, e, wall, calm, mv):
        """Tracked velocity, protected against camera swing: while the drone turns fast (or the
        track is not fresh) the last velocity seen with a calm camera is used instead."""
        if getattr(self, "v_force", None) is not None:  # D1 dodge: motion measured from positions
            if calm and mv.moving and math.hypot(e["v"][0], e["v"][1]) >= mv.on:
                self.v_force = None  # a calm, fresh velocity of a moving car takes over again
            else:
                return self.v_force
        if e.get("cls") == "car" and not mv.moving:  # (d/e): a car that is not moving has no velocity
            if calm:
                self.v_calm, self.v_calm_wall = (0.0, 0.0), wall
            return (0.0, 0.0)
        if e.get("cls") == "car" and mv.why == "positions_away" and math.hypot(e["v"][0], e["v"][1]) < mv.on:
            vp = mv.velocity_from_positions()  # (e) the filter lags a car that has just started
            if vp is not None:
                return vp
        if calm:
            self.v_calm, self.v_calm_wall = (e["v"][0], e["v"][1]), wall
            return self.v_calm
        if self.v_calm is not None and wall - self.v_calm_wall <= self.CALM_MAX_AGE_S:
            return self.v_calm
        return (e["v"][0], e["v"][1])

    def predicted(self, e, now_s, v=None):
        """Predicted target position (x, y): velocity carried PREDICT_TRACK_S while tracking,
        PREDICT_MAX_S after the last detection, then frozen."""
        cap = self.PREDICT_TRACK_S if e["state"] == "TRACKING" else self.PREDICT_MAX_S
        dt = min(max(now_s - e["t"], 0.0), cap)
        v = v if v is not None else getattr(self, "v_used", (e["v"][0], e["v"][1]))
        if (self.R4_CLIP and e.get("cls", "car") == "car" and e["state"] != "TRACKING"
                and dt > self.R4_CLIP_AFTER_S):
            # the R4 corner clip (see R4_CLIP): decaying velocity after R4_CLIP_AFTER_S, displacement within the gate
            span = self.R4_CLIP_AFTER_S + self.R4_COAST_TAU_S * (1.0 - math.exp(-(dt - self.R4_CLIP_AFTER_S) / self.R4_COAST_TAU_S))
            dx, dy = v[0] * span, v[1] * span
            n = math.hypot(dx, dy)
            if n > self.R4_CLIP_GATE_M:
                dx, dy = dx * self.R4_CLIP_GATE_M / n, dy * self.R4_CLIP_GATE_M / n
            return (e["x"][0] + dx, e["x"][1] + dy)
        return (e["x"][0] + v[0] * dt, e["x"][1] + v[1] * dt)

    @staticmethod
    def _toward(p, q, dist):
        """Point `dist` from p toward q (p + dist * unit(q - p)); q == p -> +x."""
        dx, dy = q[0] - p[0], q[1] - p[1]
        n = math.hypot(dx, dy)
        if n < 1e-6:
            return (p[0] + dist, p[1])
        return (p[0] + dist * dx / n, p[1] + dist * dy / n)

    def _side_goal(self, tgt, dxy, ux, uy, sgn):
        """The point SIDE_M to the chosen side of the target's path (through tgt along (ux, uy)),
        abeam of the drone."""
        along = dxy[0] * ux + dxy[1] * uy
        foot = (tgt[0] + ux * along, tgt[1] + uy * along)
        return (foot[0] - uy * sgn * self.SIDE_M, foot[1] + ux * sgn * self.SIDE_M)

    def _d1_start(self, e, drone, wall):
        """D1: offset behind the stop, D1_LAT_M to the drone's side of the car's last heading."""
        old = [q for q in self.d1_pos if e["t"] - q[0] <= self.D1_HEAD_S]
        if not old:
            return False
        c = (e["x"][0], e["x"][1])
        dx, dy = c[0] - old[0][1], c[1] - old[0][2]
        n = math.hypot(dx, dy)
        if n < self.D1_MIN_DISP_M:
            return False
        hx, hy = dx / n, dy / n
        nx, ny = -hy, hx
        lat = (drone[0] - c[0]) * nx + (drone[1] - c[1]) * ny
        sgn = 1.0 if lat >= 0.0 else -1.0
        if self.bounds is not None:
            # "more clearance": the relay has no map, but it knows its goal clamp box; a side whose
            # offset lies within D1_EDGE_M of the box edge (no room to dodge) loses to the other side
            def edge(sg):
                q = (c[0] - self.D1_ALONG_M * hx + sg * self.D1_LAT_M * nx, c[1] - self.D1_ALONG_M * hy + sg * self.D1_LAT_M * ny)
                x0, x1, y0, y1 = self.bounds
                return min(q[0] - x0, x1 - q[0], q[1] - y0, y1 - q[1])
            e_own, e_other = edge(sgn), edge(-sgn)
            if e_own < self.D1_EDGE_M <= e_other:
                sgn = -sgn
        P = (c[0] - self.D1_ALONG_M * hx + sgn * self.D1_LAT_M * nx, c[1] - self.D1_ALONG_M * hy + sgn * self.D1_LAT_M * ny)
        ux, uy = P[0] - c[0], P[1] - c[1]
        un = math.hypot(ux, uy)
        pre = (P[0] + self.D1_PRE_M * ux / un, P[1] + self.D1_PRE_M * uy / un)
        self.d1 = {"c": c, "P": P, "pre": pre, "t0": wall, "until": 0.0}
        self.mode = "D1_PRE"
        return True

    # ---------------------------------------------------------------- decision
    def _r2(self, wall, e, fresh, mv, d, dxy, tgt, drone, vx, vy, vt):
        """R2: step aside from a target whose predicted straight path passes the drone (None if not)."""
        # (e) R2 needs the moving verdict and this estimate's own fresh, calm velocity
        if fresh and mv.moving and self.v_current and mv.r2_ok(e["t"]) and d > 1e-6 and vt > 1e-6:
            closing = (vx * dxy[0] + vy * dxy[1]) / d
            if closing > self.CLOSING_MPS:
                tca = min(max((dxy[0] * vx + dxy[1] * vy) / (vt * vt), 0.0), self.TCA_S)
                miss = math.hypot(tgt[0] + vx * tca - drone[0], tgt[1] + vy * tca - drone[1])
                miss_m = self.MISS_M + (self.CAR_FOOTPRINT_M if e.get("cls") == "car" else 0.0)  # (c)
                if miss < miss_m:
                    ux, uy = vx / vt, vy / vt
                    lat = -dxy[0] * uy + dxy[1] * ux  # drone's signed offset to the left of the path
                    self.side_sgn = 1.0 if lat >= 0.0 else -1.0
                    # Sideways of the LINE OF SIGHT (positions only; the first velocity estimate
                    # after a turn is too rough to aim with), fixed for the whole manoeuvre.
                    lx, ly = dxy[0] / d, dxy[1] / d
                    self.side_goal = (drone[0] - ly * self.side_sgn * self.SIDE_M,
                                      drone[1] + lx * self.side_sgn * self.SIDE_M)
                    self.side_until = wall + d / max(vt, self.PASS_MIN_SPEED_MPS) + self.PASS_MARGIN_S
                    self.side_t0 = wall
                    self.mode = "STEPASIDE"
                    return {"act": "goal", "goal_xy": self.side_goal, "rule": "R2",
                            "why": f"step_aside_closing{closing:.1f}_miss{miss:.1f}_tca{tca:.1f}"}
        return None

    def _d1_dodge(self, wall, e, fresh, mv, d, dxy, tgt, drone, vx, vy, vt):
        """The D1 dodge: while D1 holds, the standing car has left its stop toward the drone (None if not)."""
        if self.mode in ("D1_PRE", "D1_HOLD") and fresh and e["silent_s"] <= 0.4:
            c0 = self.d1["c"]
            wx, wy = e["x"][0] - c0[0], e["x"][1] - c0[1]
            wn = math.hypot(wx, wy)
            hits = self.d1.get("hits", 0)
            if wn >= self.D1_DODGE_M and e["t"] != self.d1.get("hit_t"):
                self.d1["hit_t"], hits = e["t"], hits + 1
            elif wn < self.D1_DODGE_M:
                hits = 0
            self.d1["hits"] = hits
            if hits >= self.D1_DODGE_HITS:
                ux, uy = wx / wn, wy / wn
                ax, ay = drone[0] - c0[0], drone[1] - c0[1]
                along = ax * ux + ay * uy
                lat = -ax * uy + ay * ux
                if along > 0.0 and abs(lat) < self.MISS_M + self.CAR_FOOTPRINT_M:
                    sgn = 1.0 if lat >= 0.0 else -1.0
                    # sideways, tilted D1_DODGE_BACK_DEG away along the car's motion (more time before it arrives)
                    cb, sb = math.cos(math.radians(self.D1_DODGE_BACK_DEG)), math.sin(math.radians(self.D1_DODGE_BACK_DEG))
                    gx, gy = -uy * sgn * cb + ux * sb, ux * sgn * cb + uy * sb
                    self.side_goal = (drone[0] + gx * self.SIDE_M, drone[1] + gy * self.SIDE_M)
                    spd = max(math.hypot(e["v"][0], e["v"][1]), self.PASS_MIN_SPEED_MPS)
                    self.side_until = wall + (along + 3.0) / spd + self.PASS_MARGIN_S
                    # the car is moving along (ux, uy): predict it there (R4 after the pass), not at its stop
                    mv.moving, mv.why = True, "d1_dodge"
                    self.v_force = (ux * spd, uy * spd)
                    self.dodge_u = (ux, uy)
                    self.side_t0 = wall
                    self.mode = "STEPASIDE"
                    return {"act": "goal", "goal_xy": self.side_goal, "rule": "R2",
                            "why": f"d1_dodge_disp{wn:.1f}_lat{lat:.1f}_along{along:.1f}"}
        return None

    def decide(self, wall, now_s, e, host_silent_s, drone, drone_v, yaw):
        """-> dict(act, goal_xy, why, rule). act: 'hold' (IMMEDIATE_HOLD at the drone's position),
        'goal' (follow goal goal_xy, relay adds altitude, clamps, throttle), 'keep' (re-send the
        last goal only), 'start_wait' (not following and nothing to start on)."""
        if host_silent_s > 1.0:  # unchanged: host-silence hold outranks everything
            self.mode = "NORMAL"
            return {"act": "hold", "why": f"host_silent_{host_silent_s:.2f}s", "rule": "host"}
        st = e["state"]
        cls = e.get("cls", "car")
        mv = self.verdicts.setdefault(cls, MotionVerdict(cls))
        if st == "TRACKING" and self.prev_state in (None, "ACQUIRING", "LOST"):
            mv.reset()  # (e) a new track starts not moving
        self.prev_state = st
        if st not in ("TRACKING", "COASTING", "REACQUIRING"):  # unchanged: LOST (and not yet acquired)
            # (S6, brief: a VLM veto never cuts a step-aside short) a track dropped (LOST / a new ACQUIRING
            # track) during R2/R3 lets the step-aside finish first; the hold comes after it (G1 in the relay)
            if self.mode == "STEPASIDE" and wall - self.side_t0 <= self.SIDE_MAX_S:
                arrived = (math.hypot(drone[0] - self.side_goal[0], drone[1] - self.side_goal[1]) <= self.SIDE_DONE_M
                           and math.hypot(drone_v[0], drone_v[1]) <= self.SIDE_DONE_MPS)
                if not (arrived and wall >= self.side_until):
                    return {"act": "goal", "goal_xy": self.side_goal, "why": f"step_aside_through_{st}", "rule": "R2/R3"}
            self.mode = "NORMAL"
            return {"act": "hold", "why": f"stale_{st}", "rule": "lost"}
        self.drone_speed = math.hypot(drone_v[0], drone_v[1])
        calm = self.calm(e, wall, yaw)
        new_update = st == "TRACKING" and e["silent_s"] <= 0.4 and e["t"] != self.last_update_t
        if new_update:
            self.last_update_t = e["t"]
            mv.update(e["t"], e["v"][:2], e["x"][:2], drone, calm)
        self.v_current = calm and st == "TRACKING"
        if cls == "car":
            self.car_moving = mv.moving
        self.v_used = self.velocity(e, wall, calm, mv)
        if cls == "car" and self.D1_ENABLED:
            if new_update:
                self.d1_pos = [q for q in self.d1_pos if e["t"] - q[0] <= self.D1_HEAD_S + 1.0] + [(e["t"], e["x"][0], e["x"][1])]
            if (self.d1_prev_moving and not mv.moving and st == "TRACKING" and e["silent_s"] <= self.STALE_S
                    and self.mode == "NORMAL"):
                self._d1_start(e, drone, wall)
            self.d1_prev_moving = mv.moving
            if self.mode in ("D1_PRE", "D1_HOLD") and wall - self.d1["t0"] > self.D1_MAX_S and not mv.moving:
                self.mode = "D1_RETURN"  # a car that stays put: back to the normal standoff
            if self.mode == "D1_RETURN":
                if mv.moving or st != "TRACKING":
                    self.mode = "NORMAL"
                else:
                    c = (e["x"][0], e["x"][1])
                    g = self._toward(c, drone, self.standoff_m)
                    if math.hypot(drone[0] - g[0], drone[1] - g[1]) <= self.D1_ARRIVE_M:
                        self.mode = "NORMAL"
                    else:
                        return {"act": "goal", "goal_xy": g, "why": "d1_release_to_standoff", "rule": "D1"}
        if st == "TRACKING":
            self.use_last_seen = False
        tgt = (e["x"][0], e["x"][1]) if self.use_last_seen else self.predicted(e, now_s, self.v_used)
        dxy = (drone[0] - tgt[0], drone[1] - tgt[1])
        d = math.hypot(*dxy)
        speed = math.hypot(drone_v[0], drone_v[1])
        fresh = st == "TRACKING" and e["silent_s"] <= self.STALE_S and e["sig_xy"] <= self.STALE_SIGMA_M
        # R3: a step-aside in progress is finished whatever the track does. While the track is
        # still fresh its goal follows the (improving) velocity estimate, on the side first chosen;
        # once the track is stale the goal stays.
        if self.mode == "STEPASIDE":
            arrived = (math.hypot(drone[0] - self.side_goal[0], drone[1] - self.side_goal[1]) <= self.SIDE_DONE_M
                       and speed <= self.SIDE_DONE_MPS)
            done = arrived and wall >= self.side_until
            if arrived and getattr(self, "dodge_u", None) is not None:  # D1 dodge: done once the car is past
                du = self.dodge_u
                if (tgt[0] - drone[0]) * du[0] + (tgt[1] - drone[1]) * du[1] >= 2.0:
                    done = True
            if done or wall - self.side_t0 > self.SIDE_MAX_S:
                # (S6) after a D1 dodge the camera faces along the dodge, away from the car that went past;
                # R4's back-off would turn it further away. POST_DODGE: if the track is not fresh, chase the
                # point REACQ_STANDOFF_M behind the prediction along the car's motion (the drone then moves,
                # and looks, the way the car went).
                self.post_dodge_u = getattr(self, "dodge_u", None)
                self.mode = "POST_DODGE" if self.post_dodge_u is not None else "NORMAL"
                self.dodge_u = None
            else:
                return {"act": "goal", "goal_xy": self.side_goal, "why": "step_aside", "rule": "R2/R3"}
        coasting_fresh = st == "COASTING" and e["silent_s"] <= self.STALE_S and e["sig_xy"] <= self.STALE_SIGMA_M
        if fresh or coasting_fresh:
            if self.mode not in ("D1_PRE", "D1_HOLD"):
                self.mode = "NORMAL"
            vx, vy = self.v_used
            vt = math.hypot(vx, vy)
            for check in ((self._d1_dodge, self._r2) if self.D1_DODGE_FIRST and self.mode in ("D1_PRE", "D1_HOLD")
                          else (self._r2, self._d1_dodge)):
                act = check(wall, e, fresh, mv, d, dxy, tgt, drone, vx, vy, vt)
                if act is not None:
                    return act
            if self.mode in ("D1_PRE", "D1_HOLD"):
                closing_now = ((vx * dxy[0] + vy * dxy[1]) / d) if (d > 1e-6 and mv.moving) else 0.0
                # (S5d-1 attempt 1: the first velocity after the car set off read closing 0.26 < 0.35 and D1
                # let go; follow goals then drew the drone toward the car's path.) Hold while the car has not
                # yet passed the drone along its own motion and is not moving away; then PASS_MARGIN_S more.
                vn = math.hypot(vx, vy)
                not_past = mv.moving and vn > 1e-6 and (vx * dxy[0] + vy * dxy[1]) / vn > 0.0
                if not mv.moving or (not_past and closing_now >= 0.0) or wall < self.d1["until"]:
                    if mv.moving and not_past:
                        self.d1["until"] = wall + self.PASS_MARGIN_S
                    if self.mode == "D1_PRE" and math.hypot(drone[0] - self.d1["pre"][0], drone[1] - self.d1["pre"][1]) <= self.D1_ARRIVE_M:
                        self.mode = "D1_HOLD"
                    g = self.d1["pre"] if self.mode == "D1_PRE" else self.d1["P"]
                    why = "d1_offset" if not mv.moving else f"d1_pass_wait_closing{closing_now:.1f}"
                    return {"act": "goal", "goal_xy": g, "why": f"{why}_{self.mode}", "rule": "D1"}
                self.mode = "NORMAL"
            if self.R1_MIN_M < d < self.standoff_m:
                return {"act": "keep", "why": f"inside_standoff_{d:.1f}", "rule": "R1"}
            lead = (tgt[0], tgt[1])
            if self.lead_s > 0.0 and vt >= self.LEAD_MIN_SPEED_MPS:
                lead = (tgt[0] + vx * self.lead_s, tgt[1] + vy * self.lead_s)
            goal = self._toward(lead, drone, self.standoff_m)
            return {"act": "goal", "goal_xy": goal, "why": "follow" if lead == tgt else f"follow_lead{self.lead_s:.1f}",
                    "rule": "follow", "tgt": tgt, "moving": mv.moving}
        if st == "TRACKING":  # tracking but too uncertain: unchanged hold
            self.mode = "NORMAL"
            return {"act": "hold", "why": f"stale_TRACKING_sig{e['sig_xy']:.1f}", "rule": "stale"}
        if self.mode in ("D1_PRE", "D1_HOLD") and not mv.moving and e["silent_s"] <= self.REACQ_TIMEOUT_S:
            # D1 with the car standing (its position is known): the sideways move turns the camera away
            # for a few seconds; finish the move (the last leg faces the car) instead of handing over to R4
            if self.mode == "D1_PRE" and math.hypot(drone[0] - self.d1["pre"][0], drone[1] - self.d1["pre"][1]) <= self.D1_ARRIVE_M:
                self.mode = "D1_HOLD"
            g = self.d1["pre"] if self.mode == "D1_PRE" else self.d1["P"]
            return {"act": "goal", "goal_xy": g, "why": f"d1_offset_unseen_{self.mode}", "rule": "D1"}
        # R4: detections stopped, host alive
        if e["silent_s"] > self.REACQ_TIMEOUT_S:
            self.mode = "NORMAL"
            return {"act": "hold", "why": f"reacquire_timeout_silent{e['silent_s']:.1f}", "rule": "R4-timeout"}
        bearing = math.atan2(-dxy[1], -dxy[0])
        pointing = abs(math.remainder(bearing - yaw, 2.0 * math.pi)) <= self.REACQ_POINTING_RAD
        if self.mode == "POST_DODGE":
            du = self.post_dodge_u
            g = (tgt[0] - self.REACQ_STANDOFF_M * du[0], tgt[1] - self.REACQ_STANDOFF_M * du[1])
            if math.hypot(drone[0] - g[0], drone[1] - g[1]) > 1.0:
                return {"act": "goal", "goal_xy": g, "why": f"reacquire_after_dodge_silent{e['silent_s']:.1f}", "rule": "R4"}
            self.mode = "NORMAL"
        if self.mode == "REACQ_BACKOFF":
            if math.hypot(drone[0] - self.backoff[0], drone[1] - self.backoff[1]) <= 1.0 or d >= self.REACQ_BACKOFF_M - 0.5:
                self.mode = "REACQ_APPROACH"
            else:
                return {"act": "goal", "goal_xy": self.backoff, "why": "reacquire_backoff", "rule": "R4"}
        if self.mode != "REACQ_APPROACH":
            if pointing and d >= self.REACQ_NEAR_M:
                return {"act": "keep", "why": f"reacquire_wait_pointing_d{d:.1f}", "rule": "R4"}
            if d < self.REACQ_DIRECT_M:
                self.backoff = self._toward(tgt, drone, self.REACQ_BACKOFF_M)
                self.mode = "REACQ_BACKOFF"
                return {"act": "goal", "goal_xy": self.backoff, "why": "reacquire_backoff", "rule": "R4"}
            self.mode = "REACQ_APPROACH"
        goal = self._toward(tgt, drone, max(self.REACQ_STANDOFF_M, self.standoff_m))
        if (not self.use_last_seen and speed <= self.SIDE_DONE_MPS
                and math.hypot(drone[0] - goal[0], drone[1] - goal[1]) <= 1.0):
            # arrived where the prediction said, nothing seen: try once more at the last seen position
            self.use_last_seen = True
            self.mode = "NORMAL"
        return {"act": "goal", "goal_xy": goal, "why": f"reacquire_approach_silent{e['silent_s']:.1f}", "rule": "R4"}

    def verdict_summary(self):
        """(e) for the relay log: {class: [moving, why]}."""
        return {c: [m.moving, m.why] for c, m in sorted(self.verdicts.items())}

    @classmethod
    def min_step_blocks(cls, rule, goal_xy, drone, min_step_m=None, drone_speed=0.0, rest_mps=None, moving=False):
        """(a) True when a goal for a new epoch is too close to the drone to be worth a replan.
        Step-asides (R2, R2/R3) and re-acquire moves (R4) are exempt; holds never come here. Only while the drone is at rest
        (horizontal speed < MIN_STEP_REST_MPS; rest_mps=inf = the literal rule at any speed)."""
        m = cls.MIN_STEP_M if min_step_m is None else min_step_m
        rest = cls.MIN_STEP_REST_MPS if rest_mps is None else rest_mps
        # R4 is exempt too (2026-11-12 closed-loop check): with the gaze following the motion, a
        # short re-acquire move is how the camera turns; blocking it left the target out of view.
        # (after S5a 3) a follow goal for a target whose moving verdict is ON is exempt: the drone at
        # rest behind a car that turned away sat still for 3 s and the camera never turned with it.
        if m <= 0.0 or rule in ("R2", "R2/R3", "R4", "D1") or drone_speed >= rest or moving:
            return False
        return math.hypot(goal_xy[0] - drone[0], goal_xy[1] - drone[1]) < m


class PursuitP0:
    """P0 pursuit (S12-5 STEP 3; reports/s11_design.md E5, decision A1 of S12-1). Used by the relay only with
    --pursuit p0, and only for a FOLLOW decision of FollowPolicy (rule "follow") on a car whose moving verdict is ON
    while the track is TRACKING or freshly COASTING; every other decision (R1 keep, R2/R3 step-aside, R4, holds, a
    stopped car) is FollowPolicy's, unchanged. No world names, coordinates or truth here.

      goal  = p_hat(t + TAU_P) - G(v_hat) * h_hat,  G(v) = GAP_BASE_M + GAP_T_S * v
              p_hat = FollowPolicy.predicted() with the filter velocity (the tracker's prediction to now, capped as
              the policy caps it), carried TAU_P further; v_hat, h_hat from the tracker's FILTER velocity (e["v"]),
              never from displacements, and not the policy's calm-frozen v_used (see decide()).
      speed governor: v_cmd = min(V_CAP, V_CONTRACT, v_clear, v_hat + K * (d - G)), d = the measured horizontal
              distance drone -> p_hat (now). While v_cmd is below V_CAP the goal is placed no farther ahead of the
              drone, along h_hat, than the endpoint law's braking distance at v_cmd (the planner then flies v_cmd);
              at V_CAP the planner's own cap limits, and P0's route end already lags the goal by up to the planner's
              5 m same-epoch replan distance, so pulling the goal back would only add stop-and-go.
      R1 in pursuit: a goal not ahead of the drone along h_hat (the drone is inside the gap) is never sent: the
              relay keeps the last goal; the car drives the gap open (the camera keeps facing it).
    The relay sends these goals as same-epoch samples (new epochs only for holds and step-asides, and on entering
    pursuit)."""
    GAP_BASE_M, GAP_T_S = 5.0, 1.0
    TAU_P = 0.3
    extra_gap_m = 0.0  # failure ladder row 14 (perception degraded) widens the gap; 0 otherwise
    V_CAP = 3.0           # the configured launch speed of the rung
    V_CONTRACT = 5.16     # the braking contract at the median evidence age (s11_design E2): never binds at 3 m/s
    K = 0.5
    ACC = 4.0             # the planner's guaranteed horizontal deceleration (urban_mvp.yaml)
    ENDPOINT_LAT_S = 0.4  # endpoint law: reaction latency 0.10 + reference tracking lag 0.30 (s11_design E1)
    ENDPOINT_MARGIN_M = 0.5
    CLEAR_MARGIN_M = 2.0

    # S12-7 X2a sequencing (P0r and P1; with pursuit off no line of it runs). s12_lad_hide: P0r entered pursuit at the
    # car's start with a goal 0.57 m from the drone as a new epoch; the planner anchored 3.3 m behind and certified a
    # 7 m back-and-forth route whose reversal saturated the thrust (S12-6 STEP 1). (1) Enter pursuit only when the
    # pursuit goal lies >= max(ENTER_MIN_AHEAD_M, the endpoint braking distance at v_cmd) ahead of the drone along the
    # target's heading; until then the relay keeps its last goal (the car opens the gap). (2) Never send a goal closer
    # than NEW_EPOCH_MIN_M to a drone moving faster than NEW_EPOCH_MOVING_MPS as a new epoch.
    SEQUENCING = True
    ENTER_MIN_AHEAD_M = 4.0
    NEW_EPOCH_MIN_M = 2.0
    NEW_EPOCH_MOVING_MPS = 0.5

    def entry_allowed(self, p):
        """May pursuit begin with this decide() result (a 'goal' act)?"""
        if not self.SEQUENCING:
            return True
        return p["ahead"] >= max(self.ENTER_MIN_AHEAD_M, self.endpoint_distance(p["v_cmd"]))

    def new_epoch_allowed(self, goal_xy, drone, drone_speed_mps):
        """May this goal go out as a NEW epoch (rather than be kept / sent within the current epoch)?"""
        if not self.SEQUENCING:
            return True
        near = math.hypot(goal_xy[0] - drone[0], goal_xy[1] - drone[1]) < self.NEW_EPOCH_MIN_M
        return not (near and drone_speed_mps > self.NEW_EPOCH_MOVING_MPS)

    def __init__(self, bounds=None, v_cap=None):
        self.bounds = bounds  # (x0, x1, y0, y1): the relay's goal clamp box (v_clear; the relay has no map)
        if v_cap is not None:
            self.V_CAP = v_cap

    @classmethod
    def gap(cls, v):
        return cls.GAP_BASE_M + cls.GAP_T_S * v

    @classmethod
    def endpoint_distance(cls, v):
        return v * cls.ENDPOINT_LAT_S + v * v / (2.0 * cls.ACC) + cls.ENDPOINT_MARGIN_M

    def v_clear(self, drone, hx, hy):
        """The speed from which the drone stops CLEAR_MARGIN_M short of the clamp box edge ahead along h_hat."""
        if self.bounds is None:
            return math.inf
        x0, x1, y0, y1 = self.bounds
        s = math.inf
        if hx > 1e-6:
            s = min(s, (x1 - drone[0]) / hx)
        elif hx < -1e-6:
            s = min(s, (x0 - drone[0]) / hx)
        if hy > 1e-6:
            s = min(s, (y1 - drone[1]) / hy)
        elif hy < -1e-6:
            s = min(s, (y0 - drone[1]) / hy)
        return math.sqrt(2.0 * self.ACC * max(0.0, s - self.CLEAR_MARGIN_M))

    def decide(self, e, now_s, drone, policy):
        """-> None (no pursuit: use FollowPolicy's goal) or dict(act 'goal'|'keep', goal_xy, G, d, v_hat, v_cmd, term,
        ahead, tgt_tau). Call after policy.decide() returned rule "follow" for a moving car."""
        # The tracker's filter velocity itself: FollowPolicy.v_used holds the last CALM velocity while the drone flies
        # faster than CALM_MAX_DRONE_SPEED_MPS (rule (b), for R2), which at pursuit speeds would freeze the heading
        # for up to CALM_MAX_AGE_S through a turn.
        vx, vy = e["v"][0], e["v"][1]
        v = math.hypot(vx, vy)
        if v < 0.5:  # a car whose filter speed reads under the moving verdict's OFF line: no heading to pursue
            return None
        hx, hy = vx / v, vy / v
        tgt = policy.predicted(e, now_s, (vx, vy))
        tt = (tgt[0] + vx * self.TAU_P, tgt[1] + vy * self.TAU_P)
        G = self.gap(v) + self.extra_gap_m
        d = math.hypot(tgt[0] - drone[0], tgt[1] - drone[1])
        terms = {"cap": self.V_CAP, "contract": self.V_CONTRACT, "clear": self.v_clear(drone, hx, hy),
                 "gap": max(0.0, v + self.K * (d - G))}
        term = min(terms, key=terms.get)
        v_cmd = terms[term]
        goal = (tt[0] - G * hx, tt[1] - G * hy)
        ahead = (goal[0] - drone[0]) * hx + (goal[1] - drone[1]) * hy
        out = {"G": G, "d": d, "v_hat": v, "v_cmd": v_cmd, "term": term, "ahead": ahead, "tgt_tau": tt}
        if ahead <= 0.0:
            return {**out, "act": "keep", "goal_xy": None}
        if term != "cap":
            lim = self.endpoint_distance(v_cmd)
            if ahead > lim:
                goal = (goal[0] - (ahead - lim) * hx, goal[1] - (ahead - lim) * hy)
                out["ahead"] = lim
        return {**out, "act": "goal", "goal_xy": goal}


    # S12-16 W8 (p1v; user decisions N7 / N8, reports/s12_16.md §2.1 item 2). Used only by the relay's --pursuit p1v:
    # the gap's headway is the DRONE's own speed (G = GAP_BASE_M + GAP_T_S * v_drone; when the drone's state is older
    # than P1V_DRONE_SPEED_MAX_AGE_S, the larger of its last speed and the target's), the goal is pulled back along the
    # heading by P1V_PULLBACK_M * max(0, 1 - |v_t| / P1V_PULLBACK_V) as the target slows, and there is no governor
    # pull-back (the planner governs the speed from the target state the relay sends with the goal). The heading is
    # the filter velocity's while |v_t| >= 0.5 m/s, else the last such heading, so the pursuit runs through a stop.
    P1V_PULLBACK_M, P1V_PULLBACK_V = 2.0, 1.5
    P1V_STATE_MAX_AGE_S = 0.5
    P1V_DRONE_SPEED_MAX_AGE_S = 0.2

    def decide_p1v(self, e, now_s, drone, drone_speed, drone_speed_fresh, policy, h_last):
        """-> None (no heading yet) or dict as decide() plus PB, h and tgt_now (p_hat now, the target state's position)."""
        vx, vy = e["v"][0], e["v"][1]
        v = math.hypot(vx, vy)
        if v >= 0.5:
            hx, hy = vx / v, vy / v
        elif h_last is not None:
            hx, hy = h_last
        else:
            return None
        tgt = policy.predicted(e, now_s, (vx, vy))
        tt = (tgt[0] + vx * self.TAU_P, tgt[1] + vy * self.TAU_P)
        v_gap = drone_speed if drone_speed_fresh else max(drone_speed, v)
        G = self.GAP_BASE_M + self.GAP_T_S * v_gap + self.extra_gap_m
        PB = self.P1V_PULLBACK_M * max(0.0, 1.0 - v / self.P1V_PULLBACK_V)
        d = math.hypot(tgt[0] - drone[0], tgt[1] - drone[1])
        v_cmd = min(self.V_CAP, max(0.0, v + self.K * (d - G)))
        goal = (tt[0] - (G + PB) * hx, tt[1] - (G + PB) * hy)
        ahead = (goal[0] - drone[0]) * hx + (goal[1] - drone[1]) * hy
        out = {"G": G, "PB": PB, "d": d, "v_hat": v, "v_cmd": v_cmd, "term": "p1v", "ahead": ahead, "tgt_tau": tt,
               "tgt_now": tgt, "h": (hx, hy)}
        if ahead <= 0.0:
            return {**out, "act": "keep", "goal_xy": None}
        return {**out, "act": "goal", "goal_xy": goal}


class FailureLadder:
    """Failure ladder rows on the relay side (S12-5 STEP 4; reports/s12_tracking_design.md section g, amended by
    reports/s12_2_step4.md T4). Used by the relay only with --ladder (LADDER=1); no line runs otherwise. Rows 1-2 are
    today's tracker / policy (COASTING, REACQUIRING with R4). No world names, coordinates or truth here.

    Row 3 (i), search without look-at, from LOST (target silent >= SEARCH_AT_S): the search point is the last estimate
      carried along its last velocity for the silent time, the displacement capped at SEARCH_CAP_M; the drone goes to
      the point SEARCH_STANDOFF_M short of it on its own side (never onto it: the 5 m rule of R4), so the camera, which
      follows the motion, faces it on the way; after arriving and DWELL_S, ONE widening: the point WIDEN_M further
      along the last velocity (along the drone's line of sight when the target stood), again SEARCH_STANDOFF_M short.
    Row 4, lost for good (silent >= FINAL_AT_S): one IMMEDIATE_HOLD at the drone's own position (z >= G1), the report
      line target_lost_final, then no further objective (the relay stops publishing; resuming is the user's command).
    Row 14, perception degraded, from the tracker's detector statistics in its estimate (LADDER=1 there): over 2 s
      fewer than DEG_MIN_OUTPUTS detector outputs, or inference p95 > DEG_P95_MS, or the newest detection older than
      DEG_AGE_S at the relay: enter at once; leave after DEG_LEAVE_S healthy. While degraded the relay caps the P0
      pursuit at DEG_CAP_MPS and widens its gap by 1 s x the speed it gives up.
    Rows 7 / 8 / 9 (detector / brain / tracker silence) are watched on the host (ladder_watchdog.py): one restart each,
      then a second failure sends the relay a final hold (final_from_watchdog())."""
    SEARCH_AT_S, FINAL_AT_S = 10.0, 30.0
    SEARCH_CAP_M, WIDEN_M, SEARCH_STANDOFF_M = 10.0, 5.0, 5.0
    ARRIVE_M, ARRIVE_MPS, DWELL_S = 1.0, 0.5, 3.0
    DEG_MIN_OUTPUTS, DEG_P95_MS, DEG_AGE_S, DEG_LEAVE_S, DEG_CAP_MPS = 10, 100.0, 0.5, 5.0, 1.5

    def __init__(self):
        self.phase = None        # None | "SEARCH1" | "SEARCH2" | "FINAL"
        self.search = None       # dict(point, goal, u, arrived_t)
        self.degraded = False
        self.healthy_since = None
        self.deg_why = ""
        # v2 (after s12_lad_hide): the loss is timed and located from the last FRESH tracking estimate this ladder saw,
        # never from the estimate's own silent_s / x: a dropped track (VLM veto, re-seed) restarts with silent_s 1e9
        # and x = 0 before its new seed (s12_lad_hide: a false row 4 at 143.8 s, 0.26 s before the re-seed).
        self.last_good = None    # (now_s, x, v) of the last TRACKING estimate with silent_s <= 0.4

    @staticmethod
    def _short_of(point, drone, dist):
        dx, dy = point[0] - drone[0], point[1] - drone[1]
        n = math.hypot(dx, dy)
        if n <= dist:
            return None  # already within the standoff of the point: stay
        return (point[0] - dist * dx / n, point[1] - dist * dy / n)

    def lost_step(self, e, wall, drone, drone_v):
        """-> None while the ladder has nothing to do (the policy decides), else dict(act 'goal'|'keep'|'final', goal_xy,
        row, why). Call on every estimate while the relay follows; resets on a fresh TRACKING estimate."""
        if self.phase == "FINAL":
            return {"act": "final", "row": 4, "why": "target_lost_final"}
        if e["state"] == "TRACKING" and e["silent_s"] <= 0.4:
            self.last_good = (e["now"], (e["x"][0], e["x"][1]), (e["v"][0], e["v"][1]))
            if self.phase is not None:
                self.phase, self.search = None, None
                return {"act": "reacquired", "row": 3, "why": "reacquired"}
            return None
        if self.last_good is None or e.get("now") is None:
            return None
        silent = e["now"] - self.last_good[0]
        lx, lv = self.last_good[1], self.last_good[2]
        if silent < self.SEARCH_AT_S:
            return None
        if silent >= self.FINAL_AT_S:
            self.phase = "FINAL"
            return {"act": "final", "row": 4, "why": f"target_lost_final_silent{silent:.1f}"}
        if self.phase is None:
            vx, vy = lv
            v = math.hypot(vx, vy)
            if v > 0.3:
                u = (vx / v, vy / v)
                s = min(v * silent, self.SEARCH_CAP_M)
            else:
                dx, dy = lx[0] - drone[0], lx[1] - drone[1]
                n = max(math.hypot(dx, dy), 1e-6)
                u, s = (dx / n, dy / n), 0.0
            point = (lx[0] + u[0] * s, lx[1] + u[1] * s)
            self.phase = "SEARCH1"
            self.search = {"point": point, "u": u, "goal": self._short_of(point, drone, self.SEARCH_STANDOFF_M),
                           "arrived_t": None}
            return {"act": "goal" if self.search["goal"] else "keep", "goal_xy": self.search["goal"], "row": 3,
                    "why": f"search1_point({point[0]:.1f},{point[1]:.1f})_disp{s:.1f}_silent{silent:.1f}"}
        g = self.search["goal"]
        here = g is None or (math.hypot(drone[0] - g[0], drone[1] - g[1]) <= self.ARRIVE_M
                             and math.hypot(drone_v[0], drone_v[1]) <= self.ARRIVE_MPS)
        if here and self.search["arrived_t"] is None:
            self.search["arrived_t"] = wall
        if self.phase == "SEARCH1" and self.search["arrived_t"] is not None and wall - self.search["arrived_t"] >= self.DWELL_S:
            p, u = self.search["point"], self.search["u"]
            point = (p[0] + u[0] * self.WIDEN_M, p[1] + u[1] * self.WIDEN_M)
            self.phase = "SEARCH2"
            self.search = {"point": point, "u": u, "goal": self._short_of(point, drone, self.SEARCH_STANDOFF_M),
                           "arrived_t": None}
            return {"act": "goal" if self.search["goal"] else "keep", "goal_xy": self.search["goal"], "row": 3,
                    "why": f"search2_widen_point({point[0]:.1f},{point[1]:.1f})_silent{silent:.1f}"}
        return {"act": "keep", "goal_xy": None, "row": 3, "why": f"{self.phase.lower()}_hold_silent{silent:.1f}"}

    def final_from_watchdog(self):
        self.phase = "FINAL"

    def degraded_step(self, e, wall, est_age_s):
        """Row 14 -> (changed, degraded, why)."""
        n2, p95, age = e.get("det_n2"), e.get("inf_p95"), e.get("det_age")
        if n2 is None:
            return False, self.degraded, "no_stats"
        age_at_relay = (age if age is not None else 0.0) + max(0.0, est_age_s)
        bad = []
        if n2 < self.DEG_MIN_OUTPUTS:
            bad.append(f"outputs{n2}")
        if p95 is not None and p95 > self.DEG_P95_MS:
            bad.append(f"p95_{p95:.0f}ms")
        if age_at_relay > self.DEG_AGE_S:
            bad.append(f"age{age_at_relay:.2f}s")
        was = self.degraded
        if bad:
            self.degraded, self.healthy_since, self.deg_why = True, None, "+".join(bad)
        elif self.degraded:
            self.healthy_since = self.healthy_since if self.healthy_since is not None else wall
            if wall - self.healthy_since >= self.DEG_LEAVE_S:
                self.degraded, self.deg_why = False, "healthy_5s"
        return was != self.degraded, self.degraded, self.deg_why


class IdentityLadder:
    """S12-17 W13: the identity ladder (reports/s12_17.md §3.1; design s12_15 §5, the user's E4 / E5, N13 / N15). Used by
    the relay only with --idlad on; no line of it runs otherwise. No world names, coordinates or truth here.

    Entered at a loss of the followed car (not TRACKING and silent > LOSS_S = FollowPolicy's R4 trigger), in place of R4.
      HOLD_REPORT (look-alikes known, est "la"): hold at the drone for HOLD_REPORT_S; IDENTITY_UNCERTAIN.
      SEARCH: one goal on the segment drone -> m (the LAST ACCEPTED MEASUREMENT, est "x" at "t", frozen at entry),
        STANDOFF_M short of m, never beyond it, never from a coasted prediction (W12: the planner names no unreachable
        goal, so this conservative rule stands); a hold at the drone when within NEAR_M of m, and after an epoch's
        failure (no certified route within OUTCOME_S). New epochs only when the goal moves >= EPOCH_MOVE_M, at most one
        per EPOCH_MIN_S and only after the previous epoch's outcome. Region REGION_M around m, widened once to
        REGION_WIDE_M at half of TIME_LIMIT_S. A re-acquired estimate inside the region whose motion fits the pre-loss
        motion resolves it: TRACK (no look-alikes, or a t2r appearance margin "am" >= MARGIN_OK) or CONFIRMING;
        anything else is ignored. At the time limit: a fitting TRACKING candidate outside the region ->
        FOLLOW_UNCONFIRMED, else GIVE_UP.
      CONFIRMING: hold until the brain's verdict (est "idv", why "acquired", later than the re-acquisition):
        positive -> TRACK; negative or none within CONFIRM_S -> SEARCH.
      FOLLOW_UNCONFIRMED: the relay follows as today, every objective flagged; positive verdict -> TRACK; negative or a
        loss again -> GIVE_UP.
      GIVE_UP: one terminal goal at the start point (home, the drone's position at the relay's first objective) at
        HOME_Z_M, then nothing (the relay stops publishing).
    step() returns None (TRACK: today's flow), {"act": "follow", "unconfirmed": True} (FOLLOW_UNCONFIRMED: today's
    flow, flagged), {"act": "stop"} (after GIVE_UP), or {"act": "hold" | "goal", "goal_xy", "new_epoch", "why"}.
    Every state change and report is queued in .events (drained by the relay into its log)."""
    LOSS_S = 2.0              # FollowPolicy.STALE_S: R4's trigger
    HOLD_REPORT_S = 2.0       # s12_15 §5.2 (a)
    STANDOFF_M = 5.0          # R4's 5 m rule
    NEAR_M = 5.5
    REGION_M, REGION_WIDE_M = 6.0, 12.0   # the car re-acquire gate (2026-11-12 (2)), widened once
    TIME_LIMIT_S = 15.0       # FollowPolicy.REACQ_TIMEOUT_S
    EPOCH_MOVE_M, EPOCH_MIN_S, OUTCOME_S = 1.0, 1.0, 2.0
    FIT_HEADING_RAD, FIT_RATIO, SLOW_MPS = math.radians(45.0), (0.5, 2.0), 0.5
    CONFIRM_S = 6.0           # the 5 s caption period + 1 s
    MARGIN_OK = 0.65          # T2r re-acquire threshold (S12-2 STEP 4)
    HOME_Z_M = 3.5            # S12-19 N23: the give-up return at the mission's hover height (was 3.0)
    HOME_LEG_M, HOME_ARRIVE_M = 35.0, 1.0
    # S12-19 W24 (reports/s12_19.md §2.1): the region follows the predicted path m -> m + u0 * v_b * min(t_c - t_meas,
    # PRED_T_CAP_S); used only to judge candidates, never for a goal. S12-20 W30 (reports/s12_20.md §2.2, N26): no length
    # cap; v_b = max(|v0|, the highest |v| of the fresh TRACKING estimates in [t_meas - VB_WINDOW_S, t_meas])
    PRED_T_CAP_S = 15.0       # = TIME_LIMIT_S
    VB_WINDOW_S = 3.0         # covers every moving on-target loss on disk (largest need 2.93 s; s12_20 §2.1)
    # S12-19 W25 / the user's decision 2026-11-20: climb to HOME_Z_M in place before the first home leg (c3c's dip came
    # in the leg's first second, at the search height); the leg only from CLIMB_OK_Z_M or after CLIMB_TIMEOUT_S
    CLIMB_OK_Z_M, CLIMB_TIMEOUT_S = 3.4, 10.0
    LEG_DONE_M = 2.0          # S12-19 W26-OF2: a home leg is done within the goal-capture radius (mission_monitor_node.cpp:190)
    CERTIFIED_STAGE = 4       # NavigationHealth.STAGE_FIRST_HORIZON_ACKNOWLEDGED (S12-18 W19b)   # S12-18 W19a: the return in legs within the relay's 40 m goal limit

    @staticmethod
    def goal_guard(goal_xy, drone_xy, box, max_m):
        """S12-18 W19a: a ladder goal the relay's clamp box would move, or farther than max_m from the drone, is never
        sent moved: -> (goal or None (= hold at the drone), why)."""
        (x0, x1), (y0, y1) = box
        if not (x0 <= goal_xy[0] <= x1 and y0 <= goal_xy[1] <= y1):
            return None, "clamped"
        if math.hypot(goal_xy[0] - drone_xy[0], goal_xy[1] - drone_xy[1]) > max_m:
            return None, "far"
        return goal_xy, None

    def __init__(self):
        self.state = "TRACK"
        self.events = []
        self.home = None
        self.m = None
        self.v0 = None
        self.la = False
        self.t_entry = self.t_state = None
        self.goal = None          # the goal the ladder wants (None = hold at the drone)
        self.sent = None          # (kind, xy) last sent as a new epoch
        self.sent_epoch = None
        self.sent_t = -1e9
        self.outcome = "none"     # outcome of the last ladder epoch: none (no ladder epoch yet) | pending | certified | failed
        self.reacq_t = None
        self.ignored_t = None
        self.run_t = None         # S12-19 W24-OF1: t of the first fresh TRACKING estimate of the tracker's current run
        self.run_on = False
        self.rejected_run = None  # a run rejected in CONFIRMING is not accepted again
        self.v_hist = []          # S12-20 W30: (t, |v|) of the fresh TRACKING car estimates seen (the last VB_KEEP_S)
        self.v_peak = 0.0         # frozen at entry: the highest |v| in [t_meas - VB_WINDOW_S, t_meas]

    # ------------------------------------------------------------------ helpers
    def _ev(self, k, **kw):
        self.events.append({"k": k, **kw})

    def _to(self, new, now, why, **extra):
        self._ev("IDENTITY_STATE", **{"from": self.state, "to": new, "reason": why, "sim": round(now, 2), **extra})
        self.state, self.t_state = new, now

    def set_home(self, xy):
        if self.home is None:
            self.home = (float(xy[0]), float(xy[1]))

    def fits(self, e):
        """The re-acquired estimate's motion fits the pre-loss motion."""
        v1 = (e["v"][0], e["v"][1])
        s0, s1 = math.hypot(*self.v0), math.hypot(*v1)
        if s0 < self.SLOW_MPS and s1 < self.SLOW_MPS:
            return True
        if s0 < self.SLOW_MPS or s1 < self.SLOW_MPS:
            return False
        ang = abs(math.remainder(math.atan2(v1[1], v1[0]) - math.atan2(self.v0[1], self.v0[0]), 2.0 * math.pi))
        return ang <= self.FIT_HEADING_RAD and self.FIT_RATIO[0] <= s1 / s0 <= self.FIT_RATIO[1]

    def region(self, now):
        return self.REGION_WIDE_M if now - self.t_entry >= 0.5 * self.TIME_LIMIT_S else self.REGION_M

    def v_b(self):
        """S12-20 W30: the speed bound, never below |v0|."""
        return max(math.hypot(*self.v0), self.v_peak)

    def seg_len(self, t_c):
        """S12-20 W30: the predicted segment's length at t_c: v_b * min(t_c - t_meas, PRED_T_CAP_S); 0 when v0 is slow."""
        if math.hypot(*self.v0) < self.SLOW_MPS:
            return 0.0
        return self.v_b() * min(max(t_c - self.tm, 0.0), self.PRED_T_CAP_S)

    def _note_speed(self, e):
        """S12-20 W30: keep (t, |v|) of every fresh TRACKING estimate (any ladder state); no output depends on it alone."""
        if e["state"] != "TRACKING" or e["t"] <= 0:
            return
        if self.v_hist and e["t"] <= self.v_hist[-1][0]:
            return
        self.v_hist.append((e["t"], math.hypot(e["v"][0], e["v"][1])))
        while self.v_hist and self.v_hist[0][0] < e["t"] - 2.0 * self.VB_WINDOW_S:
            self.v_hist.pop(0)

    def seg_dist(self, xy, t_c):
        """S12-19 W24 / S12-20 W30: distance from xy to the predicted segment [m, m + u0 * seg_len(t_c)] (a point m when
        v0 is slow). Candidate test only; no goal is built from it."""
        vx, vy = self.v0
        s = math.hypot(vx, vy)
        L = self.seg_len(t_c)
        px, py = xy[0] - self.m[0], xy[1] - self.m[1]
        if L <= 0.0:
            return math.hypot(px, py)
        ux, uy = vx / s, vy / s
        a = min(max(px * ux + py * uy, 0.0), L)
        return math.hypot(px - a * ux, py - a * uy)

    def standing(self, e):
        """S12-19 W24 (H-standing-target): the candidate stands (|v| < SLOW_MPS, the moving verdict's OFF line)."""
        return math.hypot(e["v"][0], e["v"][1]) < self.SLOW_MPS

    def search_goal(self, drone):
        dx, dy = self.m[0] - drone[0], self.m[1] - drone[1]
        d = math.hypot(dx, dy)
        if d <= self.NEAR_M:
            return None
        return (self.m[0] - self.STANDOFF_M * dx / d, self.m[1] - self.STANDOFF_M * dy / d)

    def note_sent(self, epoch, now):
        """The relay published the requested new epoch."""
        self.sent_epoch, self.sent_t, self.outcome = epoch, now, "pending"

    def _update_outcome(self, now, health_epoch, health_stage):
        if self.outcome != "pending":
            return
        # S12-18 W19b: stage >= 4 (first horizon acknowledged). Stage 3 arrives for every new epoch within 0.03 s, a route
        # or not (s12_id_c3b: 31 never-activated epochs at stage 3); >= 4 came for 160 / 162 activated epochs within 0.21 s
        if health_epoch == self.sent_epoch and health_stage is not None and health_stage >= self.CERTIFIED_STAGE:
            self.outcome = "certified"
        elif now - self.sent_t >= self.OUTCOME_S:
            self.outcome = "failed"
            if self.sent is not None and self.sent[0] == "goal" and self.state == "SEARCH":
                self.goal = None  # the goal did not certify: hold at the drone for the rest of the search
                self._ev("IDENTITY_SEARCH", goal=None, region=self.region(now), epoch=self.sent_epoch,
                         why="no_certified_route", sim=round(now, 2))

    def _command(self, now, drone, why, hold=False):
        """The ladder's goal (or hold) as a new epoch when allowed, else the last one as a heartbeat."""
        kind = "goal" if (self.goal is not None and not hold) else "hold"
        xy = self.goal if kind == "goal" else (drone[0], drone[1])
        changed = (self.sent is None or self.sent[0] != kind
                   or (kind == "goal" and math.hypot(xy[0] - self.sent[1][0], xy[1] - self.sent[1][1]) >= self.EPOCH_MOVE_M))
        may = now - self.sent_t >= self.EPOCH_MIN_S and self.outcome in ("none", "certified", "failed")
        if changed and may:
            self.sent = (kind, xy)
            return {"act": kind, "goal_xy": xy, "new_epoch": True, "why": why}
        kind0, xy0 = self.sent if self.sent is not None else (kind, xy)
        return {"act": kind0, "goal_xy": xy0, "new_epoch": False, "why": why}

    # ------------------------------------------------------------------ step
    def step(self, e, now, drone, following, host_silent_s=0.0, rule=None):
        """rule: FollowPolicy's decision rule this tick; R4 / R4-timeout is the loss (R4 fires when the estimate is
        neither TRACKING- nor COASTING-fresh), the silence rule the backstop."""
        if e.get("cls", "car") != "car":
            return None
        lost = rule in ("R4", "R4-timeout") or (e["state"] != "TRACKING" and e["silent_s"] > self.LOSS_S)
        if self.state == "TRACK":
            self._note_speed(e)  # S12-20 W30
            if not (lost and following and host_silent_s <= 1.0 and e["t"] > 0):
                return None
            self.m, self.v0 = (e["x"][0], e["x"][1]), (e["v"][0], e["v"][1])
            self.tm, self.la, self.t_entry = e["t"], bool(e.get("la")), now
            self.sent, self.outcome, self.sent_t, self.ignored_t, self.reacq_t = None, "none", -1e9, None, None
            self.run_t, self.run_on, self.rejected_run = None, False, None
            self.climb_t, self.climb_timeout_logged = None, False  # S12-20 W30: the climb state reset at every entry
            self.v_peak = max((s for (t, s) in self.v_hist if self.tm - self.VB_WINDOW_S <= t <= self.tm), default=0.0)
            self._to("HOLD_REPORT" if self.la else "SEARCH", now, f"lost_{rule or 'silence'}_silent{e['silent_s']:.1f}",
                     t_meas=round(self.tm, 3), m=[round(c, 3) for c in self.m], v_b=round(self.v_b(), 2),
                     v_peak=round(self.v_peak, 2))
            if self.la:
                self._ev("IDENTITY_UNCERTAIN", m=[round(c, 2) for c in self.m], v=[round(c, 2) for c in self.v0],
                         t_meas=round(self.tm, 2), idv=e.get("idv"), sim=round(now, 2))
                self.goal = None
            else:
                self._start_search(now, drone)
        return self._continue(e, now, drone, lost)

    def _start_search(self, now, drone):
        self.goal = self.search_goal(drone)
        self._ev("IDENTITY_SEARCH", goal=[round(c, 2) for c in self.goal] if self.goal else None,
                 region=self.region(now), epoch=None, why="search_start", sim=round(now, 2))

    def _note_run(self, e):
        """S12-19 W24-OF1: the start of the tracker's current TRACKING run after the loss (the time its (re)acquisition
        caption was asked: vla_follow_live.py verify("acquired" | "reacquired") at the transition to TRACKING)."""
        if e["state"] == "TRACKING" and e["t"] > self.tm:
            if not self.run_on:
                self.run_t, self.run_on = e["t"], True
        else:
            self.run_on = False

    def _caption(self, e):
        """S12-19 W24-OF1: the (re)acquisition caption of this run: why acquired | reacquired, asked at or after run_t."""
        idv = e.get("idv")
        if (idv and idv.get("t") is not None and self.run_t is not None and idv["t"] >= self.run_t
                and idv.get("why") in ("acquired", "reacquired")):
            return idv
        return None

    def _reject_run(self, now, drone, why):
        self.rejected_run = self.run_t
        self._to("SEARCH", now, why)
        return self._command(now, drone, "idlad_search")

    def _continue(self, e, now, drone, lost):
        self._update_outcome_from_e(now)
        self._note_run(e)
        if self.state != "TRACK":
            self._note_speed(e)  # S12-20 W30: the history continues (v_peak is frozen; used only at the next entry)
        st = self.state
        if st == "HOLD_REPORT":
            if now - self.t_state >= self.HOLD_REPORT_S:
                self._to("SEARCH", now, "hold_report_done")
                self._start_search(now, drone)
                return self._continue(e, now, drone, lost)
            return self._command(now, drone, "idlad_hold_report")
        if st == "SEARCH":
            fresh = e["state"] == "TRACKING" and e["t"] > self.tm
            if fresh:
                d = math.hypot(e["x"][0] - self.m[0], e["x"][1] - self.m[1])
                ds = self.seg_dist(e["x"], e["t"])  # S12-19 W24: the region along the predicted path
                fit = "motion" if self.fits(e) else ("standing" if self.standing(e) else None)
                if self.run_t is not None and self.run_t == self.rejected_run:
                    fit = None  # S12-19 W24-OF1: this run was rejected in CONFIRMING
                if ds <= self.region(now) and fit is not None:
                    if not self.la or (e.get("am") is not None and e["am"] >= self.MARGIN_OK):
                        self._to("TRACK", now, f"regained_d{ds:.1f}", d_m=round(d, 2), fit=fit,
                                 seg_L=round(self.seg_len(e["t"]), 2), v_b=round(self.v_b(), 2))
                        return None
                    self.reacq_t = e["t"]
                    self._to("CONFIRMING", now, f"candidate_d{ds:.1f}", d_m=round(d, 2), fit=fit,
                             seg_L=round(self.seg_len(e["t"]), 2), v_b=round(self.v_b(), 2))
                    return self._command(now, drone, "idlad_confirm", hold=True)
                if self.ignored_t is None or now - self.ignored_t >= 1.0:
                    self.ignored_t = now
                    self._ev("IDENTITY_SEARCH", goal=[round(c, 2) for c in self.goal] if self.goal else None,
                             region=self.region(now), epoch=self.sent_epoch,
                             why=("rejected_run" if self.run_t is not None and self.run_t == self.rejected_run
                                  else f"ignored_candidate_d{d:.1f}_fit{int(self.fits(e))}"), d_seg=round(ds, 2),
                             standing=int(self.standing(e)), seg_L=round(self.seg_len(e["t"]), 2),
                             v_b=round(self.v_b(), 2), sim=round(now, 2))
            if now - self.t_entry >= self.TIME_LIMIT_S:
                if fresh and self.fits(e):
                    self._to("FOLLOW_UNCONFIRMED", now, "time_limit_fitting_candidate")
                    self._ev("IDENTITY_UNCONFIRMED", x=[round(c, 2) for c in e["x"][:2]], sim=round(now, 2))
                    return {"act": "follow", "unconfirmed": True}
                return self._give_up(now, drone, "time_limit")
            return self._command(now, drone, "idlad_search")
        if st == "CONFIRMING":
            idv = self._caption(e)  # S12-19 W24-OF1: acquired | reacquired, asked at this run's start
            if idv is not None:
                if idv.get("v") == "positive":
                    self._to("TRACK", now, "caption_positive", caption_t=round(idv["t"], 2), caption_why=idv.get("why"))
                    return None
                return self._reject_run(now, drone, "caption_negative")
            if now - self.t_state >= self.CONFIRM_S or lost:
                return self._reject_run(now, drone, "no_caption" if not lost else "lost_again")
            return self._command(now, drone, "idlad_confirm", hold=True)
        if st == "FOLLOW_UNCONFIRMED":
            idv = e.get("idv")
            if idv and idv.get("t") is not None and idv["t"] >= self.t_state:
                if idv.get("v") == "positive":
                    self._to("TRACK", now, "caption_positive")
                    return None
                return self._give_up(now, drone, "caption_negative")
            if lost:
                return self._give_up(now, drone, "lost_again")
            return {"act": "follow", "unconfirmed": True}
        if st == "GIVE_UP":
            return self._home(now, drone)
        return None

    def _update_outcome_from_e(self, now):
        self._update_outcome(now, getattr(self, "health_epoch", None), getattr(self, "health_stage", None))

    def _climb(self, now, drone):
        """S12-19 (W25, the user's decision): the climb in place at GIVE_UP, before the first home leg; None = go on."""
        if self.sent is not None and self.sent[0] == "home":
            return None  # the legs have started
        z = drone[2] if len(drone) > 2 and drone[2] is not None else None
        if self.sent is None or self.sent[0] != "climb":
            if z is None or z >= self.CLIMB_OK_Z_M:
                return None
            self.sent, self.climb_t = ("climb", (float(drone[0]), float(drone[1]))), now
            self._ev("IDENTITY_GIVE_UP", why="climb", z=round(z, 2), goal=[round(c, 2) for c in self.sent[1]],
                     sim=round(now, 2))
            return {"act": "goal", "goal_xy": self.sent[1], "new_epoch": True, "why": "idlad_give_up_climb",
                    "z": self.HOME_Z_M}
        if z is not None and z >= self.CLIMB_OK_Z_M:
            return None
        if now - self.climb_t >= self.CLIMB_TIMEOUT_S:
            if not getattr(self, "climb_timeout_logged", False):
                self.climb_timeout_logged = True
                self._ev("IDENTITY_GIVE_UP", why="climb_timeout", z=round(z, 2) if z is not None else None,
                         sim=round(now, 2))
            return None
        return {"act": "goal", "goal_xy": self.sent[1], "new_epoch": False, "why": "idlad_give_up_climb",
                "z": self.HOME_Z_M}

    def _give_up(self, now, drone, why):
        self._to("GIVE_UP", now, why)
        self._ev("IDENTITY_GIVE_UP", home=list(self.home) if self.home else None, why=why, sim=round(now, 2))
        return self._home(now, drone)

    def _home(self, now, drone):
        """The return to the start point in legs of at most HOME_LEG_M along the straight line from the drone, each a
        new terminal epoch only after the previous leg's outcome (S12-18 W19a); at the start point: nothing more."""
        if self.home is None:
            return {"act": "stop"}
        climb = self._climb(now, drone)
        if climb is not None:
            return climb
        dx, dy = self.home[0] - drone[0], self.home[1] - drone[1]
        d = math.hypot(dx, dy)
        if d <= self.HOME_ARRIVE_M and self.sent is not None and self.sent[0] == "home" and self.sent[1] == self.home:
            return {"act": "stop"}
        leg = self.home if d <= self.HOME_LEG_M else (drone[0] + self.HOME_LEG_M * dx / d, drone[1] + self.HOME_LEG_M * dy / d)
        first = self.sent is None or self.sent[0] != "home"
        may = now - self.sent_t >= self.EPOCH_MIN_S and self.outcome in ("none", "certified", "failed")
        if first and self.sent is not None and self.sent[0] == "climb" and not may:
            return {"act": "goal", "goal_xy": self.sent[1], "new_epoch": False, "why": "idlad_give_up_climb",
                    "z": self.HOME_Z_M}
        # S12-19 W26-OF2: the next leg only at the current leg's end, or the current leg re-sent after its epoch failed
        done = not first and math.hypot(drone[0] - self.sent[1][0], drone[1] - self.sent[1][1]) <= self.LEG_DONE_M
        failed = not first and self.outcome == "failed"
        if first or (may and ((done and self.sent[1] != self.home) or failed)):
            self.sent = ("home", leg)
            return {"act": "goal", "goal_xy": leg, "new_epoch": True, "why": "idlad_give_up_home", "z": self.HOME_Z_M}
        return {"act": "goal", "goal_xy": self.sent[1], "new_epoch": False, "why": "idlad_give_up_home", "z": self.HOME_Z_M}
