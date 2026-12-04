"""Target measurement + single-target tracker (prototype, Python). No simulator truth, no world
names or coordinates in this module (spec R2, I5). Production would be C++ per
CPP_BEST_PRACTICES.md; this prototype fixes the logic and the numbers.

Frames: world = the navigation map frame (ENU here). Camera body frame: x forward, y left, z up.
The filter runs in the world frame, so the vehicle's own motion is compensated by construction:
every measurement is placed in the world with the vehicle pose at the IMAGE stamp.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

# ---------------------------------------------------------------- measurement
FX = FY = 640.0 / math.tan(math.radians(60.0))  # HFOV 120 deg at 1280 px
CX, CY = 640.0, 480.0
MIN_STEREO_PTS = 15
H_CLASS = {"car": 1.50, "person": 1.75}  # nominal heights for the size fallback
# The box bottom / visible surface is the target's near side; its footprint centre lies
# about this far farther along the horizontal view ray (class prior).
NEAR_SIDE_OFFSET_M = {"car": 1.3, "person": 0.15}


def ray_cam(u: float, v: float) -> np.ndarray:
    return np.array([1.0, -(u - CX) / FX, -(v - CY) / FY])


@dataclass
class Measurement:
    stamp: float
    position: np.ndarray  # world, footprint centre estimate
    cov: np.ndarray  # 3x3
    source: str
    cls: str
    conf: float
    box: tuple
    app: object = None  # S12-4 T2r: HSV descriptor (np.ndarray, L2-normalised) or None


def measure(box, cls, conf, stamp, cloud_cam, cam_pos, cam_rot, cam_height_above_ground):
    """Box + optional depth cloud (camera body frame, already filtered to valid points)
    -> Measurement in the world frame, or None."""
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    p_cam, src, sigma_r = None, None, None
    if cloud_cam is not None and len(cloud_cam):
        P = cloud_cam[cloud_cam[:, 0] > 0.1]
        u = CX - FX * P[:, 1] / P[:, 0]
        v = CY - FY * P[:, 2] / P[:, 0]
        m = (u >= x1 + 0.25 * w) & (u <= x2 - 0.25 * w) & (v >= y1 + 0.3 * h) & (v <= y1 + 0.8 * h)
        if m.sum() >= MIN_STEREO_PTS:
            p_cam = ray_cam((x1 + x2) / 2, y1 + 0.55 * h) * float(np.median(P[m, 0]))
            src, sigma_r = "stereo", 0.25
    if p_cam is None:
        rb = cam_rot @ ray_cam((x1 + x2) / 2, y2)  # WORLD-frame ray: the camera is not level
        if rb[2] < -0.02 and cam_height_above_ground is not None:
            p_cam = cam_rot.T @ (rb * (cam_height_above_ground / -rb[2]))
            src = "ground"
            sigma_r = 0.04 * float(np.linalg.norm(p_cam[:2])) + 0.2
        elif h >= 8:
            rng = FY * H_CLASS[cls] / h
            r = ray_cam((x1 + x2) / 2, (y1 + y2) / 2)
            p_cam = r / np.linalg.norm(r) * rng
            src, sigma_r = "size", 0.15 * rng + 0.3
    if p_cam is None:
        return None
    world = cam_pos + cam_rot @ p_cam
    ray_h = world[:2] - cam_pos[:2]
    n = float(np.linalg.norm(ray_h))
    if n > 1e-6:
        world[:2] += ray_h / n * NEAR_SIDE_OFFSET_M[cls]
    # covariance: range uncertainty along the ray, ~1.5 px across it
    rng = max(n, 0.5)
    sigma_t = rng * 1.5 / FX + 0.1
    d = np.array([ray_h[0] / max(n, 1e-6), ray_h[1] / max(n, 1e-6), 0.0])
    e = np.array([-d[1], d[0], 0.0])
    cov = sigma_r**2 * np.outer(d, d) + sigma_t**2 * np.outer(e, e) + np.diag([0, 0, 0.3**2])
    return Measurement(stamp, world, cov, src, cls, conf, tuple(box))


class CameraCalm:
    """Camera speed / yaw rate between successive images -> calm flag for the moving verdict."""

    def __init__(self, max_speed=1.5, max_yaw_rate=0.35):
        self.max_speed, self.max_yaw_rate, self.prev = max_speed, max_yaw_rate, None

    def __call__(self, stamp, cam_pos, cam_rot):
        yaw = math.atan2(cam_rot[1][0], cam_rot[0][0])
        calm = True
        if self.prev is not None and stamp - self.prev[0] > 1e-3:
            dt = stamp - self.prev[0]
            spd = math.hypot(cam_pos[0] - self.prev[1], cam_pos[1] - self.prev[2]) / dt
            yr = abs(math.remainder(yaw - self.prev[3], 2.0 * math.pi)) / dt
            calm = spd <= self.max_speed and yr <= self.max_yaw_rate
        self.prev = (stamp, cam_pos[0], cam_pos[1], yaw)
        return calm


# ---------------------------------------------------------------- tracker
class State(Enum):
    ACQUIRING = 0
    TRACKING = 1
    COASTING = 2
    REACQUIRING = 3
    LOST = 4


@dataclass
class TrackerConfig:
    accel_noise: float = 1.5  # m/s^2, white-acceleration spectral density sqrt
    gate_chi2: float = 11.34  # 3 dof, 99 %
    acquire_hits: int = 3
    acquire_window_s: float = 1.0
    coast_after_s: float = 0.4  # no update this long -> COASTING
    reacquire_after_s: float = 2.0  # coasting this long -> REACQUIRING
    lost_after_s: float = 10.0  # without an update this long -> LOST
    reacq_gate_max_m: float = 15.0
    coast_velocity_decay_tau_s: float = 6.0  # predicted velocity relaxes while unobserved
    max_speed_mps: float = 15.0
    # S5a attempt 1 (2026-11-12): a parked car's velocity estimate was noise of up to 4.8 m/s; coasting
    # along it moved the prediction 14-20 m off and the capped re-acquire gate then refused the real
    # car. With coast_min_speed_mps > 0 a track coasts along its velocity only if its speed stayed
    # >= that value at every update of the last coast_motion_window_s; otherwise it coasts in place.
    # 0 = the old behaviour (persons).
    coast_min_speed_mps: float = 0.0
    coast_motion_window_s: float = 1.0
    # 2026-11-12 (supervisor step 2): HYSTERESIS instead of the attempt-2 window rule (S5a 2: one
    # 0.67 m/s update of a car driving at 1.5 m/s froze its prediction). Moving ON when the last
    # coast_n_on updates (within 2 s) all have speed >= coast_min_speed_mps and a consistent heading
    # (each within coast_heading_spread_deg of their circular mean), or when the last >= 4 updates
    # (0.6-1.5 s) move steadily (net speed >= coast_min_speed_mps, monotonic along the net direction).
    # OFF when the last coast_n_off updates all have speed < coast_off_speed_mps. Reset at a new track.
    coast_off_speed_mps: float = 0.5
    coast_n_on: int = 5
    coast_n_off: int = 5
    coast_heading_spread_deg: float = 30.0
    # Only updates taken with a calm camera count toward the verdict (as the relay policy's rule b and
    # its yaw-rate rule): camera horizontal speed <= this and yaw rate <= coast_calm_yaw_rate. Offline
    # (S5a 1): without it a parked car turned "moving" while the drone flew a step-aside at 3.5 m/s.
    coast_calm_cam_speed_mps: float = 1.5
    coast_calm_yaw_rate: float = 0.35
    # the positions path also needs the target to move AWAY from the camera by this much
    coast_away_gain_m: float = 0.5
    # S12-4 U5: T2r (reports/s12_2_step4.md T2). False (default) = today's tracker (T0), no line of it runs.
    # True: exactly T0 while the track is continuous (silent <= t2r_s_cont); after a loss T2's rules: appearance gate
    # (cosine to the track's EMA descriptor >= tau_app, >= tau_re once silent > reacquire_after_s), ambiguity rule
    # (best two gated costs d2/chi2 within t2r_margin -> commit to none), kinematic probation (the candidate's own
    # velocity over t2r_prob_window_s against the pre-loss velocity; fail -> banned for t2r_ban_s).
    t2r: bool = False
    t2r_s_cont: float = 0.6
    t2r_tau_app: float = 0.60
    t2r_tau_re: float = 0.65
    t2r_margin: float = 0.10
    t2r_ban_s: float = 2.0
    t2r_ban_radius_m: float = 1.5
    t2r_prob_window_s: float = 0.6
    t2r_prob_min_meas: int = 4
    t2r_ema_alpha: float = 0.1
    # S12-7 X1c: failure ladder row 5 (reports/s12_tracking_design.md §c ambiguity rule, §g row 5). False (default) =
    # no line of it runs (byte-identical). True, on the T0 path (T0, and T2r's continuous regime): when the two best
    # gated candidates' normalised costs d2/chi2 differ by < row5_margin, commit to none that frame; row5_frames such
    # frames within row5_window_s -> AMBIGUOUS (amb_on): no commitment until the gates separate (exactly one gated
    # candidate, chained frame to frame, for >= row5_resolve_s, kinematically consistent with the velocity before the
    # ambiguity: heading within 45 deg and speed ratio 0.5-2, or both slow, as T2r's probation); after row5_timeout_s
    # unresolved the track is LOST (the ladder's rows 3/4; with the brain on, a new seed).
    row5: bool = False
    row5_margin: float = 0.10
    row5_frames: int = 3
    row5_window_s: float = 2.0
    row5_resolve_s: float = 1.0
    row5_timeout_s: float = 10.0
    # candidates whose positions lie closer than this are one object (the detector's duplicate / split boxes of one car:
    # user_s5a_2 at 141.5-141.8 s gave 2-3 boxes of the red car 0.2-0.7 m apart and a false row-5 declaration). Two car
    # footprint centres cannot be closer than a car's width (2.14 m); the best-cost one of a cluster stands for it.
    row5_dup_m: float = 1.5


@dataclass
class Track:
    cfg: TrackerConfig = field(default_factory=TrackerConfig)
    state: State = State.LOST
    x: np.ndarray = field(default_factory=lambda: np.zeros(6))
    P: np.ndarray = field(default_factory=lambda: np.eye(6) * 1e3)
    t: float = -1.0  # filter time (stamp of the last update / prediction base)
    last_update: float = -1.0
    hits: list = field(default_factory=list)
    updates: int = 0
    speed_hist: list = field(default_factory=list)  # (stamp, speed) at updates (kept for logs)
    motion_hist: list = field(default_factory=list)  # (stamp, vx, vy, x, y, range to camera) at calm updates, last 2 s
    moving_flag: bool = False
    moving_why: str = "init"
    # S12-4 T2r bookkeeping (unused when cfg.t2r is False)
    app_ema: object = None
    pre_v: object = None
    bans: list = field(default_factory=list)       # (stamp, xy, vxy) of rejected candidates
    cand_hist: list = field(default_factory=list)  # (stamp, [xy, ...]) of every offered frame, last 1.0 s
    t2r_last: dict = field(default_factory=dict)   # the last T2-regime decision (for the log)
    # S12-7 row 5 bookkeeping (unused when cfg.row5 is False)
    amb_hist: list = field(default_factory=list)    # stamps of ambiguous frames
    amb_on: bool = False
    amb_since: float = -1.0
    amb_pre_v: object = None
    amb_chain: list = field(default_factory=list)   # (stamp, xy) of the single gated candidate while AMBIGUOUS
    amb_cands: list = field(default_factory=list)   # boxes of the candidates at the declaration (for the captions)
    amb_events: list = field(default_factory=list)  # (kind, stamp, detail) since the last read (for the log)
    row5_last: dict = field(default_factory=dict)

    def moving(self):
        if self.cfg.coast_min_speed_mps <= 0.0:
            return True
        return self.moving_flag

    def _update_moving(self):
        c = self.cfg
        if c.coast_min_speed_mps <= 0.0:
            return
        h = self.motion_hist
        if not self.moving_flag:
            last = h[-c.coast_n_on:]
            if len(last) == c.coast_n_on and min(math.hypot(q[1], q[2]) for q in last) >= c.coast_min_speed_mps:
                ang = [math.atan2(q[2], q[1]) for q in last]
                mean = math.atan2(sum(map(math.sin, ang)), sum(map(math.cos, ang)))
                if max(abs(math.remainder(a - mean, 2.0 * math.pi)) for a in ang) <= math.radians(c.coast_heading_spread_deg):
                    self.moving_flag, self.moving_why = True, "velocity"
                    return
            p = [q for q in h if h[-1][0] - q[0] <= 1.5]
            if len(p) >= 4 and p[-1][0] - p[0][0] >= 0.6 and p[-1][5] - p[0][5] >= c.coast_away_gain_m:
                dt = p[-1][0] - p[0][0]
                dx, dy = p[-1][3] - p[0][3], p[-1][4] - p[0][4]
                net = math.hypot(dx, dy)
                if net / dt >= c.coast_min_speed_mps:
                    along = [(q[3] - p[0][3]) * dx / net + (q[4] - p[0][4]) * dy / net for q in p]
                    if all(b >= a - 0.05 for a, b in zip(along, along[1:])):
                        self.moving_flag, self.moving_why = True, "positions"
        else:
            last = h[-c.coast_n_off:]
            if len(last) == c.coast_n_off and max(math.hypot(q[1], q[2]) for q in last) < c.coast_off_speed_mps:
                self.moving_flag, self.moving_why = False, "slow"

    def _F_Q(self, dt):
        F = np.eye(6)
        F[0:3, 3:6] = np.eye(3) * dt
        q = self.cfg.accel_noise**2
        Q = np.zeros((6, 6))
        for i in range(3):
            qi = q if i < 2 else q * 0.1
            Q[i, i] = qi * dt**3 / 3
            Q[i, i + 3] = Q[i + 3, i] = qi * dt**2 / 2
            Q[i + 3, i + 3] = qi * dt
        return F, Q

    def predict_to(self, t):
        """State and covariance at time t (no mutation)."""
        dt = t - self.t
        if dt <= 0:
            return self.x.copy(), self.P.copy()
        F, Q = self._F_Q(dt)
        x = F @ self.x
        P = F @ self.P @ F.T + Q
        unobserved = t - self.last_update
        if self.state in (State.COASTING, State.REACQUIRING) and unobserved > 0 and not self.moving():
            x[0:3] = self.x[0:3]
            x[3:6] = 0.0
        elif self.state in (State.COASTING, State.REACQUIRING) and unobserved > 0:
            k = math.exp(-unobserved / self.cfg.coast_velocity_decay_tau_s)
            x[3:6] = self.x[3:6] * k
            x[0:3] = self.x[0:3] + self.x[3:6] * self.cfg.coast_velocity_decay_tau_s * (1 - math.exp(-dt / self.cfg.coast_velocity_decay_tau_s))
        return x, P

    def gate_radius(self, t):
        _, P = self.predict_to(t)
        return min(self.cfg.reacq_gate_max_m, 3.0 * math.sqrt(max(P[0, 0], P[1, 1])))

    def step(self, now):
        """Fast-loop tick: advance the state machine on time alone."""
        if self.state == State.LOST:
            return
        silent = now - self.last_update
        if self.cfg.row5 and self.amb_on and now - self.amb_since > self.cfg.row5_timeout_s:
            self.amb_on = False
            self.amb_events.append(("timeout", now, {"since": round(self.amb_since, 3)}))
            self.state = State.LOST
            return
        if self.state == State.ACQUIRING and silent > self.cfg.acquire_window_s:
            self.state = State.LOST
        elif self.state == State.TRACKING and silent > self.cfg.coast_after_s:
            self.state = State.COASTING
        elif self.state == State.COASTING and silent > self.cfg.reacquire_after_s:
            self.state = State.REACQUIRING
        elif self.state == State.REACQUIRING and silent > self.cfg.lost_after_s:
            self.state = State.LOST

    def _init(self, m):
        self.x = np.r_[m.position, 0, 0, 0]
        self.P = np.zeros((6, 6))
        self.P[0:3, 0:3] = m.cov + np.eye(3) * 0.01
        self.P[3:6, 3:6] = np.eye(3) * (self.cfg.max_speed_mps / 2) ** 2
        self.t = self.last_update = m.stamp
        self.hits = [m.stamp]
        self.updates = 1
        self.speed_hist = []
        self.motion_hist = []
        self.moving_flag, self.moving_why = False, "new_track"
        self.state = State.ACQUIRING
        if self.cfg.row5:
            self.amb_hist, self.amb_on, self.amb_chain, self.amb_cands = [], False, [], []
        if self.cfg.t2r:  # a new track is a new identity: its appearance and velocity start afresh
            self.app_ema = None if m.app is None else np.asarray(m.app, float)
            self.pre_v, self.bans = None, []

    def offer(self, cands, calm=True, cam_xy=None):
        """Delayed, timestamped measurements of ONE image (same stamp). Returns the accepted
        measurement or None. Out-of-order (older than the filter time) frames are dropped.
        calm / cam_xy: camera state at the image (for the moving verdict only)."""
        if not cands:
            return None
        stamp = cands[0].stamp
        if self.state == State.LOST:
            best = max(cands, key=lambda m: m.conf)
            self._init(best)
            return best
        if stamp < self.t:
            return None
        x, P = self.predict_to(stamp)
        H = np.zeros((3, 6)); H[:, 0:3] = np.eye(3)
        if self.cfg.t2r:
            self.cand_hist = [q for q in self.cand_hist if stamp - q[0] <= 1.0] + [(stamp, [m.position[:2].copy() for m in cands])]
            if self.state != State.ACQUIRING and stamp - self.last_update > self.cfg.t2r_s_cont:
                best = self._t2_select(cands, x, P, H, stamp)
                if best is None:
                    return None
                return self._accept(best, x, P, H, stamp, calm, cam_xy, regime="T2")
        best, best_d2 = None, None
        gated = []
        for m in cands:
            S = H @ P @ H.T + m.cov
            r = m.position - H @ x
            d2 = float(r @ np.linalg.solve(S, r))
            if self.state == State.REACQUIRING:
                ok = float(np.linalg.norm(r[:2])) <= max(3.0, self.gate_radius(stamp))
            else:
                ok = d2 <= self.cfg.gate_chi2
            if ok:
                gated.append((d2, m))
            if ok and (best_d2 is None or d2 < best_d2):
                best, best_d2 = m, d2
        if self.cfg.row5 and self.state != State.ACQUIRING and not self._row5_commit(gated, stamp):
            return None
        if best is None:
            return None
        return self._accept(best, x, P, H, stamp, calm, cam_xy, regime="T0")

    def _row5_commit(self, gated, stamp):
        """Row 5 on one frame's gated candidates (d2, m). True = commit to the best as T0 does; False = commit to none."""
        c = self.cfg
        gated = sorted(gated, key=lambda q: q[0])
        kept = []
        for q in gated:  # duplicate boxes of one object (see row5_dup_m): the best cost stands for the cluster
            if all(float(np.linalg.norm(q[1].position[:2] - k[1].position[:2])) >= c.row5_dup_m for k in kept):
                kept.append(q)
        gated = kept
        if self.amb_on:
            if len(gated) >= 2:
                self.amb_chain = []
                self.row5_last = {"stamp": stamp, "amb": True, "gated": len(gated), "take": "wait_two"}
                return False
            if not gated:
                self.row5_last = {"stamp": stamp, "amb": True, "gated": 0, "take": "wait_none"}
                return False
            p = gated[0][1].position[:2]
            if self.amb_chain and float(np.linalg.norm(p - self.amb_chain[-1][1])) > max(0.8, 6.0 * (stamp - self.amb_chain[-1][0])):
                self.amb_chain = []
            self.amb_chain.append((stamp, p.copy()))
            span = self.amb_chain[-1][0] - self.amb_chain[0][0]
            if span < c.row5_resolve_s or len(self.amb_chain) < 4:
                self.row5_last = {"stamp": stamp, "amb": True, "gated": 1, "take": f"chain_{span:.2f}s"}
                return False
            tt = np.array([q[0] for q in self.amb_chain]); xy = np.array([q[1] for q in self.amb_chain])
            tc = tt - tt.mean(); vc = (tc @ (xy - xy.mean(0))) / max(float(tc @ tc), 1e-6)
            vt = self.amb_pre_v if self.amb_pre_v is not None else np.zeros(2)
            sc, st_ = float(np.linalg.norm(vc)), float(np.linalg.norm(vt))
            if st_ < 0.5 and sc < 0.8:
                ok = True
            elif st_ >= 0.5 and sc >= 0.5:
                ok = float(vc @ vt) / (sc * st_) >= math.cos(math.radians(45)) and 0.5 <= sc / st_ <= 2.0
            else:
                ok = False
            det = {"span_s": round(span, 2), "vc": [round(float(v), 2) for v in vc], "vt": [round(float(v), 2) for v in vt]}
            if not ok:
                self.amb_chain = self.amb_chain[-1:]
                self.row5_last = {"stamp": stamp, "amb": True, "gated": 1, "take": "chain_inconsistent", **det}
                return False
            self.amb_on = False
            self.amb_chain = []
            self.amb_hist = []
            self.amb_events.append(("resolved", stamp, det))
            self.row5_last = {"stamp": stamp, "amb": False, "gated": 1, "take": "resolved", **det}
            return True
        if len(gated) >= 2 and (gated[1][0] - gated[0][0]) / c.gate_chi2 < c.row5_margin:
            self.amb_hist = [t for t in self.amb_hist if stamp - t <= c.row5_window_s] + [stamp]
            self.row5_last = {"stamp": stamp, "amb": False, "gated": len(gated), "take": "none_frame",
                              "cost": [round(q[0] / c.gate_chi2, 3) for q in gated[:3]], "n_recent": len(self.amb_hist)}
            if len(self.amb_hist) >= c.row5_frames:
                self.amb_on, self.amb_since, self.amb_chain = True, stamp, []
                self.amb_pre_v = self.x[3:5].copy()
                self.amb_cands = [list(q[1].box) for q in gated]
                self.amb_events.append(("declared", stamp, {"gated": len(gated), "boxes": self.amb_cands,
                                                            "pos": [q[1].position[:2].round(2).tolist() for q in gated]}))
                self.row5_last["take"] = "declared"
            return False
        return True

    def _accept(self, best, x, P, H, stamp, calm, cam_xy, regime):
        S = H @ P @ H.T + best.cov
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ (best.position - H @ x)
        self.P = (np.eye(6) - K @ H) @ P
        sp = float(np.linalg.norm(self.x[3:5]))
        if sp > self.cfg.max_speed_mps:
            self.x[3:5] *= self.cfg.max_speed_mps / sp
        self.t = self.last_update = stamp
        self.updates += 1
        self.speed_hist = [(t_, s_) for t_, s_ in self.speed_hist if stamp - t_ <= self.cfg.coast_motion_window_s] + [(stamp, sp)]
        if calm:
            rng = math.hypot(self.x[0] - cam_xy[0], self.x[1] - cam_xy[1]) if cam_xy is not None else 0.0
            self.motion_hist = [q for q in self.motion_hist if stamp - q[0] <= 2.0] + [
                (stamp, float(self.x[3]), float(self.x[4]), float(self.x[0]), float(self.x[1]), rng)]
            self._update_moving()
        if self.state == State.ACQUIRING:
            self.hits = [h for h in self.hits if stamp - h <= self.cfg.acquire_window_s] + [stamp]
            if len(self.hits) >= self.cfg.acquire_hits:
                self.state = State.TRACKING
        else:
            self.state = State.TRACKING
        if self.cfg.row5 and self.amb_on and regime == "T2":
            # T2r after a loss: T2's rules (appearance gate, its own ambiguity rule, kinematic probation) accepted a
            # candidate, which resolves row 5's ambiguity as well
            self.amb_on, self.amb_chain, self.amb_hist = False, [], []
            self.amb_events.append(("resolved_t2", stamp, {}))
        if self.cfg.t2r and regime == "T0":
            # continuous: the pre-loss velocity and the appearance EMA follow the track; frozen after a loss
            self.pre_v = self.x[3:5].copy()
            if best.app is not None:
                a = np.asarray(best.app, float)
                self.app_ema = a if self.app_ema is None else (1 - self.cfg.t2r_ema_alpha) * self.app_ema + self.cfg.t2r_ema_alpha * a
        return best

    def _t2_select(self, cands, x, P, H, stamp):
        """T2's rules after a loss (T2r). Returns the candidate to take, or None (logged in self.t2r_last)."""
        c = self.cfg
        silent = stamp - self.last_update
        reacq = silent > c.reacquire_after_s
        self.bans = [b for b in self.bans if stamp - b[0] < c.t2r_ban_s]
        ema = None if self.app_ema is None else self.app_ema / max(np.linalg.norm(self.app_ema), 1e-9)
        tau = c.t2r_tau_re if reacq else c.t2r_tau_app
        scored, why = [], {"gate": 0, "app": 0, "ban": 0}
        for m in cands:
            S = H @ P @ H.T + m.cov
            r = m.position - H @ x
            d2 = float(r @ np.linalg.solve(S, r))
            ok = (float(np.linalg.norm(r[:2])) <= max(3.0, self.gate_radius(stamp))) if self.state == State.REACQUIRING else d2 <= c.gate_chi2
            if not ok:
                why["gate"] += 1; continue
            if ema is not None:
                cs = float(np.dot(np.asarray(m.app, float), ema)) if m.app is not None else -1.0
                if cs < tau:
                    why["app"] += 1; continue
            if any(np.linalg.norm(m.position[:2] - (b[1] + b[2] * (stamp - b[0]))) <= c.t2r_ban_radius_m for b in self.bans):
                why["ban"] += 1; continue
            scored.append((d2 / c.gate_chi2, m))
        scored.sort(key=lambda q: q[0])
        self.t2r_last = {"stamp": stamp, "silent": round(silent, 3), "n": len(cands), "gated": len(scored), **why}
        if not scored:
            self.t2r_last["take"] = "none"; return None
        if len(scored) > 1 and scored[1][0] - scored[0][0] < c.t2r_margin:
            self.t2r_last["take"] = "ambiguous"; return None
        take = scored[0][1]
        # kinematic probation: the candidate's own velocity over the last window, chained through the offered frames
        pts, p = [(stamp, take.position[:2])], take.position[:2]
        for t_, xs in reversed(self.cand_hist[:-1]):
            if stamp - t_ > c.t2r_prob_window_s:
                break
            if not xs:
                continue
            d = [float(np.linalg.norm(q - p)) for q in xs]
            k = int(np.argmin(d))
            if d[k] <= max(0.8, 6.0 * (pts[-1][0] - t_)):
                p = xs[k]; pts.append((t_, p))
        if len(pts) < c.t2r_prob_min_meas:
            self.t2r_last["take"] = f"probation_short_{len(pts)}"; return None
        dt = max(pts[0][0] - pts[-1][0], 1e-3)
        vc = (pts[0][1] - pts[-1][1]) / dt
        vt = self.pre_v if self.pre_v is not None else np.zeros(2)
        sc, st_ = float(np.linalg.norm(vc)), float(np.linalg.norm(vt))
        # S12-4 own fix (the branch no modelled cell exercises: the target at rest before the loss). Over 0.6 s the
        # end-point speed of a parked car's measurements is mostly noise (s5c_1: 3.0 and 1.1 m/s for a parked car,
        # banned, then lost). There the candidate's speed is the least-squares slope over the chained points and
        # "slow" means below 0.8 m/s plus twice that slope's noise (sigma_pos from the candidate's covariance).
        if st_ < 0.5:
            tt = np.array([q[0] for q in pts]); xy = np.array([q[1] for q in pts])
            tc_ = tt - tt.mean(); den = max(float(tc_ @ tc_), 1e-6)
            v_ls = (tc_ @ (xy - xy.mean(0))) / den
            sig_pos = math.sqrt(max(float(np.linalg.eigvalsh(take.cov[:2, :2]).max()), 0.0))
            sig_v = sig_pos / math.sqrt(den)
            self.t2r_last.update(v_ls=round(float(np.linalg.norm(v_ls)), 2), sig_v=round(sig_v, 2))
            ok = float(np.linalg.norm(v_ls)) < 0.8 + 2.0 * sig_v
        elif sc >= 0.5:  # the target was moving: the modelled rule, unchanged
            ok = float(vc @ vt) / (sc * st_) >= math.cos(math.radians(45)) and 0.5 <= sc / st_ <= 2.0
        else:
            ok = False
        self.t2r_last.update(vc=[round(float(v), 2) for v in vc], vt=[round(float(v), 2) for v in vt])
        if not ok:
            self.bans.append((stamp, take.position[:2].copy(), vc))
            self.t2r_last["take"] = "probation_fail"; return None
        self.t2r_last["take"] = "accept"
        return take
