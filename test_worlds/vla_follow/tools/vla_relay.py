"""Test-only follow relay (brief v7). Runs INSIDE the container (rclpy); untracked.

The host detector/tracker never publishes a NavigationObjective. It sends its target estimate
to this relay over localhost UDP; the relay alone owns the objective channel:
  * epoch readout: the planner's current objective epoch from NavigationHealth.mission_epoch
    (production_mppi_node_health.cpp:49,85) and MissionWaypointAcknowledgement; every epoch
    the relay sends is above the largest epoch seen anywhere, sample_sequence strictly rises;
  * standoff goal (never the target itself), clamping, throttling (heartbeat of epochs);
  * dead-man: on LOST / stale estimate / host silence > HOST_SILENCE_S it sends ONE explicit
    IMMEDIATE_HOLD objective at the drone's own current position;
  * any objective on the channel it did not send (e.g. the mission monitor's return trail)
    makes it stand down for good.
It also forwards the vehicle's own pose (VehicleNavigationState + PX4 attitude) to the host,
which needs it at the image stamps (the host cannot read these message types).

Modes: shadow (computes and logs what it WOULD publish; publishes nothing) | live.
Usage (container): python3 vla_relay.py --mode shadow --log <dir>
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import time

import rclpy
import rclpy.clock
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from drone_city_nav.msg import (MissionWaypointAcknowledgement, NavigationHealth,
                                NavigationObjective, VehicleNavigationState)
from px4_msgs.msg import VehicleAttitude

EST_PORT = 47812  # host -> relay: target estimates
LADDER_PORT = 47815  # host ladder watchdog -> relay (S12-5, --ladder only): {"k": "ladder_final", "row": n, "why": ...}
POSE_PORT = 47811  # relay -> host: vehicle pose

# Standoff (brief v6 F3 / v7): 5.0 m behind the target on the drone's side, 3.0 m up.
STANDOFF_M = 5.0
STANDOFF_Z_M = 3.0
MIN_TARGET_SEPARATION_M = 4.0
# Obstacle-memory grid (urban_mvp.yaml grid origin -30,-30, 345 x 525 m) with a 2 m margin,
# intersected with this test world's walled area. Altitude envelope 1.0-30 m (the test
# world's canonical file says 30, below the 32 m planner envelope).
X_LIM = (max(-28.0, 12.0), min(313.0, 112.0))
# y up to 60: the open area north of the buildings (S2 hover area at y = 38) is test ground too.
Y_LIM = (max(-28.0, -25.0), min(493.0, 60.0))
Z_LIM = (1.0, 30.0)
# Supervisor 2026-11-12 (reports/s5_altitude.md): G1 an IMMEDIATE_HOLD never pins the drone below
# HOLD_Z_FLOOR_M (planner frame; the relay's 3.0 standoff reads 2.75 m truth); G2 while the drone is
# low or sinking fast (own z < ALT_FREEZE_Z_M or vz < ALT_FREEZE_VZ_MPS) no new horizontal epoch
# except a step-aside (R2): the last goal is re-sent instead.
HOLD_Z_FLOOR_M = 2.75
ALT_FREEZE_Z_M, ALT_FREEZE_VZ_MPS = 2.5, -0.8
MAX_GOAL_FROM_DRONE_M = 40.0
# Throttle: a new epoch when the goal moved >= 1 m, or after 1 s if it moved >= 0.25 m;
# otherwise a same-epoch sample bump every 1 s (no replan). Never faster than 5 Hz.
EPOCH_MOVE_M = 1.0
HEARTBEAT_S = 1.0
HEARTBEAT_MOVE_M = 0.25
MIN_PUBLISH_PERIOD_S = 0.2
# Staleness (track replay: 2-4 s without a detection already gives 1.9-3.3 m car error).
STALE_SILENT_S = 2.0
# Hysteresis (flight D: right after acquisition the track's sigma sits near 2 m, and a single
# threshold toggled start/hold 7 times in seconds): start only below START_SIGMA_XY_M, hold only
# above STALE_SIGMA_XY_M, and no restart within RESTART_AFTER_HOLD_S of a hold.
START_SIGMA_XY_M = 1.5
STALE_SIGMA_XY_M = 3.0
RESTART_AFTER_HOLD_S = 1.0
HOST_SILENCE_S = 1.0
# NavigationHealth mission_ready (stage 5) needs the CURRENT execution horizon acknowledged by
# fresh applied-control feedback (navigation_health_supervisor.cpp:68-76,
# production_mppi_node_health.cpp:40-46): every replan drops it to stage 4 until the offboard
# node acknowledges the new horizon, so it flaps several times a second in normal flight.
# Readiness gates only the START of following: ready = mission_ready seen within READY_WINDOW_S,
# stage >= 3 (certified route) now, not terminal. Readiness never causes a hold.
READY_WINDOW_S = 2.0
PREDICT_MAX_S = 1.0
# S12-5 STEP 3: --box e7 widens the goal clamp box for the E7 course (reports/s11_design.md section 7; decision A1 (6)).
BOX_E7 = ((-19.0, 101.0), (33.0, 142.0))
P0R_RENEW_M = 5.0  # = dynamic_objective_replan_distance_m, the distance at which the planner would replan itself


def clamp(v, lo, hi):
    return min(hi, max(lo, v))


class Relay(Node):
    def __init__(self, mode: str, log_dir: str):
        super().__init__("vla_follow_relay", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.mode = mode
        os.makedirs(log_dir, exist_ok=True)
        self.log = open(os.path.join(log_dir, f"relay_{mode}.jsonl"), "a", buffering=1)
        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        ack_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=32,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        be = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                        reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(NavigationObjective, "/drone_city_nav/navigation_objective", latched) \
            if mode == "live" else None
        self.create_subscription(NavigationHealth, "/drone_city_nav/mppi/navigation_health", self.on_health, latched)
        self.create_subscription(MissionWaypointAcknowledgement, "/drone_city_nav/mission_waypoint_acknowledgement",
                                 self.on_ack, ack_qos)
        self.create_subscription(NavigationObjective, "/drone_city_nav/navigation_objective", self.on_objective, latched)
        self.create_subscription(VehicleNavigationState, "/drone_city_nav/vehicle_state", self.on_state, be)
        self.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude", self.on_att, be)

        self.est_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.est_sock.bind(("127.0.0.1", EST_PORT))
        self.est_sock.setblocking(False)
        self.pose_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.health_epoch = None
        self.health_ready = False
        self.health_stage = 0
        self.health_terminal = False
        self.last_ready_wall = None
        self.n_health = 0
        self.ack_epoch = 0
        self.seen_epoch = 0
        self.mine = set()
        self.foreign = 0
        self.att = None
        self.att_rx = None
        self.drone = None
        self.drone_ready = False
        self.est = None
        self.est_rx_wall = None
        self.ctrl = "IDLE"  # IDLE | FOLLOW | HOLD | STOOD_DOWN
        self.epoch = 0
        self.seq = 0
        self.last_goal = None
        self.last_epoch_wall = -1e9
        self.last_pub_wall = -1e9
        self.last_hold_wall = -1e9
        self.mission_completed_wall = None
        self.drone_v = (0.0, 0.0, 0.0)
        self.script = None
        self.policy = None  # follow policy v2 (vla_follow_policy.py) when --policy v2; None = original logic
        self.min_step_m = 0.0  # policy v2 rule (a): no new epoch for a goal closer than this to the drone
        self.policy_rule = None
        self.policy_log_wall = -1e9
        self.drone_yaw = 0.0
        self.n_est = 0
        self.pursuit = None  # S12-5: vla_follow_policy.PursuitP0 with --pursuit p0; None = no line of it runs
        self.p0_guard = "4"
        self.p0_active = False
        self.p0_log_wall = -1e9
        self.p0_mode = "off"
        self.p0_epoch_goal = None
        self.ladder = None  # S12-5: vla_follow_policy.FailureLadder with --ladder; None = no line of it runs
        self.idlad = None  # S12-17 W13: vla_follow_policy.IdentityLadder with --idlad on; None = no line of it runs
        self.idlad_unconfirmed = False
        self.ladder_sock = None
        # steady-clock timer: the control tick must not stop when /clock stalls
        self.create_timer(0.02, self.tick, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.write("start", mode=mode, pid=os.getpid())

    # ------------------------------------------------------------------ io
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def write(self, kind, **kw):
        self.log.write(json.dumps({"k": kind, "sim": round(self.now_s(), 3), "wall": round(time.time(), 3), **kw}) + "\n")

    def on_health(self, m):
        epoch_changed = self.health_epoch is None or m.mission_epoch != self.health_epoch
        first = epoch_changed or (m.mission_ready != self.health_ready and self.n_health < 50)
        self.health_epoch = int(m.mission_epoch)
        self.health_ready = bool(m.mission_ready)
        self.health_stage = int(m.stage)
        self.health_terminal = bool(m.terminal)
        if m.mission_ready:
            self.last_ready_wall = time.monotonic()
        self.n_health += 1
        if first:  # readiness flaps several times a second: epoch changes always, flaps only the first 50
            self.write("health", epoch=self.health_epoch, stage=int(m.stage), ready=self.health_ready,
                       terminal=bool(m.terminal), failure=int(m.failure_reason))

    def on_ack(self, m):
        self.ack_epoch = max(self.ack_epoch, int(m.mission_epoch))
        if m.mission_completed:
            self.mission_completed_wall = time.monotonic()
        self.write("ack", epoch=int(m.mission_epoch), completed=int(m.completed_waypoint_index),
                   count=int(m.completed_waypoint_count), of=int(m.waypoint_count),
                   mission_completed=bool(m.mission_completed),
                   goal=[m.completed_goal.x, m.completed_goal.y, m.completed_goal.z])

    def on_objective(self, m):
        key = (int(m.mission_epoch), int(m.sample_sequence))
        self.seen_epoch = max(self.seen_epoch, key[0])
        if key in self.mine:
            return
        self.foreign += 1
        self.write("foreign_objective", epoch=key[0], seq=key[1],
                   pos=[m.position.x, m.position.y, m.position.z], policy=int(m.terminal_policy))
        if self.mode == "live" and self.ctrl != "STOOD_DOWN":
            self.ctrl = "STOOD_DOWN"
            self.write("stand_down", reason="foreign_objective")

    def on_att(self, m):
        self.att = m
        self.att_rx = self.now_s()

    def on_state(self, m):
        t = m.stamp.sec + m.stamp.nanosec * 1e-9
        self.drone_state_t = t  # S12-16 p1v: the drone speed's age
        self.drone_speed_valid = bool(m.velocity_valid)
        self.drone = (m.position.x, m.position.y, m.position.z)
        self.drone_v = (m.velocity.x, m.velocity.y, m.velocity.z)
        self.drone_ready = bool(m.navigation_ready and m.position_valid)
        self.drone_yaw = float(m.heading_rad)
        msg = {"k": "pose", "t": t, "p": [m.position.x, m.position.y, m.position.z],
               "v": [m.velocity.x, m.velocity.y, m.velocity.z], "yaw": m.heading_rad,
               "valid": bool(m.position_valid and m.heading_valid), "rx": self.now_s()}
        if self.att is not None:
            msg["q_ned_frd"] = [float(x) for x in self.att.q]
            msg["att_ts_us"] = int(self.att.timestamp_sample)
            msg["att_rx"] = self.att_rx
        try:
            self.pose_sock.sendto(json.dumps(msg).encode(), ("127.0.0.1", POSE_PORT))
        except OSError:
            pass

    # ------------------------------------------------------------------ control
    def next_epoch(self):
        return max(self.health_epoch or 0, self.ack_epoch, self.seen_epoch, self.epoch) + 1

    def send(self, goal, hold: bool, reason: str, new_epoch: bool, continuous: bool = False, target=None):
        wall = time.monotonic()
        track_id = int(getattr(self, "track_id", 0))
        if (continuous and not hold and not new_epoch
                and track_id != getattr(self, "epoch_track_id", track_id)):
            # S12-8 Y2a-3 (K31): a target_id change always opens a new epoch; the planner's follow-up is defined
            # within one epoch and one target only. (tick() also ends the pursuit when the track identity changes,
            # so this is the backstop.)
            new_epoch = True
            reason = "p0_enter"
            self.write("pursuit_target_changed", epoch_track_id=getattr(self, "epoch_track_id", None),
                       track_id=track_id)
        if new_epoch:
            self.epoch = self.next_epoch()
            self.seq = 1
            self.last_epoch_wall = wall
            self.p0_active = reason == "p0_enter"
            self.epoch_track_id = track_id
        else:
            self.seq += 1
        m = NavigationObjective()
        m.stamp = self.get_clock().now().to_msg()
        m.mission_epoch = self.epoch
        m.sample_sequence = self.seq
        m.position.x, m.position.y, m.position.z = goal
        m.objective_type = NavigationObjective.OBJECTIVE_TYPE_POSITION
        m.terminal_policy = (NavigationObjective.TERMINAL_POLICY_IMMEDIATE_HOLD if hold
                             else NavigationObjective.TERMINAL_POLICY_POSITION_HOLD)
        # S12-7 X3 (P1, K31): a continuous sample names the relay's track identity; every other objective is terminal.
        if hasattr(m, "continuous_tracking"):
            m.continuous_tracking = bool(continuous) and not hold
            m.target_id = int(getattr(self, "track_id", 0)) if continuous and not hold else 0
        elif continuous:
            continuous = False  # an install without the K31 fields: terminal objectives only
        # S12-16 p1v (K31 amendment): the target's state rides only on a continuous p1v sample.
        target = target if (continuous and not hold and hasattr(m, "target_state_valid")) else None
        if target is not None:
            m.target_state_valid = True
            m.target_position.x, m.target_position.y, m.target_position.z = (float(c) for c in target[0])
            m.target_velocity.x, m.target_velocity.y, m.target_velocity.z = float(target[1][0]), float(target[1][1]), 0.0
        if self.idlad_unconfirmed:  # S12-17 W13: every objective of an UNCONFIRMED follow is flagged
            reason = "unconfirmed_" + reason
        if self.idlad is not None and self.drone is not None:
            self.idlad.set_home(self.drone[:2])  # the start point: the drone at the relay's first objective
        self.mine.add((self.epoch, self.seq))
        if self.pub is not None:
            self.pub.publish(m)
        self.last_pub_wall = wall
        self.last_goal = goal
        self.write("objective", published=self.pub is not None, epoch=self.epoch, seq=self.seq,
                   goal=[round(g, 3) for g in goal], hold=hold, reason=reason, continuous=bool(continuous),
                   target_id=int(getattr(m, "target_id", 0)),
                   **({"target_state": [[round(c, 3) for c in target[0]], [round(c, 3) for c in target[1][:2]]]}
                      if target is not None else {}),
                   planner_epoch=self.health_epoch, drone=[round(v, 3) for v in self.drone] if self.drone else None)

    def tick_idlad(self, e, wall, host_silent, dec):
        """S12-17 W13: the identity ladder's decision in place of R4 (True = handled, nothing else this tick)."""
        lad = self.idlad
        lad.health_epoch, lad.health_stage = self.health_epoch, self.health_stage
        out = lad.step(e, self.now_s(), self.drone, following=self.last_goal is not None and self.ctrl != "STOOD_DOWN",
                       host_silent_s=host_silent, rule=dec["rule"])
        for ev in lad.events:
            k = ev.pop("k")
            self.write(k, **ev)
        lad.events.clear()
        if out is None or out["act"] == "follow":
            self.idlad_unconfirmed = out is not None and bool(out.get("unconfirmed"))
            return False
        self.idlad_unconfirmed = False
        if self.p0_active:
            self.p0_active = False
            self.write("pursuit_end", rule="IDLAD", act=out["act"], why=lad.state)
        if out["act"] == "stop":
            return True
        hold = out["act"] == "hold"
        if out["new_epoch"] and not hold:
            # S12-18 W19a: never a goal the clamp would move, never one beyond the 40 m limit: a hold at the drone instead
            g_ok, why_bad = lad.goal_guard(out["goal_xy"], self.drone[:2], (X_LIM, Y_LIM), MAX_GOAL_FROM_DRONE_M)
            if g_ok is None:
                self.write("IDENTITY_SEARCH", goal=[round(c, 3) for c in out["goal_xy"]], why=why_bad, state=lad.state,
                           sim=round(self.now_s(), 2))
                out = dict(out, act="hold", goal_xy=(self.drone[0], self.drone[1]))
                hold = True
        if out["new_epoch"]:
            z = self.hold_z() if hold else out.get("z", clamp(STANDOFF_Z_M, *Z_LIM))
            goal = (clamp(out["goal_xy"][0], *X_LIM), clamp(out["goal_xy"][1], *Y_LIM), z)
            self.send(goal, hold=hold, reason=out["why"], new_epoch=True)
            lad.note_sent(self.epoch, self.now_s())
            if out["why"] == "idlad_search":
                self.write("IDENTITY_SEARCH", goal=[round(c, 3) for c in goal], hold=hold, region=lad.region(self.now_s()),
                           epoch=self.epoch, sim=round(self.now_s(), 2))
            else:
                self.write("idlad_epoch", goal=[round(c, 3) for c in goal], hold=hold, state=lad.state, epoch=self.epoch,
                           why=out["why"], sim=round(self.now_s(), 2))
            self.ctrl = "HOLD" if hold else "FOLLOW"
            if hold:
                self.last_hold_wall = wall
        elif self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
            self.send(self.last_goal, hold=hold, reason="heartbeat_" + out["why"], new_epoch=False)
        return True

    def p1v_fresh(self, e):
        """S12-16 p1v: the estimate is TRACKING and its last measurement <= P1V_STATE_MAX_AGE_S old."""
        return e.get("state") == "TRACKING" and self.now_s() - e["t"] <= self.pursuit.P1V_STATE_MAX_AGE_S

    def p1v_target(self, e, p):
        """S12-16 p1v: the target state (position p_hat now, filter velocity) or None when not fresh."""
        if not self.p1v_fresh(e):
            return None
        z = e["x"][2] if len(e["x"]) > 2 else 0.0
        return ((p["tgt_now"][0], p["tgt_now"][1], z), (e["v"][0], e["v"][1]))

    def hold_z(self):
        """G1: hold altitude = the drone's own, never below HOLD_Z_FLOOR_M."""
        return max(clamp(self.drone[2], *Z_LIM), HOLD_Z_FLOOR_M)

    def alt_freeze(self):
        """G2: the drone is low or sinking fast (own state, planner frame)."""
        low = self.drone is not None and self.drone[2] < ALT_FREEZE_Z_M
        sink = bool(self.drone_v) and len(self.drone_v) > 2 and self.drone_v[2] < ALT_FREEZE_VZ_MPS
        on = low or sink
        if on != getattr(self, "alt_freeze_on", False):
            self.alt_freeze_on = on
            self.write("alt_freeze", on=on, z=round(self.drone[2], 3) if self.drone else None,
                       vz=round(self.drone_v[2], 3) if self.drone_v and len(self.drone_v) > 2 else None)
        return on

    def standoff(self, tgt):
        dx, dy = self.drone[0] - tgt[0], self.drone[1] - tgt[1]
        n = math.hypot(dx, dy)
        if n < 0.5:
            vx, vy = self.est["v"][0], self.est["v"][1]
            nv = math.hypot(vx, vy)
            dx, dy, n = (-vx, -vy, nv) if nv > 0.2 else (1.0, 0.0, 1.0)
        gx = clamp(tgt[0] + STANDOFF_M * dx / n, *X_LIM)
        gy = clamp(tgt[1] + STANDOFF_M * dy / n, *Y_LIM)
        gz = clamp(STANDOFF_Z_M, *Z_LIM)
        return gx, gy, gz

    def tick(self):
        while True:
            try:
                data, _ = self.est_sock.recvfrom(65536)
            except BlockingIOError:
                break
            try:
                e = json.loads(data)
            except ValueError:
                continue
            if e.get("k") == "est":
                if e.get("state") == "LOST":
                    self.track_lost_seen = True
                elif getattr(self, "track_lost_seen", True):
                    self.track_lost_seen = False
                    self.track_id = getattr(self, "track_id", 0) + 1  # K31 target_id: the relay's track identity
                    if getattr(self, "p0_active", False) and getattr(self, "p0_mode", "off") in ("p1", "p1v"):
                        # S12-8 Y2a-3: a new track identity ends the pursuit; the next pursuit decision re-enters
                        # through the sequenced entry (a new epoch), never as a same-epoch sample of another target.
                        self.p0_active = False
                        self.write("pursuit_end", rule="track_identity", act="end", why=f"track_id_{self.track_id}")
                self.est, self.est_rx_wall = e, time.monotonic()
                self.n_est += 1
        while self.ladder_sock is not None:
            try:
                data, _ = self.ladder_sock.recvfrom(65536)
            except BlockingIOError:
                break
            try:
                c = json.loads(data)
            except ValueError:
                continue
            if c.get("k") == "ladder_final":
                self.ladder.final_from_watchdog()
                self.write("ladder", row=c.get("row"), act="final_from_watchdog", why=c.get("why"))
            elif c.get("k") == "ladder_event":
                self.write("ladder", row=c.get("row"), act="watchdog_event", why=c.get("why"))
        if self.ctrl == "STOOD_DOWN" or self.drone is None:
            return
        wall = time.monotonic()
        if self.script is not None:
            self.script.tick(wall)
            return
        ready = (self.drone_ready and not self.health_terminal and self.health_stage >= 3)
        host_silent = (wall - self.est_rx_wall) if self.est_rx_wall else math.inf
        e = self.est
        want, why = None, ""
        if e is None:
            return
        if self.policy is not None:
            self.tick_policy(e, wall, ready, host_silent)
            return
        if host_silent > HOST_SILENCE_S:
            want, why = "HOLD", f"host_silent_{host_silent:.2f}s"
        elif e["state"] in ("TRACKING", "COASTING") and e["silent_s"] <= STALE_SILENT_S and e["sig_xy"] <= STALE_SIGMA_XY_M:
            if self.ctrl == "FOLLOW":
                want = "FOLLOW"
            elif (e["state"] == "TRACKING" and e["sig_xy"] <= START_SIGMA_XY_M
                  and wall - self.last_hold_wall >= RESTART_AFTER_HOLD_S):
                want = "FOLLOW"
        else:
            want, why = "HOLD", f"stale_{e['state']}_silent{e['silent_s']:.1f}_sig{e['sig_xy']:.1f}"
        if want == "HOLD":
            if self.ctrl == "FOLLOW":  # never command before the relay has taken control
                z = self.hold_z()
                self.send((self.drone[0], self.drone[1], z), hold=True, reason=why, new_epoch=True)
                self.ctrl = "HOLD"
                self.last_hold_wall = wall
            return
        if want != "FOLLOW":
            return
        if self.ctrl != "FOLLOW" and not ready:  # readiness gates only the start
            return
        dt = clamp(self.now_s() - e["t"], 0.0, PREDICT_MAX_S)
        tgt = (e["x"][0] + e["v"][0] * dt, e["x"][1] + e["v"][1] * dt)
        goal = self.standoff(tgt)
        sep = math.hypot(goal[0] - tgt[0], goal[1] - tgt[1])
        far = math.dist(goal, self.drone)
        if sep < MIN_TARGET_SEPARATION_M or far > MAX_GOAL_FROM_DRONE_M:
            if self.ctrl == "FOLLOW":
                self.send((self.drone[0], self.drone[1], self.hold_z()), hold=True,
                          reason=f"unsafe_goal_sep{sep:.1f}_far{far:.1f}", new_epoch=True)
                self.ctrl = "HOLD"
                self.last_hold_wall = wall
            return
        if wall - self.last_pub_wall < MIN_PUBLISH_PERIOD_S:
            return
        if self.ctrl != "FOLLOW":
            self.send(goal, hold=False, reason="start", new_epoch=True)
            self.ctrl = "FOLLOW"
            return
        moved = math.dist(goal, self.last_goal)
        since_epoch = wall - self.last_epoch_wall
        if moved >= EPOCH_MOVE_M:
            self.send(goal, False, f"moved_{moved:.2f}", True)
        elif since_epoch >= HEARTBEAT_S and moved >= HEARTBEAT_MOVE_M:
            self.send(goal, False, f"heartbeat_moved_{moved:.2f}", True)
        elif wall - self.last_pub_wall >= HEARTBEAT_S:
            self.send(self.last_goal, False, "heartbeat_same", False)

    # ------------------------------------------------------------------ follow policy v2
    def tick_policy(self, e, wall, ready, host_silent):
        """Follow policy v2 (R1-R4, lead). Unchanged from the original logic: hold on host silence
        and on a LOST track, start conditions, clamps, separation / range guard, epoch throttle."""
        # S12-7 X1c (row 5): while the tracker declares its candidates ambiguous (est "amb", only with ROW5=1 on the
        # host), the relay holds the LAST goal: no new goal, no policy decision; the same-epoch heartbeat keeps it.
        # Host silence still holds as before (the policy's own rule).
        amb = bool(e.get("amb")) and host_silent <= HOST_SILENCE_S
        if amb != getattr(self, "amb_hold", False):
            self.amb_hold = amb
            self.write("amb_hold", on=amb, state=e["state"], silent_s=e["silent_s"], ctrl=self.ctrl,
                       drone=[round(v, 3) for v in self.drone], last_goal=[round(v, 3) for v in self.last_goal] if self.last_goal else None)
        if amb:
            if self.ctrl == "FOLLOW" and self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
                self.send(self.last_goal, False, "heartbeat_same_amb", False)
            return
        if self.ladder is not None and self.tick_ladder(e, wall, host_silent):
            return
        dec = self.policy.decide(wall, self.now_s(), e, host_silent, self.drone, self.drone_v, self.drone_yaw)
        vs = self.policy.verdict_summary() if hasattr(self.policy, "verdict_summary") else None
        if vs is not None and vs != getattr(self, "last_verdict", None):
            self.last_verdict = vs
            self.write("verdict", verdict=vs, state=e["state"], est_v=[round(v, 3) for v in e["v"][:2]])
        flip = {dec["rule"], self.policy_rule} == {"R1", "follow"}  # the 5.0 m boundary chatters
        if dec["rule"] != self.policy_rule and not (flip and wall - self.policy_log_wall < 1.0):
            self.policy_rule = dec["rule"]
            self.policy_log_wall = wall
            self.write("policy", rule=dec["rule"], act=dec["act"], why=dec["why"], mode=self.policy.mode,
                       state=e["state"], silent_s=e["silent_s"], drone=[round(v, 3) for v in self.drone],
                       yaw=round(self.drone_yaw, 3), est=[round(v, 3) for v in e["x"][:2]],
                       est_v=[round(v, 3) for v in e["v"][:2]], goal=[round(v, 3) for v in dec.get("goal_xy", ())])
        if self.idlad is not None and self.tick_idlad(e, wall, host_silent, dec):  # S12-17 W13: the identity ladder
            return
        if dec["act"] == "hold":
            if self.ctrl == "FOLLOW":
                self.send((self.drone[0], self.drone[1], self.hold_z()), hold=True,
                          reason=dec["why"], new_epoch=True)
                self.ctrl = "HOLD"
                self.last_hold_wall = wall
            return
        tgt = self.policy.predicted(e, self.now_s())
        if (self.p0_mode == "p1v" and self.pursuit is not None and self.ctrl == "FOLLOW" and dec["rule"] == "follow"
                and e.get("cls", "car") == "car"
                and ((dec["act"] == "goal" and dec.get("moving")) or (self.p0_active and self.p1v_fresh(e)))):
            # S12-16 p1v: entered as P1 is; once in pursuit it runs through the car's stop while the estimate is
            # TRACKING and fresh (FollowPolicy's follow rule still decides; R1-R4 and holds end it as for P1).
            now = self.now_s()
            fresh_speed = (getattr(self, "drone_speed_valid", False)
                           and now - getattr(self, "drone_state_t", -1e9) <= self.pursuit.P1V_DRONE_SPEED_MAX_AGE_S)
            p = self.pursuit.decide_p1v(e, now, self.drone, math.hypot(self.drone_v[0], self.drone_v[1]), fresh_speed,
                                        self.policy, getattr(self, "p1v_h", None))
            if p is not None:
                self.p1v_h = p["h"]
                self.tick_pursuit(p, e, wall, tgt)
                return
        if (self.pursuit is not None and self.p0_mode != "p1v" and self.ctrl == "FOLLOW" and dec["act"] == "goal"
                and dec["rule"] == "follow" and dec.get("moving") and e.get("cls", "car") == "car"):
            p = self.pursuit.decide(e, self.now_s(), self.drone, self.policy)
            if p is not None:
                self.tick_pursuit(p, e, wall, tgt)
                return
        if self.p0_active:
            self.p0_active = False
            self.write("pursuit_end", rule=dec["rule"], act=dec["act"], why=dec["why"])
        if self.ctrl != "FOLLOW":  # start / restart: the original conditions, or R4 after a hold
            original = e["state"] == "TRACKING" and e["sig_xy"] <= START_SIGMA_XY_M
            reacquire = self.ctrl == "HOLD" and dec["rule"] == "R4" and dec["act"] == "goal"
            if not ((original or reacquire) and wall - self.last_hold_wall >= RESTART_AFTER_HOLD_S and ready):
                return
        freeze = self.alt_freeze() and dec["rule"] not in ("R2", "R2/R3")  # G2
        if dec["act"] == "keep":
            if self.ctrl != "FOLLOW" and freeze:  # G2: no start epoch while low or sinking
                return
            if self.ctrl != "FOLLOW":  # (re)start inside the standoff: a goal 0.3 m toward the target
                n = math.hypot(tgt[0] - self.drone[0], tgt[1] - self.drone[1])
                g = (self.drone[0] + 0.3 * (tgt[0] - self.drone[0]) / max(n, 1e-6),
                     self.drone[1] + 0.3 * (tgt[1] - self.drone[1]) / max(n, 1e-6))
                goal = (clamp(g[0], *X_LIM), clamp(g[1], *Y_LIM), clamp(STANDOFF_Z_M, *Z_LIM))
                if self.min_step_m > 0.0 and (not self.drone_v or math.hypot(self.drone_v[0], self.drone_v[1]) < self.policy.MIN_STEP_REST_MPS):
                    # (a): a 0.3 m start goal is a short epoch for a drone at rest; stay as we are
                    return
                if wall - self.last_pub_wall >= MIN_PUBLISH_PERIOD_S:
                    self.send(goal, hold=False, reason="start_" + dec["why"], new_epoch=True)
                    self.ctrl = "FOLLOW"
            elif self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
                self.send(self.last_goal, False, "heartbeat_same_" + dec["rule"], False)
            return
        gx, gy = dec["goal_xy"]
        goal = (clamp(gx, *X_LIM), clamp(gy, *Y_LIM), clamp(STANDOFF_Z_M, *Z_LIM))
        sep = math.hypot(goal[0] - tgt[0], goal[1] - tgt[1])
        far = math.dist(goal, self.drone)
        if sep < MIN_TARGET_SEPARATION_M or far > MAX_GOAL_FROM_DRONE_M:
            if self.ctrl == "FOLLOW":
                self.send((self.drone[0], self.drone[1], self.hold_z()), hold=True,
                          reason=f"unsafe_goal_sep{sep:.1f}_far{far:.1f}", new_epoch=True)
                self.ctrl = "HOLD"
                self.last_hold_wall = wall
            return
        if wall - self.last_pub_wall < MIN_PUBLISH_PERIOD_S:
            return
        tag = dec["rule"].replace("/", "") + "_"
        if self.policy.min_step_blocks(dec["rule"], goal, self.drone, self.min_step_m,
                                       math.hypot(self.drone_v[0], self.drone_v[1]) if self.drone_v else 0.0,
                                       moving=dec.get("moving", False)):  # (a)
            if self.ctrl == "FOLLOW" and self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
                self.send(self.last_goal, False, "heartbeat_same_minstep_" + dec["rule"].replace("/", ""), False)
            return
        if freeze:  # G2: no new horizontal epoch while low or sinking (R2 exempt); re-send the last goal
            if self.ctrl == "FOLLOW" and self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
                self.send(self.last_goal, False, "heartbeat_same_altfreeze_" + dec["rule"].replace("/", ""), False)
            return
        if self.ctrl != "FOLLOW":
            self.send(goal, hold=False, reason="start", new_epoch=True)
            self.ctrl = "FOLLOW"
            return
        moved = math.dist(goal, self.last_goal)
        since_epoch = wall - self.last_epoch_wall
        if moved >= EPOCH_MOVE_M:
            self.send(goal, False, f"{tag}moved_{moved:.2f}", True)
        elif since_epoch >= HEARTBEAT_S and moved >= HEARTBEAT_MOVE_M:
            self.send(goal, False, f"{tag}heartbeat_moved_{moved:.2f}", True)
        elif wall - self.last_pub_wall >= HEARTBEAT_S:
            self.send(self.last_goal, False, "heartbeat_same", False)


    # ------------------------------------------------------------------ failure ladder (S12-5 STEP 4)
    def tick_ladder(self, e, wall, host_silent):
        """Rows 3 (i), 4 and 14 (FailureLadder) ahead of the policy; True when the ladder decided this tick. A FINAL
        relay publishes nothing more. Host silence stays the policy's hold (row 9 is the watchdog's)."""
        if self.ctrl == "FINAL":
            return True
        est_age = (self.now_s() - e["now"]) if e.get("now") is not None else 0.0
        changed, deg, why = self.ladder.degraded_step(e, wall, est_age)
        if changed:
            self.write("ladder", row=14, act="degraded_on" if deg else "degraded_off", why=why,
                       det_n2=e.get("det_n2"), inf_p95=e.get("inf_p95"), det_age=e.get("det_age"))
        if self.pursuit is not None:
            v = math.hypot(e["v"][0], e["v"][1])
            self.pursuit.V_CAP = self.ladder.DEG_CAP_MPS if deg else self.p0_cap
            self.pursuit.extra_gap_m = max(0.0, v - self.ladder.DEG_CAP_MPS) * 1.0 if deg else 0.0
        if host_silent > HOST_SILENCE_S or self.ctrl not in ("FOLLOW", "HOLD"):
            return False
        la = self.ladder.lost_step(e, wall, self.drone, self.drone_v)
        if la is None:
            return False
        if la["act"] == "reacquired":
            self.write("ladder", row=3, act="reacquired", why=la["why"], silent_s=e["silent_s"])
            return False
        if la["act"] == "final":
            self.send((self.drone[0], self.drone[1], self.hold_z()), hold=True, reason="target_lost_final", new_epoch=True)
            self.write("target_lost_final", row=la["row"], why=la["why"], drone=[round(v, 3) for v in self.drone],
                       est=[round(v, 3) for v in e["x"][:2]], silent_s=e["silent_s"])
            self.ctrl = "FINAL"
            return True
        if la["act"] == "goal":
            g = la["goal_xy"]
            goal = (clamp(g[0], *X_LIM), clamp(g[1], *Y_LIM), clamp(STANDOFF_Z_M, *Z_LIM))
            if math.dist(goal, self.drone) <= MAX_GOAL_FROM_DRONE_M and wall - self.last_pub_wall >= MIN_PUBLISH_PERIOD_S:
                self.send(goal, False, "ladder_" + la["why"], True)
                self.write("ladder", row=la["row"], act="search_goal", why=la["why"], goal=[round(c, 3) for c in goal],
                           silent_s=e["silent_s"])
                self.ctrl = "FOLLOW"
            return True
        if self.ctrl == "FOLLOW" and self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
            self.send(self.last_goal, False, "heartbeat_same_ladder", False)
        return True

    # ------------------------------------------------------------------ P0 pursuit (S12-5 STEP 3)
    def tick_pursuit(self, p, e, wall, tgt):
        """A FOLLOW decision on a moving car, while following: the P0 goal as a same-epoch sample (a new epoch only
        on entering pursuit). G2, the 4 m guard (or its re-base, --p0-guard rebase), the range guard, the throttle
        and holds as in tick_policy."""
        if wall - self.p0_log_wall >= 0.5:
            self.p0_log_wall = wall
            self.write("pursuit", act=p["act"], G=round(p["G"], 2), d=round(p["d"], 2), v_hat=round(p["v_hat"], 2),
                       v_cmd=round(p["v_cmd"], 2), term=p["term"], ahead=round(p["ahead"], 2),
                       goal=[round(c, 3) for c in p["goal_xy"]] if p["goal_xy"] else None,
                       drone=[round(v, 3) for v in self.drone], est=[round(v, 3) for v in e["x"][:2]])
        if self.p0_mode == "p1v" and self.p0_active:
            # S12-16 p1v: as P1, every decision a continuous sample at <= 5 Hz, carrying the target's state (the
            # estimate p_hat now and its filter velocity) only while the estimate is TRACKING and <= 0.5 s old.
            if wall - self.last_pub_wall < MIN_PUBLISH_PERIOD_S:
                return
            ts = self.p1v_target(e, p)
            if self.alt_freeze() or p["act"] == "keep":
                self.send(self.last_goal, False, "p1v_sample_keep", False, continuous=True, target=ts)
                return
            goal = (clamp(p["goal_xy"][0], *X_LIM), clamp(p["goal_xy"][1], *Y_LIM), clamp(STANDOFF_Z_M, *Z_LIM))
            sep = math.hypot(goal[0] - tgt[0], goal[1] - tgt[1])
            if sep < MIN_TARGET_SEPARATION_M or math.dist(goal, self.drone) > MAX_GOAL_FROM_DRONE_M:
                self.send((self.drone[0], self.drone[1], self.hold_z()), hold=True,
                          reason=f"unsafe_goal_p1v_sep{sep:.1f}", new_epoch=True)
                self.ctrl = "HOLD"
                self.last_hold_wall = wall
                return
            self.send(goal, False, "p1v_sample", False, continuous=True, target=ts)
            return
        if self.p0_mode == "p1" and self.p0_active:
            # S12-7 X3 (P1): every pursuit decision goes out as a CONTINUOUS same-epoch sample at <= 5 Hz, a kept goal
            # included (the planner turns a continuous objective without a sample for 1.0 s into a stop).
            if wall - self.last_pub_wall < MIN_PUBLISH_PERIOD_S:
                return
            if self.alt_freeze() or p["act"] == "keep":
                self.send(self.last_goal, False, "p1_sample_keep", False, continuous=True)
                return
            goal = (clamp(p["goal_xy"][0], *X_LIM), clamp(p["goal_xy"][1], *Y_LIM), clamp(STANDOFF_Z_M, *Z_LIM))
            sep = math.hypot(goal[0] - tgt[0], goal[1] - tgt[1])
            if sep < MIN_TARGET_SEPARATION_M or math.dist(goal, self.drone) > MAX_GOAL_FROM_DRONE_M:
                self.send((self.drone[0], self.drone[1], self.hold_z()), hold=True,
                          reason=f"unsafe_goal_p1_sep{sep:.1f}", new_epoch=True)
                self.ctrl = "HOLD"
                self.last_hold_wall = wall
                return
            self.send(goal, False, f"p1_sample_{p['term']}", False, continuous=True)
            return
        if self.alt_freeze() or p["act"] == "keep":  # G2, or the drone inside the gap: keep the last goal
            if self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
                self.send(self.last_goal, False, "heartbeat_same_p0_" + ("altfreeze" if p["act"] == "goal" else "inside_gap"),
                          False)
            return
        goal = (clamp(p["goal_xy"][0], *X_LIM), clamp(p["goal_xy"][1], *Y_LIM), clamp(STANDOFF_Z_M, *Z_LIM))
        sep = math.hypot(goal[0] - tgt[0], goal[1] - tgt[1])
        far = math.dist(goal, self.drone)
        if self.p0_guard == "rebase":  # s11_design E5: the goal against the target predicted at the goal's own time
            sep_g = math.hypot(goal[0] - p["tgt_tau"][0], goal[1] - p["tgt_tau"][1])
            unsafe = sep_g < max(MIN_TARGET_SEPARATION_M, p["G"] - 1.0)
        else:
            sep_g, unsafe = sep, sep < MIN_TARGET_SEPARATION_M
        if unsafe or far > MAX_GOAL_FROM_DRONE_M:
            self.send((self.drone[0], self.drone[1], self.hold_z()), hold=True,
                      reason=f"unsafe_goal_p0_sep{sep_g:.1f}_far{far:.1f}", new_epoch=True)
            self.ctrl = "HOLD"
            self.last_hold_wall = wall
            return
        if wall - self.last_pub_wall < MIN_PUBLISH_PERIOD_S:
            return
        if not self.p0_active:
            # S12-7 X2a: pursuit begins only once its goal lies far enough ahead (PursuitP0.entry_allowed); until then
            # the last goal is kept and the car opens the gap.
            if not self.pursuit.entry_allowed(p):
                if wall - getattr(self, "p0_wait_log_wall", -1e9) >= 1.0:
                    self.p0_wait_log_wall = wall
                    self.write("pursuit_wait", ahead=round(p["ahead"], 2), v_cmd=round(p["v_cmd"], 2), G=round(p["G"], 2),
                               d=round(p["d"], 2), need=round(max(self.pursuit.ENTER_MIN_AHEAD_M,
                                                                  self.pursuit.endpoint_distance(p["v_cmd"])), 2))
                if self.last_goal is not None and wall - self.last_pub_wall >= HEARTBEAT_S:
                    self.send(self.last_goal, False, "heartbeat_same_p0_wait", False)
                return
            self.send(goal, False, "p0_enter", True, continuous=self.p0_mode in ("p1", "p1v"),
                      target=self.p1v_target(e, p) if self.p0_mode == "p1v" else None)
            self.p0_epoch_goal = goal
            self.write("pursuit_start", mode=self.p0_mode, G=round(p["G"], 2), d=round(p["d"], 2), v_hat=round(p["v_hat"], 2),
                       ahead=round(p["ahead"], 2), goal_from_drone=round(math.dist(goal[:2], self.drone[:2]), 2))
            return
        moved = math.dist(goal, self.last_goal)
        # P0r (S12-5 own fix after s12_p0_r3_1): the planner keeps the incumbent route on a same-epoch goal change
        # (STATIC_ROUTE_SEARCH_OUTCOME failed_latched, activation_status=equivalent_active_segment_retained), so its
        # route end never left the epoch's first goal. A new epoch once the goal is P0R_RENEW_M from that goal.
        if self.p0_mode == "p0r" and math.dist(goal, self.p0_epoch_goal) >= P0R_RENEW_M:
            speed = math.hypot(self.drone_v[0], self.drone_v[1]) if self.drone_v else 0.0
            if self.pursuit.new_epoch_allowed(goal, self.drone, speed):  # S12-7 X2a (2)
                self.send(goal, False, "p0_enter", True)
                self.p0_epoch_goal = goal
                return
            self.write("pursuit_epoch_withheld", goal_from_drone=round(math.dist(goal[:2], self.drone[:2]), 2),
                       speed=round(speed, 2))
        if moved >= HEARTBEAT_MOVE_M:
            self.send(goal, False, f"p0_sample_{p['term']}", False)
        elif wall - self.last_pub_wall >= HEARTBEAT_S:
            self.send(self.last_goal, False, "heartbeat_same_p0", False)


class S2Script:
    """S2 (user decision 2026-11-10): scripted, harmless goals in an open area after the mission
    has ended; detector and tracker run as load and as the host heartbeat. Steps:
      d   first new epoch after the mission ended (accepted?), goal A, 10 s
      f1  alternate B/A, a new epoch every 1.0 s, 60 s
      a   goal A in a new epoch, 5 s, then the SAME goal re-sent in the SAME epoch (seq+1) 5x at 1 Hz
      f4  alternate B/A, a new epoch every 0.22 s (~4.5 Hz), 60 s
      b   goal RUN (~14 m away); when speed >= 2 m/s (or 6 s) one IMMEDIATE_HOLD at the current
          position; 20 s
      c   alternate at 1 Hz again; the launcher kills the host tracker 10 s in; host silence > 1 s
          must give one IMMEDIATE_HOLD; the script then ends (20 s cap)
    Goals are clamped like follow goals; altitude = the drone's altitude when the script starts."""

    def __init__(self, relay, a, b, run):
        self.r, self.A, self.B, self.RUN = relay, a, b, run
        self.step, self.t0, self.k, self.z, self.done = "wait_mission_end", None, 0, None, False
        self.flip = False

    def goal(self, xy):
        return (clamp(xy[0], *X_LIM), clamp(xy[1], *Y_LIM), clamp(self.z, *Z_LIM))

    def enter(self, step, wall):
        self.step, self.t0, self.k = step, wall, 0
        self.r.write("s2_step", step=step, drone=[round(v, 3) for v in self.r.drone],
                     v=[round(v, 3) for v in self.r.drone_v], planner_epoch=self.r.health_epoch)

    def host_alive(self, wall):
        return self.r.est_rx_wall is not None and wall - self.r.est_rx_wall <= HOST_SILENCE_S

    def hold_here(self, reason):
        d = self.r.drone
        self.r.send((d[0], d[1], clamp(d[2], *Z_LIM)), hold=True, reason=reason, new_epoch=True)

    def tick(self, wall):
        r = self.r
        if self.done:
            return
        el = wall - self.t0 if self.t0 is not None else 0.0
        if self.step == "wait_mission_end":
            if r.mission_completed_wall is not None and wall - r.mission_completed_wall >= 10.0 and self.host_alive(wall):
                self.z = r.drone[2]
                self.enter("d", wall)
                r.send(self.goal(self.A), False, "s2_d_first_after_mission_end", True)
            return
        # host heartbeat: any step after the first publish holds once on host silence
        if not self.host_alive(wall):
            silent = wall - r.est_rx_wall if r.est_rx_wall else -1
            self.hold_here(f"s2_host_silent_{silent:.2f}s")
            r.write("s2_end", reason="host_silent", silent_s=round(silent, 3), step=self.step)
            self.done = True
            return
        if self.step == "d" and el >= 10.0:
            self.enter("f1", wall)
        elif self.step in ("f1", "f4", "c"):
            period = 0.22 if self.step == "f4" else 1.0
            if el >= (self.k + 1) * period:
                self.k += 1
                self.flip = not self.flip
                r.send(self.goal(self.B if self.flip else self.A), False, f"s2_{self.step}_alt", True)
            if self.step == "f1" and el >= 60.0:
                self.enter("a", wall)
                r.send(self.goal(self.A), False, "s2_a_new_epoch", True)
            elif self.step == "f4" and el >= 60.0:
                self.enter("b", wall)
                r.send(self.goal(self.RUN), False, "s2_b_run", True)
            elif self.step == "c" and el >= 30.0:
                r.write("s2_end", reason="c_timeout_no_host_silence")
                self.done = True
        elif self.step == "a":
            if el >= 5.0 + self.k and self.k < 5:
                self.k += 1
                r.send(r.last_goal, False, "s2_a_same_epoch_resend", False)
            elif el >= 13.0:
                self.enter("f4", wall)
        elif self.step == "b":
            speed = math.hypot(r.drone_v[0], r.drone_v[1])
            if self.k == 0 and (speed >= 2.0 or el >= 6.0):
                self.k = 1
                r.write("s2_hold_at", drone=[round(v, 3) for v in r.drone], v=[round(v, 3) for v in r.drone_v], speed=round(speed, 3))
                self.hold_here("s2_b_immediate_hold")
            elif el >= 26.0:
                self.enter("c", wall)
                r.write("s2_c_ready")


class S3bScript:
    """S3b (user decision 2026-11-11): a scripted goal moving along a straight line, published
    through this relay's send() (epoch/sequence ownership, foreign-objective stand-down); no
    target and no host input (the host tracker runs unarmed, so estimate receipt cannot be a
    dead-man here: the launcher and the host monitor stop the flight instead). Steps:
      wait_mission_end  until 10 s after the mission-complete acknowledgement
      approach          goal = line start; settle there (within 1.0 m, < 0.3 m/s) for 5 s, cap 60 s
      lap_<v>           the goal runs start -> end -> start at v m/s, for v in SPEEDS, no pause
      return            goal = RETURN, held 20 s, then the script ends
    Publishing follows the live throttle: a new epoch when the goal moved >= EPOCH_MOVE_M, or after
    HEARTBEAT_S if it moved >= HEARTBEAT_MOVE_M; otherwise a same-epoch re-send every HEARTBEAT_S;
    never faster than MIN_PUBLISH_PERIOD_S."""

    SPEEDS = (0.8, 1.5, 2.5)

    def __init__(self, relay, start, end, ret, z):
        self.r, self.S, self.E, self.RET, self.z = relay, start, end, ret, z
        self.step, self.t0, self.done = "wait_mission_end", None, False
        self.settled_since = None
        self.leg_len = math.dist(start, end)
        self.last_goal_log = -1e9

    def goal(self, xy):
        return (clamp(xy[0], *X_LIM), clamp(xy[1], *Y_LIM), clamp(self.z, *Z_LIM))

    def enter(self, step, wall, **kw):
        self.step, self.t0 = step, wall
        self.r.write("s3b_step", step=step, drone=[round(v, 3) for v in self.r.drone],
                     v=[round(v, 3) for v in self.r.drone_v], planner_epoch=self.r.health_epoch, **kw)

    def publish(self, goal, wall, tag):
        r = self.r
        if r.last_goal is None:
            r.send(goal, False, f"s3b_{tag}_first", True)
            return
        if wall - r.last_pub_wall < MIN_PUBLISH_PERIOD_S:
            return
        moved = math.dist(goal, r.last_goal)
        if moved >= EPOCH_MOVE_M:
            r.send(goal, False, f"s3b_{tag}_moved_{moved:.2f}", True)
        elif wall - r.last_epoch_wall >= HEARTBEAT_S and moved >= HEARTBEAT_MOVE_M:
            r.send(goal, False, f"s3b_{tag}_heartbeat_moved_{moved:.2f}", True)
        elif wall - r.last_pub_wall >= HEARTBEAT_S:
            r.send(r.last_goal, False, f"s3b_{tag}_heartbeat_same", False)

    def lap_point(self, v, el):
        """Position on start -> end -> start after el seconds at v m/s; None when the lap is over."""
        s = v * el
        if s >= 2.0 * self.leg_len:
            return None
        f = s / self.leg_len if s <= self.leg_len else 2.0 - s / self.leg_len
        return (self.S[0] + f * (self.E[0] - self.S[0]), self.S[1] + f * (self.E[1] - self.S[1]))

    def tick(self, wall):
        r = self.r
        if self.done:
            return
        if self.step == "wait_mission_end":
            if r.mission_completed_wall is not None and wall - r.mission_completed_wall >= 10.0:
                self.enter("approach", wall, goal=list(self.goal(self.S)))
                self.publish(self.goal(self.S), wall, "approach")
            return
        el = wall - self.t0
        if self.step == "approach":
            self.publish(self.goal(self.S), wall, "approach")
            near = math.hypot(r.drone[0] - self.S[0], r.drone[1] - self.S[1]) <= 1.0
            slow = math.hypot(*r.drone_v) < 0.3
            if near and slow:
                self.settled_since = self.settled_since if self.settled_since is not None else wall
            else:
                self.settled_since = None
            if self.settled_since is not None and wall - self.settled_since >= 5.0:
                self.enter(f"lap_{self.SPEEDS[0]}", wall, speed=self.SPEEDS[0])
            elif el >= 60.0:
                r.write("s3b_end", reason="approach_not_settled_60s")
                self.enter("return", wall, goal=list(self.goal(self.RET)))
            return
        if self.step.startswith("lap_"):
            v = float(self.step[4:])
            xy = self.lap_point(v, el)
            if xy is None:
                i = self.SPEEDS.index(v)
                if i + 1 < len(self.SPEEDS):
                    self.enter(f"lap_{self.SPEEDS[i + 1]}", wall, speed=self.SPEEDS[i + 1])
                    xy = self.lap_point(self.SPEEDS[i + 1], 0.0)
                    v = self.SPEEDS[i + 1]
                else:
                    self.enter("return", wall, goal=list(self.goal(self.RET)))
                    self.publish(self.goal(self.RET), wall, "return")
                    return
            g = self.goal(xy)
            if wall - self.last_goal_log >= 0.1:
                self.last_goal_log = wall
                r.write("s3b_goal", step=self.step, goal=[round(c, 3) for c in g])
            self.publish(g, wall, self.step)
            return
        if self.step == "return":
            self.publish(self.goal(self.RET), wall, "return")
            if el >= 20.0:
                r.write("s3b_end", reason="done")
                self.done = True


class GazeTestScript(S3bScript):
    """Gaze test (user decision 2026-11-11): S3bScript with one lap at 1.5 m/s and one at 2.5 m/s,
    and ONE IMMEDIATE_HOLD at the drone's own position when the goal is mid-way on the eastbound
    (outbound) leg of the HOLD_SPEED lap; the goal clock is frozen for HOLD_S, then the lap resumes
    from where the goal stopped. Everything else (approach, throttle, return) is S3bScript's."""

    SPEEDS = (1.5, 2.5)
    HOLD_SPEED = 1.5
    HOLD_S = 10.0

    def __init__(self, relay, start, end, ret, z):
        super().__init__(relay, start, end, ret, z)
        self.hold_t0 = None
        self.hold_done = False
        self.paused = 0.0

    def tick(self, wall):
        if self.done or not self.step.startswith("lap_"):
            had = self.step
            super().tick(wall)
            if self.step != had and self.step.startswith("lap_"):
                self.paused = 0.0
            return
        rl = self.r
        v = float(self.step[4:])
        if self.hold_t0 is not None:  # holding: publish nothing, the goal clock stands
            if wall - self.hold_t0 < self.HOLD_S:
                return
            self.paused += wall - self.hold_t0
            self.hold_t0 = None
            rl.write("gaze_resume", drone=[round(c, 3) for c in rl.drone], v=[round(c, 3) for c in rl.drone_v])
        el = wall - self.t0 - self.paused
        if (not self.hold_done and v == self.HOLD_SPEED and v * el >= 0.5 * self.leg_len
                and v * el < self.leg_len):
            self.hold_done = True
            self.hold_t0 = wall
            d = rl.drone
            rl.write("gaze_hold", drone=[round(c, 3) for c in d], v=[round(c, 3) for c in rl.drone_v],
                     goal=[round(c, 3) for c in self.goal(self.lap_point(v, el))])
            rl.send((d[0], d[1], clamp(d[2], *Z_LIM)), hold=True, reason="gaze_immediate_hold", new_epoch=True)
            return
        xy = self.lap_point(v, el)
        if xy is None:
            i = self.SPEEDS.index(v)
            self.paused = 0.0
            if i + 1 < len(self.SPEEDS):
                self.enter(f"lap_{self.SPEEDS[i + 1]}", wall, speed=self.SPEEDS[i + 1])
                xy = self.lap_point(self.SPEEDS[i + 1], 0.0)
            else:
                self.enter("return", wall, goal=list(self.goal(self.RET)))
                self.publish(self.goal(self.RET), wall, "return")
                return
        g = self.goal(xy)
        if wall - self.last_goal_log >= 0.1:
            self.last_goal_log = wall
            rl.write("s3b_goal", step=self.step, goal=[round(c, 3) for c in g])
        self.publish(g, wall, self.step)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["shadow", "live"], required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--script", choices=["s2", "s3b", "gaze"], default=None)
    ap.add_argument("--s2-a", default="48.5,38.0")
    ap.add_argument("--s2-b", default="51.5,38.0")
    ap.add_argument("--s2-run", default="50.0,52.0")
    ap.add_argument("--s3b-start", default="30.0,40.0")
    ap.add_argument("--s3b-end", default="70.0,40.0")
    ap.add_argument("--s3b-return", default="50.0,40.0")
    ap.add_argument("--s3b-z", type=float, default=3.5)
    ap.add_argument("--policy", choices=["v1", "v2"], default="v1",
                    help="v1 = original live logic (default); v2 = vla_follow_policy.FollowPolicy (R1-R4)")
    ap.add_argument("--lead-s", type=float, default=0.0, help="v2 only: lead time of the standoff goal (dropped; keep 0)")
    ap.add_argument("--d1", action="store_true",
                    help="policy v2: enable D1 (side offset at a car's stop + dodge); open areas only, no map")
    ap.add_argument("--pursuit", choices=["off", "p0", "p0r", "p1", "p1v"], default="off",
                    help="v2 only: P0 pursuit (S12-5) for a moving car: same-epoch samples, gap 5 m + 1.0 s * v, governor")
    ap.add_argument("--p0-guard", choices=["4", "rebase"], default="4",
                    help="P0 only: the 4 m goal-to-target guard as today, or re-based on max(4 m, G - 1 m)")
    ap.add_argument("--box", choices=["default", "e7"], default="default",
                    help="the goal clamp box: today's (x 12..112, y -25..60) or the E7 course's (x -19..101, y 33..142)")
    ap.add_argument("--ladder", action="store_true",
                    help="v2 only: failure ladder rows 3 (i), 4, 14 in the relay + the host watchdog's final hold (S12-5)")
    ap.add_argument("--idlad", choices=("on", "off"), default="off",
                    help="v2 only: the identity ladder (S12-17 W13) in place of R4; the tracker needs IDLAD=1 for la / idv")
    ap.add_argument("--pursuit-seq", choices=("on", "off"), default="on",
                    help="P0r / P1: the S12-7 X2a goal sequencing (pursuit entry far enough ahead; no near new epoch while moving)")
    ap.add_argument("--r4-clip", action="store_true",
                    help="v2 only: R4 corner clip (S12-6 W4): after 2 s silent the prediction decays and stays within 6 m")
    ap.add_argument("--min-step-m", type=float, default=None,
                    help="v2 only: rule (a) minimum goal distance for a new epoch (default: the policy's MIN_STEP_M; 0 = off)")
    a = ap.parse_args()
    global X_LIM, Y_LIM
    if a.box == "e7":
        X_LIM, Y_LIM = BOX_E7
    rclpy.init()
    r = Relay(a.mode, a.log)
    if a.policy == "v2":
        import sys
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from vla_follow_policy import FollowPolicy
        r.policy = FollowPolicy(STANDOFF_M, a.lead_s)
        r.policy.bounds = (X_LIM[0], X_LIM[1], Y_LIM[0], Y_LIM[1])  # D1 side choice (the goal clamp box)
        r.policy.D1_ENABLED = bool(a.d1)
        r.policy.R4_CLIP = bool(a.r4_clip)
        r.min_step_m = FollowPolicy.MIN_STEP_M if a.min_step_m is None else a.min_step_m
        r.write("policy_config", version="v2", lead_s=a.lead_s, min_step_m=r.min_step_m, d1=bool(a.d1), r4_clip=bool(a.r4_clip),
                params={k: getattr(FollowPolicy, k) for k in dir(FollowPolicy) if k.isupper()})
        if a.pursuit in ("p0", "p0r", "p1", "p1v"):
            from vla_follow_policy import PursuitP0
            r.pursuit = PursuitP0(bounds=(X_LIM[0], X_LIM[1], Y_LIM[0], Y_LIM[1]))
            r.pursuit.SEQUENCING = a.pursuit_seq == "on"
            r.p0_cap = r.pursuit.V_CAP
            r.p0_guard = a.p0_guard
            r.p0_mode = a.pursuit
            r.write("pursuit_config", pursuit=a.pursuit, guard=a.p0_guard, box=[X_LIM, Y_LIM],
                    sequencing=r.pursuit.SEQUENCING, params={k: getattr(PursuitP0, k) for k in dir(PursuitP0) if k.isupper()})
    if a.script == "s2":
        r.script = S2Script(r, tuple(map(float, a.s2_a.split(","))), tuple(map(float, a.s2_b.split(","))),
                            tuple(map(float, a.s2_run.split(","))))
    elif a.script in ("s3b", "gaze"):
        r.script = (S3bScript if a.script == "s3b" else GazeTestScript)(r, tuple(map(float, a.s3b_start.split(","))), tuple(map(float, a.s3b_end.split(","))),
                             tuple(map(float, a.s3b_return.split(","))), a.s3b_z)
    if a.idlad == "on" and r.policy is not None:
        from vla_follow_policy import IdentityLadder
        r.idlad = IdentityLadder()
        r.write("idlad_config", params={k: getattr(IdentityLadder, k) for k in dir(IdentityLadder) if k.isupper()})
    if a.ladder and r.policy is not None:
        from vla_follow_policy import FailureLadder
        r.ladder = FailureLadder()
        r.ladder_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        r.ladder_sock.bind(("127.0.0.1", LADDER_PORT))
        r.ladder_sock.setblocking(False)
        r.write("ladder_config", rows=[3, 4, 14, "7-9 via watchdog"], port=LADDER_PORT,
                params={k: getattr(FailureLadder, k) for k in dir(FailureLadder) if k.isupper()})
    try:
        rclpy.spin(r)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        r.write("stop", n_est=r.n_est, foreign=r.foreign, epoch=r.epoch, n_health=r.n_health)
        r.log.close()


if __name__ == "__main__":
    main()
