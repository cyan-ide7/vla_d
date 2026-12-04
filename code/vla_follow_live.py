"""FAST loop (host, system python + ROS 2 Jazzy): detections + depth cloud + own odometry ->
vla_track.Track at 50 Hz -> target estimate to the relay (UDP 47812). No simulator truth.

Inputs
  detections : UDP 47810 from vla_detect_live.py (image stamp, boxes)
  depth      : /stereo_depth/points (ROS, intensity == 1, exact image stamp only, never an
               older cloud); host<->container DDS needs FASTDDS_BUILTIN_TRANSPORTS=UDPv4
  pose       : UDP 47811 from the relay: VehicleNavigationState (map position, heading) and the
               PX4 attitude quaternion (FRD -> NED); camera extrinsics added here.
Run:
  FASTDDS_BUILTIN_TRANSPORTS=UDPv4 OMP_NUM_THREADS=2 nice -n 10 python3 vla_follow_live.py <out_dir> <seconds> <car,person> (first = commanded class)
"""
from __future__ import annotations

import bisect
import json
import math
import os
import socket
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import vla_track as T  # noqa: E402
import seed_select as SS  # noqa: E402

ALIASES = {"car": {"car", "van"}, "person": {"person", "pedestrian", "people"},
           "pedestrian": {"pedestrian"}}  # S3: commanded class fixed to the fine-tune's "pedestrian"
PRIOR_CLASS = {"pedestrian": "person"}  # size / near-side priors of vla_track.measure
# Camera in the frame of the vehicle's OWN position estimate (not the gz model origin): the
# model-frame offset is (0.32, 0.10, 0.26), but VehicleNavigationState sits 0.28 m above the model
# origin (flight D: odometry - truth z bias +0.280 m, p95 spread 0.035 m), so z = 0.26 - 0.28.
CAM_OFFSET = np.array([float(v) for v in os.environ.get("CAM_OFFSET", "0.32,0.10,-0.02").split(",")])
GROUND_Z = float(os.environ.get("GROUND_Z", "0.0"))  # height of the ground under the target (map)
WAIT_S = 0.15  # how long a detection may wait for its cloud / pose
TICK = 0.02
A_ENU_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
B_FRD_FLU = np.diag([1.0, -1.0, -1.0])

out_dir, seconds = Path(sys.argv[1]), float(sys.argv[2])
CLASSES = sys.argv[3].split(",")  # first = the commanded target class (sent to the relay)
out_dir.mkdir(parents=True, exist_ok=True)
log = open(out_dir / "follow_live.jsonl", "w", buffering=1)


def quat_rot(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


# ---------------------------------------------------------------- depth clouds (ROS thread)
clouds: dict = {}
cloud_rx: dict = {}
cloud_lock = threading.Lock()


class CloudNode(Node):
    def __init__(self):
        super().__init__("vla_follow_cloud_rx")
        self.create_subscription(PointCloud2, "/stereo_depth/points", self.cb, qos_profile_sensor_data)

    def cb(self, m):
        a = pc2.read_points_numpy(m, field_names=["x", "y", "z", "intensity"])
        s = round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 3)
        with cloud_lock:
            clouds[s] = a[a[:, 3] == 1.0][:, :3].astype(np.float64)
            cloud_rx[s] = time.monotonic()
            for k in sorted(clouds)[:-40]:
                clouds.pop(k, None)
                cloud_rx.pop(k, None)


rclpy.init()
cnode = CloudNode()
threading.Thread(target=rclpy.spin, args=(cnode,), daemon=True).start()

# ---------------------------------------------------------------- sockets
det_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
det_sock.bind(("127.0.0.1", 47810))
det_sock.setblocking(False)
pose_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
pose_sock.bind(("127.0.0.1", 47811))
pose_sock.setblocking(False)
out_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
RELAY = ("127.0.0.1", 47812)

poses = deque(maxlen=1000)  # (t, p, R, yaw, raw)
pose_t = deque(maxlen=1000)
last_pose_rx = None
pending = deque()
# Supervisor 2026-11-12 (5c): the car's REACQUIRING gate is capped at 6 m (default 15 m): a class-only
# track must not jump to another car after a loss. Persons keep the default.
REACQ_GATE_MAX_M = {"car": 6.0}


# S12-4 U5: TRACKER=t0 (default, today's tracker, byte-identical behaviour) | t2r (reports/s12_2_step4.md T2: T0 while
# continuous, T2's rules after a 0.6 s loss) for the COMMANDED class only; t2r needs the detector's HSV=1 descriptors.
TRACKER = os.environ.get("TRACKER", "t0")
assert TRACKER in ("t0", "t2r"), TRACKER
# S12-7 X1c: ROW5=1 turns on failure-ladder row 5 (vla_track TrackerConfig.row5) for the COMMANDED class; 0 (default) =
# no line of it runs. The estimate then carries "amb" (the relay holds its last goal while it is true) and, at the
# declaration, the brain captions each candidate's crop (cap_req; logged, never a veto).
ROW5 = os.environ.get("ROW5", "0") == "1"
# S12-17 W13 (identity ladder, the relay's --idlad on): IDLAD=1 adds two fields to the COMMANDED class's estimate: "la"
# (look-alikes known: the seed was declared ambiguous, the brain's seed_selected) and "idv" (the latest identity verdict:
# v positive / negative, its sim time t, why). 0 (default) = no line of it runs.
IDLAD = os.environ.get("IDLAD", "0") == "1"
# S12-17 W14: STOPGUARD=1 = the stop guard (stop_guard.py) on the COMMANDED class's published estimate; 0 (default) =
# no line of it runs.
STOPGUARD = os.environ.get("STOPGUARD", "0") == "1"
if STOPGUARD:
    from stop_guard import StopGuard
    SG = StopGuard()
IDSTATE = {"la": False, "idv": None}


def new_track(cls):
    cfg = T.TrackerConfig()
    if TRACKER == "t2r" and cls == CLASSES[0]:
        cfg.t2r = True
    if ROW5 and cls == CLASSES[0]:
        cfg.row5 = True
    if cls in REACQ_GATE_MAX_M:
        cfg.reacq_gate_max_m = REACQ_GATE_MAX_M[cls]
    if cls == "car":  # coast in place unless the car is moving (hysteresis: on 1.0, off 0.5 m/s; vla_track.py)
        cfg.coast_min_speed_mps = 1.0
        cfg.coast_off_speed_mps = 0.5
    return T.Track(cfg=cfg)


trs = {c: new_track(c) for c in CLASSES}
# ---------------- S6 VLM brain (BRAIN=1; off = unchanged behaviour). ASYNC: nothing here waits for the brain.
# No target until the brain's grounding matches a detector box (seed); a LOST commanded track is NOT restarted
# on the most confident box but waits for a new seed. Identity: a tight-crop caption check is requested at every
# (re)acquisition and every VERIFY_PERIOD_S while TRACKING; the track proceeds provisionally and a NEGATIVE verdict
# drops it (LOST -> the relay's existing LOST path; R2/R3 finish first in the policy).
BRAIN = os.environ.get("BRAIN", "0") == "1"
# S12-5 STEP 4 (LADDER=1; off = unchanged estimates): the detector's health in every estimate for the relay's failure
# ladder row 14: det_n2 = detector outputs received in the last 2 s, inf_p95 = their inference p95 (ms), det_age = sim
# seconds since the newest output's image stamp.
LADDER = os.environ.get("LADDER", "0") == "1"
det_hist = deque(maxlen=64)
VERIFY_PERIOD_S = 5.0     # proposal: 0.5 % of the camera frames, 1 Florence caption (~0.1 s) every 5 s
GROUND_RETRY_S = 0.5      # while no target: one grounding request at a time, at most every 0.5 s
GROUND_TIMEOUT_S = 2.0    # a request without an answer is dropped after this (async: nothing waits)
brain_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
brain_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
if BRAIN:
    brain_rx.bind(("127.0.0.1", 47813)); brain_rx.setblocking(False)
BRAIN_ADDR = ("127.0.0.1", 47814)
recent = deque(maxlen=60)  # (stamp, dets of the frame, candidates of the commanded class), ~8 s
# S7 Florence GAP-FILL (BRAIN=1 and GAPFILL=1; cars only, persons off): when a frame had no detector measurement accepted
# by the track gate and the track is TRACKING or COASTING <= 2 s, ask the brain to ground that frame (one at a time, at most
# one Florence measurement per GAP_RATE_S); a returned box becomes a measurement only if it does not touch the image border,
# lies within GAP_G_M (horizontal) of the prediction when the answer arrives, the track is still TRACKING / COASTING <= 2 s,
# and it passes the track's own gate. Logged as meas with src=florence. Offline: gapfill_replay.py (reports/s7.md).
GAPFILL = BRAIN and os.environ.get("GAPFILL", "0") == "1"
# S12-7 X1b: SEED_AMBIG=1 (default ON with the brain): the brain's candidate rule (seed_ambig.py); >= 2 candidates ->
# AMBIGUOUS_SEED (seed_select.py): no seed, no estimate to the relay, each candidate kept by its own track until the
# operator's <out_dir>/select ("<index>" | "nearest"). 0 = the S6 seed rule unchanged (the brain must match: its env).
SEED_AMBIG = BRAIN and os.environ.get("SEED_AMBIG", "1") == "1"
# S12-8 Y5a (D3): SEED_RULE=nearest = the operator's standing rule, applied at the declaration (seed_select.py); empty =
# wait for the <live>/select file (S12-7, unchanged).
SEED_RULE = os.environ.get("SEED_RULE", "")
GAP_G_M, GAP_RATE_S, GAP_COAST_S = 3.0, 0.25, 2.0
# S9 (C7): a Florence box is a measurement only within 10 m of the camera (3D) until the long-range error seen in
# s8_shadow1 (p50 1.17 / max 2.57 m, n 21) is understood; G stays 3 m.
GAP_MAX_RANGE_M = 10.0
# S7 test hook INJECT (env INJECT_AT_SIM, INJECT_CLASS): once, at or after that sim time, while the commanded track is
# TRACKING, re-initialise it on a detection box of INJECT_CLASS (detection boxes only, no truth), force TRACKING and
# request an identity check at once ("the swap counts as a re-acquisition"). Logged k=inject.
INJECT_AT = float(os.environ.get("INJECT_AT_SIM", "-1"))
INJECT_CLASS = os.environ.get("INJECT_CLASS", "pedestrian")
bstate = {"gen": 0, "ground_sent": 0.0, "ground_pending": False, "verify_id": 0, "verify_gen": {}, "last_verify": 0.0,
          "last_acc": None, "seeded": False, "gap_pending": False, "gap_sent": 0.0, "last_gap_meas": -1e9, "injected": False}
frame_geo = {}  # stamp -> (cam, R) of recently processed frames (gap-fill measurements)
def blog(**k):
    k.setdefault("wall", round(time.time(), 3)); k.setdefault("now", now_sim()); log.write(json.dumps({"k": "brain", **k}) + "\n")
    if IDLAD:  # S12-17 W13
        if k.get("ev") == "seed_selected":
            IDSTATE["la"] = True
        elif k.get("ev") == "verdict":
            IDSTATE["idv"] = {"v": k.get("verdict"), "t": k.get("now"), "why": k.get("why")}
def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0
def brain_send(m):
    brain_tx.sendto(json.dumps(m).encode(), BRAIN_ADDR)
def verify(why):
    if bstate["last_acc"] is None:
        return
    bstate["verify_id"] += 1
    bstate["verify_gen"][bstate["verify_id"]] = bstate["gen"]
    st, box = bstate["last_acc"]
    brain_send({"k": "verify_req", "id": bstate["verify_id"], "stamp": st, "box": [round(v, 1) for v in box], "why": why})
    bstate["last_verify"] = time.monotonic()
    blog(ev="verify_req", id=bstate["verify_id"], stamp=st, why=why, gen=bstate["gen"])
def drop_track(why):
    c = CLASSES[0]
    trs[c] = new_track(c)
    bstate["gen"] += 1; bstate["last_acc"] = None; bstate["seeded"] = False
    blog(ev="track_dropped", why=why, gen=bstate["gen"])
def apply_gap(m):
    c = CLASSES[0]; tr = trs[c]; st = round(m["stamp"], 3)
    geo = frame_geo.get(st); ns = now_sim()
    silent = (ns - tr.last_update) if (ns is not None and tr.last_update > 0) else 1e9
    why = None
    if geo is None:
        why = "no_frame_geometry"
    elif not (tr.state.name == "TRACKING" or (tr.state.name == "COASTING" and silent <= GAP_COAST_S)):
        why = f"state_{tr.state.name}_silent{silent:.1f}"
    elif st - bstate["last_gap_meas"] < GAP_RATE_S:
        why = "rate"
    if why is None:
        cam, R, cloud = geo
        x, _ = tr.predict_to(st)
        best = None
        beyond = 0
        for b in m.get("boxes", []):
            if b[0] < 5 or b[1] < 5 or b[2] > 1275 or b[3] > 955:
                continue
            fm = T.measure(tuple(b), PRIOR_CLASS.get(c, c), 0.5, st, cloud, cam, R, cam[2] - GROUND_Z)
            if fm is None:
                continue
            if float(np.linalg.norm(np.asarray(fm.position[:3], float) - np.asarray(cam[:3], float))) > GAP_MAX_RANGE_M:
                beyond += 1
                continue
            dd = float(np.hypot(*(fm.position[:2] - x[:2])))
            if dd <= GAP_G_M and (best is None or dd < best[0]):
                best = (dd, fm)
        if best is None:
            why = "beyond_10m" if beyond else "no_box_within_G"
        else:
            fm = best[1]; fm.source = "florence"
            acc = tr.offer([fm], calm=False, cam_xy=cam[:2])
            if acc is None:
                why = "track_gate"
            else:
                bstate["last_gap_meas"] = st; bstate["last_acc"] = (st, list(fm.box)); stats["accepted"] += 1
                log.write(json.dumps({"k": "meas", "cls": c, "stamp": st, "src": "florence", "n_det": 0, "cloud": cloud is not None,
                                      "cam": cam.round(3).tolist(), "R": R.round(5).tolist(), "cands": [],
                                      "accepted": ["florence", fm.position.round(3).tolist(), list(fm.box)], "state": tr.state.name,
                                      "dist_pred_m": round(best[0], 2), "lat_ms": None}) + "\n")
    blog(ev="gap_answer", stamp=st, n_boxes=len(m.get("boxes", [])), applied=why is None, why=why)


def brain_poll():
    """Answers from the brain (non-blocking) and the next grounding request while there is no target."""
    c = CLASSES[0]
    while True:
        try:
            m = json.loads(brain_rx.recvfrom(65536)[0])
        except (BlockingIOError, OSError):
            break
        if m.get("k") == "ambiguous_seed":
            bstate["ground_pending"] = False
            if trs[c].state.name != "LOST" or seedamb is None or seedamb.active is not None:
                blog(ev="ambiguous_seed_ignored", stamp=m["stamp"], why=f"track_{trs[c].state.name}"); continue
            fr = next((r for r in recent if abs(r[0] - m["stamp"]) < 1e-3), None)
            geo = frame_geo.get(round(m["stamp"], 3))
            rec = seedamb.declare(m, fr, geo[0][:2] if geo else (0.0, 0.0), now_sim())
            if rec is None:
                blog(ev="ambiguous_seed_unmatched", stamp=m["stamp"]); continue
            print("AMBIGUOUS_SEED " + json.dumps({k: rec[k] for k in ("n", "stamp", "candidates")}), flush=True)
            if seedamb.rule:  # S12-8 Y5a: the standing rule decides at the declaration
                sel = seedamb.poll_selection(now_sim())
                if sel is not None:
                    apply_selection(sel)
            continue
        if m.get("k") == "caption":
            blog(ev="amb_caption", id=m.get("id"), stamp=m.get("stamp"), box=m.get("box"), caption=m.get("caption"),
                 names_colour=m.get("names_colour"), why=m.get("why"))
            continue
        if m.get("k") == "seed":
            bstate["ground_pending"] = False
            tr = trs[c]
            if tr.state.name != "LOST":
                blog(ev="seed_ignored", why=f"track_{tr.state.name}", stamp=m["stamp"]); continue
            fr = next((r for r in recent if abs(r[0] - m["stamp"]) < 1e-3), None)
            cand = max(fr[2], key=lambda q: _iou(q.box, m["box"]), default=None) if fr else None
            if cand is None or _iou(cand.box, m["box"]) < 0.5:
                blog(ev="seed_unmatched", stamp=m["stamp"], have_frame=fr is not None); continue
            tr.offer([cand], calm=False)
            bstate["seeded"] = True; bstate["last_acc"] = (m["stamp"], list(cand.box))
            blog(ev="seed_applied", stamp=m["stamp"], box=list(cand.box), match_iou=m.get("match_iou"), gen=bstate["gen"],
                 x=cand.position.round(3).tolist())
        elif m.get("k") == "gap":
            bstate["gap_pending"] = False
            apply_gap(m)
        elif m.get("k") == "no_target":
            bstate["ground_pending"] = False
            blog(ev="no_target", stamp=m["stamp"], why=m.get("why"))
        elif m.get("k") == "verdict":
            g = bstate["verify_gen"].pop(m.get("id"), None)
            if g != bstate["gen"]:
                blog(ev="verdict_stale", id=m.get("id"), verdict=m["verdict"], caption=m.get("caption")); continue
            blog(ev="verdict", id=m.get("id"), verdict=m["verdict"], caption=m.get("caption"), why=m.get("why"))
            if m["verdict"] == "negative":
                drop_track("veto_" + str(m.get("why")))
    if bstate["gap_pending"] and time.monotonic() - bstate["gap_sent"] > GROUND_TIMEOUT_S:
        bstate["gap_pending"] = False
        blog(ev="gap_timeout")
    if armed and trs[c].state.name == "LOST" and recent and not (seedamb is not None and seedamb.active is not None):
        w_ = time.monotonic()
        if bstate["ground_pending"] and w_ - bstate["ground_sent"] > GROUND_TIMEOUT_S:
            bstate["ground_pending"] = False
            blog(ev="ground_timeout")
        if not bstate["ground_pending"] and w_ - bstate["ground_sent"] >= GROUND_RETRY_S:
            st, dets, _ = recent[-1]
            brain_send({"k": "ground_req", "stamp": st, "dets": dets})
            bstate["ground_pending"] = True; bstate["ground_sent"] = w_
            blog(ev="ground_req", stamp=st, n_dets=len(dets))
# S3 arming guard (user, 2026-11-11): no estimate reaches the relay until <out_dir>/arm exists; at
# arming the commanded track is reset (re-initialised on the next detections). Generic: no world
# names or coordinates. Dropout injection: while <out_dir>/dropout exists, every detection is
# discarded before the tracker sees it (the detector keeps running, so the load is unchanged).
ARM_FILE = out_dir / "arm"
seedamb = SS.SeedAmbiguity(lambda: new_track(CLASSES[0]), out_dir, blog, SEED_RULE) if SEED_AMBIG else None


def apply_selection(sel):
    """The selected candidate's track becomes the commanded track (the operator's file or the standing rule)."""
    c0 = CLASSES[0]
    trs[c0] = sel[0]
    bstate["gen"] += 1; bstate["seeded"] = True
    bstate["last_acc"] = getattr(sel[0], "_seed_last_meas", None)
    print("SEED_SELECTED " + json.dumps(sel[1]), flush=True)
cap_id = [0]
DROPOUT_FILE = out_dir / "dropout"
armed = False
dropout_on = False
prev_state = {c: None for c in CLASSES}
stats = {"det_frames": 0, "processed": 0, "no_pose": 0, "with_cloud": 0, "no_cloud": 0, "accepted": 0,
         "est_sent": 0, "cloud_wait_ms": [], "tick_us": [], "pose_rate": 0}


def pose_at(t):
    if not pose_t or t < pose_t[0] or t > pose_t[-1] + 0.05:
        return None
    i = bisect.bisect_left(pose_t, t)
    if i >= len(pose_t):
        a = b = poses[-1]
        f = 0.0
    elif i == 0:
        a = b = poses[0]
        f = 0.0
    else:
        a, b = poses[i - 1], poses[i]
        f = (t - a[0]) / max(b[0] - a[0], 1e-9)
    p = a[1] + f * (b[1] - a[1])
    R = (a if f < 0.5 else b)[2]
    return p, R


def drain():
    global last_pose_rx
    while True:
        try:
            data, _ = pose_sock.recvfrom(65536)
        except BlockingIOError:
            break
        m = json.loads(data)
        if "q_ned_frd" not in m or not m.get("valid"):
            continue
        q = m["q_ned_frd"]
        R = A_ENU_NED @ quat_rot(*q) @ B_FRD_FLU
        t = m["t"]
        if pose_t and t <= pose_t[-1]:
            continue
        poses.append((t, np.array(m["p"]), R, m["yaw"], m))
        pose_t.append(t)
        last_pose_rx = time.monotonic()
        stats["pose_rate"] += 1
        if stats["pose_rate"] % 25 == 0:  # pose log at 2 Hz for the odometry-vs-truth audit
            yaw_att = math.atan2(R[1, 0], R[0, 0])
            log.write(json.dumps({"k": "pose", "t": t, "p": m["p"], "yaw_state": m["yaw"], "yaw_att": yaw_att,
                                  "R": R.round(5).tolist(), "att_ts_us": m.get("att_ts_us"), "rx": m.get("rx"),
                                  "att_rx": m.get("att_rx")}) + "\n")
    while True:
        try:
            data, _ = det_sock.recvfrom(65536)
        except BlockingIOError:
            break
        rec = json.loads(data)
        rec["_rx"] = time.monotonic()
        if LADDER:  # S12-5 row 14: every detector output (a processed frame), with its inference time and stamp
            det_hist.append((rec["_rx"], rec.get("ms"), rec.get("stamp")))
        if dropout_on:
            rec["det_suppressed"] = len(rec.get("det", []))
            rec["det"] = []
            stats["det_suppressed"] = stats.get("det_suppressed", 0) + rec["det_suppressed"]
        pending.append(rec)
        stats["det_frames"] += 1


def now_sim():
    if not pose_t:
        return None
    return pose_t[-1] + (time.monotonic() - last_pose_rx)


cam_calm = T.CameraCalm()  # moving verdict: only updates with a calm camera count (vla_track.py)


def process(rec):
    s = round(rec["stamp"], 3)
    pr = pose_at(rec["stamp"])
    if pr is None:
        stats["no_pose"] += 1
        log.write(json.dumps({"k": "no_pose", "stamp": s, "pose_last": pose_t[-1] if pose_t else None}) + "\n")
        return
    p, R = pr
    cam = p + R @ CAM_OFFSET
    with cloud_lock:
        cloud = clouds.get(s)
        crx = cloud_rx.get(s)
    stats["with_cloud" if cloud is not None else "no_cloud"] += 1
    if crx is not None:
        stats["cloud_wait_ms"].append((crx - rec["_rx"]) * 1000.0)
    stats["processed"] += 1
    calm = cam_calm(rec["stamp"], cam, R)
    for cls, tr in trs.items():
        D = [d for d in rec["det"] if d[0] in ALIASES[cls]]
        cands = [m for m in (T.measure(d[2:6], PRIOR_CLASS.get(cls, cls), d[1], rec["stamp"], cloud, cam, R, cam[2] - GROUND_Z) for d in D) if m]
        if tr.cfg.t2r and "hsv" in rec:  # S12-4 T2r: each candidate carries its box's HSV descriptor
            hs = {tuple(d[2:6]): np.asarray(h, float) for d, h in zip(rec["det"], rec["hsv"])}
            for m in cands:
                m.app = hs.get(tuple(m.box))
        if BRAIN and cls == CLASSES[0]:
            recent.append((s, rec["det"], cands))
        if BRAIN and cls == CLASSES[0]:
            frame_geo[s] = (cam, R, cloud)
            while len(frame_geo) > 60:
                frame_geo.pop(next(iter(frame_geo)))
        if (BRAIN and cls == CLASSES[0] and armed and INJECT_AT >= 0 and not bstate["injected"] and now_sim() is not None
                and now_sim() >= INJECT_AT and tr.state.name == "TRACKING"):
            if INJECT_CLASS == "background":
                # S9 (C8): a background box from detections alone (no truth), independent of the hover heading:
                # the first fixed 120 x 90 px placement in the lower image that overlaps no detection.
                def overlaps(a, d):
                    return not (a[2] <= d[2] or a[0] >= d[4] or a[3] <= d[3] or a[1] >= d[5])
                places = [(100, 760, 220, 850), (1060, 760, 1180, 850), (580, 800, 700, 890),
                          (100, 560, 220, 650), (1060, 560, 1180, 650)]
                free = [p for p in places if not any(overlaps(p, d) for d in rec["det"])]
                dinj = [("background", 0.5) + free[0]] if free else []
            else:
                dinj = [d for d in rec["det"] if d[0] == INJECT_CLASS]
            if dinj:
                mi = T.measure(tuple(dinj[0][2:6]), PRIOR_CLASS.get(cls, cls), dinj[0][1], rec["stamp"], cloud, cam, R, cam[2] - GROUND_Z)
                if mi is not None:
                    trs[cls] = tr = new_track(cls)
                    tr.offer([mi], calm=False, cam_xy=cam[:2])
                    tr.state = T.State.TRACKING  # test hook: the swap stands as a (re)acquired track
                    bstate["injected"] = True; bstate["gen"] += 1; bstate["last_acc"] = (s, list(mi.box))
                    log.write(json.dumps({"k": "inject", "stamp": s, "now": now_sim(), "cls": INJECT_CLASS, "box": dinj[0][2:6],
                                          "x": mi.position.round(3).tolist(), "wall": round(time.time(), 3)}) + "\n")
                    verify("inject")
        if seedamb is not None and cls == CLASSES[0] and seedamb.active is not None:
            seedamb.offer(cands, cam[:2])  # S12-7: every candidate's identity kept while the operator decides
        if BRAIN and cls == CLASSES[0] and tr.state.name == "LOST":
            m = None  # brain mode: a LOST commanded track restarts only from the brain's seed
        else:
            m = tr.offer(cands, calm=calm, cam_xy=cam[:2])
        if (GAPFILL and cls == CLASSES[0] and armed and m is None and not bstate["gap_pending"]
                and s - bstate["last_gap_meas"] >= GAP_RATE_S):
            silent = s - tr.last_update if tr.last_update > 0 else 1e9
            if tr.state.name == "TRACKING" or (tr.state.name == "COASTING" and silent <= GAP_COAST_S):
                brain_send({"k": "gap_req", "stamp": s})
                bstate["gap_pending"] = True; bstate["gap_sent"] = time.monotonic()
                blog(ev="gap_req", stamp=s, state=tr.state.name)
        if m is not None:
            stats["accepted"] += 1
            if STOPGUARD and cls == CLASSES[0]:  # S12-17 W14
                SG.add_meas(now_sim() or s, m.position[:2])
            if BRAIN and cls == CLASSES[0]:
                bstate["last_acc"] = (s, list(m.box))
        log.write(json.dumps({"k": "meas", "cls": cls, "stamp": s, "n_det": len(D), "cloud": cloud is not None,
                              "cam": cam.round(3).tolist(), "R": R.round(5).tolist(),
                              "cands": [[c.source, round(c.conf, 3), c.position.round(3).tolist(), list(c.box)] for c in cands],
                              "accepted": None if m is None else [m.source, m.position.round(3).tolist(), list(m.box)],
                              "state": tr.state.name, "calm": calm, "mv": [tr.moving_flag, tr.moving_why],
                              **({"t2r": tr.t2r_last} if tr.cfg.t2r and tr.t2r_last.get("stamp") == rec["stamp"] else {}),
                              **({"row5": tr.row5_last} if tr.cfg.row5 and tr.row5_last.get("stamp") == rec["stamp"] else {}),
                              "lat_ms": round((time.monotonic() - rec["_rx"]) * 1000.0, 1)}) + "\n")


t_end = time.monotonic() + seconds
next_tick = time.monotonic()
n = 0
stop_file = out_dir / "stop"
next_alive = 0.0
while time.monotonic() < t_end and not stop_file.exists():
    drain()
    if time.monotonic() >= next_alive:  # liveness, independent of any input
        next_alive = time.monotonic() + 1.0
        with cloud_lock:
            nc = len(clouds)
        log.write(json.dumps({"k": "alive", "wall": round(time.time(), 3), "poses": stats["pose_rate"],
                              "dets": stats["det_frames"], "clouds_buffered": nc,
                              "last_pose_t": pose_t[-1] if pose_t else None,
                              "states": {c: t.state.name for c, t in trs.items()}}) + "\n")
    if n % 5 == 0:  # arm / dropout files, ~10 Hz
        if not armed and ARM_FILE.exists():
            armed = True
            trs[CLASSES[0]] = new_track(CLASSES[0])
            if BRAIN:
                bstate["gen"] += 1; bstate["last_acc"] = None; bstate["seeded"] = False
            log.write(json.dumps({"k": "armed", "wall": round(time.time(), 3), "now": now_sim(),
                                  "track_reset": CLASSES[0]}) + "\n")
        if seedamb is not None and seedamb.active is not None and now_sim() is not None:
            sel = seedamb.poll_selection(now_sim())
            if sel is not None:
                apply_selection(sel)
        d_on = DROPOUT_FILE.exists()
        if d_on != dropout_on:
            dropout_on = d_on
            log.write(json.dumps({"k": "dropout", "on": d_on, "wall": round(time.time(), 3), "now": now_sim()}) + "\n")
    w = time.monotonic()
    while pending:
        rec = pending[0]
        s = round(rec["stamp"], 3)
        with cloud_lock:
            have_cloud = s in clouds
        have_pose = bool(pose_t) and pose_t[-1] >= rec["stamp"]
        if (have_cloud and have_pose) or w - rec["_rx"] > WAIT_S:
            pending.popleft()
            process(rec)
        else:
            break
    if BRAIN:
        brain_poll()
    ns = now_sim()
    if ns is not None:
        n += 1
        if seedamb is not None:
            seedamb.step(ns)
        for cls, tr in trs.items():
            t0 = time.perf_counter()
            tr.step(ns)
            if tr.cfg.row5 and tr.amb_events:
                for kind, st_, det in tr.amb_events:
                    log.write(json.dumps({"k": "row5", "ev": kind, "stamp": st_, "now": round(ns, 3), **det}) + "\n")
                    if kind == "declared" and BRAIN:  # the brain captions each candidate's crop (logged only)
                        for b in det.get("boxes", []):
                            cap_id[0] += 1
                            brain_send({"k": "cap_req", "id": cap_id[0], "stamp": st_, "box": [round(v, 1) for v in b],
                                        "why": "row5"})
                tr.amb_events = []
            x, P = tr.predict_to(ns)
            stats["tick_us"].append((time.perf_counter() - t0) * 1e6)
            if tr.state.name != prev_state[cls]:
                log.write(json.dumps({"k": "transition", "cls": cls, "from": prev_state[cls], "to": tr.state.name,
                                      "now": round(ns, 3), "wall": round(time.time(), 3), "armed": armed,
                                      "x": tr.x[0:3].round(3).tolist()}) + "\n")
                if BRAIN and cls == CLASSES[0] and armed and tr.state.name == "TRACKING" and prev_state[cls] != "COASTING":
                    # (re)acquisition: a fresh start (ACQUIRING) or a REACQUIRING candidate; not a short COASTING gap
                    verify("acquired" if prev_state[cls] in (None, "ACQUIRING", "LOST") else "reacquired")
                prev_state[cls] = tr.state.name
            if (BRAIN and cls == CLASSES[0] and armed and tr.state.name == "TRACKING"
                    and time.monotonic() - bstate["last_verify"] >= VERIFY_PERIOD_S):
                verify("periodic")
            if n % 3 == 0:  # ~16 Hz (the relay throttles objectives itself)
                ev = np.linalg.eigvalsh(P[0:2, 0:2])
                est = {"k": "est", "t": tr.t, "now": round(ns, 3), "state": tr.state.name,
                       "x": tr.x[0:3].round(3).tolist(), "v": tr.x[3:6].round(3).tolist(),
                       "x_now": x[0:3].round(3).tolist(), "sig_xy": round(float(math.sqrt(max(ev))), 3),
                       "silent_s": round(ns - tr.last_update, 3) if tr.last_update > 0 else 1e9, "cls": cls,
                       "mv": [tr.moving_flag, tr.moving_why]}
                if LADDER:
                    mono = time.monotonic()
                    w2 = [h for h in det_hist if mono - h[0] <= 2.0]
                    ms = sorted(h[1] for h in w2 if h[1] is not None)
                    est["det_n2"] = len(w2)
                    est["inf_p95"] = round(ms[min(len(ms) - 1, int(0.95 * len(ms)))], 1) if ms else None
                    est["det_age"] = round(ns - det_hist[-1][2], 3) if det_hist and det_hist[-1][2] is not None else None
                if tr.cfg.row5:
                    est["amb"] = tr.amb_on
                if IDLAD and cls == CLASSES[0]:  # S12-17 W13
                    est["la"] = IDSTATE["la"]
                    est["idv"] = IDSTATE["idv"]
                if STOPGUARD and cls == CLASSES[0]:  # S12-17 W14
                    est = SG.filter(est)
                waiting = seedamb is not None and seedamb.active is not None
                if waiting:
                    est["seed_wait"] = True
                if cls == CLASSES[0] and armed and not waiting:
                    out_sock.sendto(json.dumps(est).encode(), RELAY)
                    stats["est_sent"] += 1
                if n % 6 == 0:
                    log.write(json.dumps(est) + "\n")
    next_tick += TICK
    time.sleep(max(0.0, next_tick - time.monotonic()))
    if time.monotonic() - next_tick > 0.5:
        next_tick = time.monotonic()

cw = stats.pop("cloud_wait_ms")
tk = stats.pop("tick_us")
stats["cloud_after_det_ms_p50_p95"] = [round(float(np.percentile(cw, q)), 1) for q in (50, 95)] if cw else None
stats["tick_us_p50_p99"] = [round(float(np.percentile(tk, q)), 1) for q in (50, 99)] if tk else None
(out_dir / "follow_live_stats.json").write_text(json.dumps(stats, indent=1))
print(json.dumps(stats))
cnode.destroy_node()
rclpy.shutdown()
