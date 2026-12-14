"""S3 abort monitor: the handoff 11.4 rules the v9 watchdog does not cover, plus the user's two
S3 rules (2026-11-11). GROUND TRUTH IS USED HERE ONLY (abort checks / scoring): nothing from this
process reaches the tracker, the relay or any goal.

ABORT lines (the launcher stops the flight on any):
  * drone (gz truth, model centre) closer than 2.0 m to any static obstacle taller than 0.2 m
    (collision boxes of the world SDF: buildings, walls, bollards; kerbs/sidewalks 0.12 m and the
    ground are excluded), or to any actor (person = vertical segment 0..1.87 m; car = footprint
    radius 2.2 m), checked once airborne (truth z > 0.6 m);
  * speed > 3.3 m/s (truth, over >= 0.2 s of sim time);
  * the relay publishes any objective before the arm file exists;
  * any non-hold (follow) goal more than 8 m horizontally from the S3 person's true position;
  * tracker not alive (no "alive" line for 3 s) or relay process gone (checked every 5 s);
  * (supervisor 2026-11-12) from ARMED (the arm file) onward: drone altitude (gz truth, model origin)
    under ALT_ABORT_M = 2.0 m; ALT_LOW lines under ALT_LOG_M = 2.5 m (at most 1/s). Before arming,
    once the drone has first reached 3.0 m, the same 2.5 m line is logged only (ALT_LOW_MISSION).
    Normal following at the relay's z 3.0 (planner frame) reads 2.62-2.76 m truth.
FINDING line (not an abort; person targets only, named by MONITOR_TARGET): drone not within 6 m horizontally of the target 60 s after the
relay's first objective.
Usage: python3 s3_monitor.py <sdf> <truth_json> <relay_jsonl> <follow_jsonl> <arm_file> <stop_file> <container> <s3|s3b>
       python3 s3_monitor.py --offline <sdf> <truth_json> <poses_csv>   (self-test on a recording)
"""
import json
import math
import re
import subprocess
import sys
import time
from pathlib import Path

MODEL = "x500_lidar_3d_0"
TARGET = __import__("os").environ.get("MONITOR_TARGET", "target_person_s3")
IDLAD = __import__("os").environ.get("IDLAD", "0") == "1"  # S12-17 W13: the monitor split (Z5b), scoring only  # S5: target_car_red
PERSON_H = 1.87
ALT_ABORT_M, ALT_LOG_M, ALT_CLIMBED_M = 2.0, 2.5, 3.0
CAR_R = 2.2  # old cylinder model, logged alongside since 2026-11-12
CAR_HALF = (2.00, 1.07, 1.57)  # supervisor 2026-11-12: cars = oriented box 4.00 x 2.14 x 1.57 m (truth pose)


def load_boxes(sdf):
    s = Path(sdf).read_text()
    out = []
    for m in re.finditer(r'<model name="([^"]+)">.*?<pose>([^<]+)</pose>.*?<collision.*?<size>([^<]+)</size>', s, re.S):
        p = list(map(float, m.group(2).split()))
        sz = list(map(float, m.group(3).split()))
        if sz[2] <= 0.2:
            continue
        out.append((m.group(1), p[0] - sz[0] / 2, p[0] + sz[0] / 2, p[1] - sz[1] / 2, p[1] + sz[1] / 2,
                    p[2] - sz[2] / 2, p[2] + sz[2] / 2))
    return out


def box_dist(q, b):
    dx = max(b[1] - q[0], 0, q[0] - b[2])
    dy = max(b[3] - q[1], 0, q[1] - b[4])
    dz = max(b[5] - q[2], 0, q[2] - b[6])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def actor_xy(wps, period, t):
    t = t % period if period > 0 else 0.0
    for a, b in zip(wps, wps[1:]):
        if a[0] <= t <= b[0]:
            f = (t - a[0]) / max(b[0] - a[0], 1e-9)
            return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])
    return wps[-1][1], wps[-1][2]


def actor_yaw(wps, period, t):
    t = t % period if period > 0 else 0.0
    for a, b in zip(wps, wps[1:]):
        if a[0] <= t <= b[0]:
            return b[4]
    return wps[-1][4]


def car_box(q, v, t):
    """Distance from q to the car's oriented box (truth pose; mesh origin = footprint centre)."""
    x, y = actor_xy(v["waypoints_t_x_y_z_yaw"], v["period_s"], t)
    yw = actor_yaw(v["waypoints_t_x_y_z_yaw"], v["period_s"], t)
    dx, dy = q[0] - x, q[1] - y
    lx, ly = dx * math.cos(yw) + dy * math.sin(yw), -dx * math.sin(yw) + dy * math.cos(yw)
    return math.sqrt(max(abs(lx) - CAR_HALF[0], 0.0) ** 2 + max(abs(ly) - CAR_HALF[1], 0.0) ** 2
                     + max(q[2] - CAR_HALF[2], 0.0, -q[2]) ** 2)


def car_cyl(q, v, t):
    x, y = actor_xy(v["waypoints_t_x_y_z_yaw"], v["period_s"], t)
    return math.hypot(max(math.hypot(q[0] - x, q[1] - y) - CAR_R, 0.0), max(q[2] - 1.6, 0.0))


def actor_dist(q, actors, t):
    best = (1e9, None)
    for name, v in actors.items():
        x, y = actor_xy(v["waypoints_t_x_y_z_yaw"], v["period_s"], t)
        h = math.hypot(q[0] - x, q[1] - y)
        if v["class"] == "car":
            d = car_box(q, v, t)
        else:
            d = math.hypot(h, max(q[2] - PERSON_H, 0.0, -q[2]))
        best = min(best, (d, name))
    return best


def obstacle_dist(q, boxes):
    return min((box_dist(q, b), b[0]) for b in boxes)


class Speed:
    """Mean speed (path length / time) over trailing windows of sim time."""

    def __init__(self, windows=(0.2, 0.5, 1.0)):
        self.windows = windows
        self.hist = []  # (t, cumulative path length)
        self.prev = None
        self.cum = 0.0

    def push(self, t, q):
        if self.prev is not None:
            if t <= self.prev[0]:
                return {}
            self.cum += math.dist(q, self.prev[1])
        self.prev = (t, q)
        self.hist.append((t, self.cum))
        while len(self.hist) > 2 and t - self.hist[1][0] >= max(self.windows):
            self.hist.pop(0)
        out = {}
        for w in self.windows:
            for t0, c0 in reversed(self.hist):
                if t - t0 >= w:
                    out[w] = (self.cum - c0) / (t - t0)
                    break
        return out


def offline(sdf, truth, poses_csv):
    boxes = load_boxes(sdf)
    actors = json.loads(Path(truth).read_text())["actors"]
    sp = Speed()
    mo, ma, mv = (1e9, None, None), (1e9, None, None), {}
    for line in open(poses_csv):
        if line.startswith("stamp"):
            continue
        t, x, y, z = map(float, line.split(",")[:4])
        q = (x, y, z)
        vs = sp.push(t, q)
        for w, v in vs.items():
            if v > mv.get(w, (0.0, None))[0]:
                mv[w] = (round(v, 2), round(t, 1))
        if z <= 0.6:
            continue
        d, n = obstacle_dist(q, boxes)
        if d < mo[0]:
            mo = (d, n, (round(t, 1), round(x, 1), round(y, 1), round(z, 1)))
        d, n = actor_dist(q, actors, t)
        if d < ma[0]:
            ma = (d, n, (round(t, 1), round(x, 1), round(y, 1), round(z, 1)))
    print(f"obstacles (>0.2 m tall): {len(boxes)}; min obstacle distance {mo[0]:.2f} m ({mo[1]}) at {mo[2]}")
    print(f"min actor distance {ma[0]:.2f} m ({ma[1]}) at {ma[2]}; max mean speed by window (m/s, sim) {mv}")


def altitude_rule(st, q, t, out, abort, clock=time.time):
    """Supervisor 2026-11-12: abort under ALT_ABORT_M from arming on; log under ALT_LOG_M."""
    if q[2] >= ALT_CLIMBED_M:
        st["climbed"] = True
    if not (st["armed"] or st["climbed"]):
        return
    key = "zmin_armed" if st["armed"] else "zmin_mission"
    if q[2] < st[key][0]:
        st[key] = (q[2], round(t, 2))
    if st["armed"] and q[2] < ALT_ABORT_M:
        abort("alt", f"altitude {q[2]:.2f} m < {ALT_ABORT_M} (truth) at {tuple(round(v, 2) for v in q)} sim {t:.2f} phase={st['phase']}")
    elif q[2] < ALT_LOG_M and clock() - st["alt_logged"] >= 1.0:
        st["alt_logged"] = clock()
        out(f"{'ALT_LOW' if st['armed'] else 'ALT_LOW_MISSION'} altitude {q[2]:.2f} m < {ALT_LOG_M} at "
            f"{tuple(round(v, 2) for v in q)} sim {t:.2f} phase={st['phase']}")


def offline_altitude(poses_csv, arm_sim):
    """Self-test of altitude_rule on a recording (sim clock stands in for the wall clock)."""
    st = {"armed": False, "climbed": False, "alt_logged": -1e9, "zmin_armed": (1e9, None),
          "zmin_mission": (1e9, None), "phase": "offline"}
    clk = [0.0]
    first = {}
    def out(s):
        print(s)
    def abort(k, s):
        if k not in first:
            first[k] = s
            print("ABORT " + s)
    for line in open(poses_csv).read().splitlines()[1:]:
        t, x, y, z = map(float, line.split(",")[:4])
        clk[0] = t
        st["armed"] = t >= float(arm_sim)
        altitude_rule(st, (x, y, z), t, out, abort, clock=lambda: clk[0])
    print(f"zmin_mission={st['zmin_mission']} zmin_armed={st['zmin_armed']} first_abort={first.get('alt')}")


def live(sdf, truth, relay_p, follow_p, arm_p, stop_p, container, mode):
    """mode s3: S3 rules (2.0 m distance, 3.3 m/s, objective before arming, goal > 8 m from the
    person). mode s3b (supervisor decisions 2026-11-11): distance abort 1.5 m before the first relay
    objective (log < 2.0), 2.0 m from it onward, 5.0 m (obstacles and the S3 person) during the laps;
    speed abort when the 1 s mean > 3.3 m/s or a 0.2 s mean > 4.5 m/s, every 0.2 s / 0.5 s peak
    above 3.3 logged; the two S3-only rules off."""
    sys.path.append("/usr/lib/python3/dist-packages")
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    boxes = load_boxes(sdf)
    actors = json.loads(Path(truth).read_text())["actors"]
    person = actors[TARGET]["waypoints_t_x_y_z_yaw"][0][1:3]
    WRONG_M = float(__import__("os").environ.get("WRONG_TARGET_M", "8.0"))

    def person_now():  # the target may walk (S4a): its true position at the latest truth stamp
        a = actors[TARGET]
        return actor_xy(a["waypoints_t_x_y_z_yaw"], a["period_s"], st["t"] or 0.0)
    relay_p, follow_p, arm_p, stop_p = map(Path, (relay_p, follow_p, arm_p, stop_p))
    st = {"q": None, "t": None, "minobs": (1e9, None), "minact": (1e9, None), "vmax": {}, "n": 0, "cars": {},
          "phase": "mission", "near_logged": 0.0, "peaks": {}, "last_abort": {},
          "armed": False, "climbed": False, "alt_logged": 0.0, "zmin_armed": (1e9, None), "zmin_mission": (1e9, None)}
    sp = Speed()

    def out(s):
        print(f"{s} wall={time.time():.3f}", flush=True)

    def abort(key, s):
        now = time.time()
        if now - st["last_abort"].get(key, 0.0) >= 2.0:  # repeat at most every 2 s per rule
            st["last_abort"][key] = now
            out(f"ABORT {s}")

    def dist_limits():
        # user's rules of 2026-11-11 (standing permission): the repo's own mission before the first
        # relay objective logs under 2.0 m and aborts under 1.0 m; 2.0 m from the first relay
        # objective; 5.0 m during scripted laps.
        return {"mission": (1.0, 2.0), "relay": (2.0, 2.0), "laps": (5.0, 5.0)}[st["phase"]]

    def on_pose(msg):
        for p in msg.pose:
            if p.name != MODEL:
                continue
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            q = (p.position.x, p.position.y, p.position.z)
            if st["n"] == 0:
                out(f"TRUTH_OK first pose sim={t:.2f} q={tuple(round(v, 2) for v in q)}")
            st["q"], st["t"] = q, t
            st["n"] += 1
            vs = sp.push(t, q)
            for w, v in vs.items():
                st["vmax"][w] = max(st["vmax"].get(w, 0.0), v)
            if True:  # speed rule for every mode (user, 2026-11-11)
                if vs.get(1.0, 0.0) > 3.3:
                    abort("v1", f"speed 1 s mean {vs[1.0]:.2f} m/s > 3.3 at {q} sim {t:.2f} phase={st['phase']}")
                if vs.get(0.2, 0.0) > 4.5:
                    abort("v02", f"speed 0.2 s mean {vs[0.2]:.2f} m/s > 4.5 at {q} sim {t:.2f} phase={st['phase']}")
                for w in (0.2, 0.5):  # peak log: one line per excursion above 3.3, at its end
                    v = vs.get(w)
                    if v is None:
                        continue
                    pk = st["peaks"].get(w)
                    if v > 3.3:
                        st["peaks"][w] = (max(pk[0], v), pk[1]) if pk else (v, t)
                    elif pk:
                        out(f"SPEED_PEAK window={w}s peak={pk[0]:.2f} m/s from sim {pk[1]:.2f} to {t:.2f} phase={st['phase']}")
                        st["peaks"][w] = None
            altitude_rule(st, q, t, out, abort)
            if q[2] > 0.6:
                od = obstacle_dist(q, boxes)
                ad = actor_dist(q, actors, t)
                for cn, cv in actors.items():  # per car: min box distance and the old cylinder, side by side
                    if cv["class"] == "car":
                        b, c = car_box(q, cv, t), car_cyl(q, cv, t)
                        o = st["cars"].get(cn, (1e9, None, 1e9, None))
                        st["cars"][cn] = (min(o[0], b), (round(t, 2) if b < o[0] else o[1]), min(o[2], c), (round(t, 2) if c < o[2] else o[3]))
                st["minobs"] = min(st["minobs"], od)
                st["minact"] = min(st["minact"], ad)
                lim_abort, lim_log = dist_limits()
                for d, n in (od, ad):
                    if d < lim_abort:
                        abort("d" + str(n), f"distance {d:.2f} m to {n} < {lim_abort} at {q} sim {t:.2f} phase={st['phase']}")
                    elif d < lim_log and time.time() - st["near_logged"] >= 1.0:
                        st["near_logged"] = time.time()
                        out(f"NEAR distance {d:.2f} m to {n} (< {lim_log}, abort < {lim_abort}) at {q} sim {t:.2f} phase={st['phase']}")
            return

    node = Node()
    assert node.subscribe(Pose_V, "/world/vla_follow_lit_01/dynamic_pose/info", on_pose)
    out(f"START mode={mode} obstacles={len(boxes)} target={TARGET} at {person} wrong_target_m={WRONG_M} car_model=box{CAR_HALF}")
    rpos = 0
    first_obj_wall = None
    finding_done = False
    last_relay_check = 0.0
    last_summary = 0.0
    alive_seen = False
    while not stop_p.exists():
        now = time.time()
        if relay_p.exists():
            with open(relay_p) as f:
                f.seek(rpos)
                chunk = f.read()
            complete = chunk[:chunk.rfind("\n") + 1] if "\n" in chunk else ""
            rpos += len(complete)
            for line in complete.splitlines():
                try:
                    d = json.loads(line)
                except ValueError:
                    continue
                if d.get("k") == "s3b_step":
                    new = "laps" if d["step"].startswith("lap_") else "relay"
                    if new != st["phase"]:
                        out(f"PHASE {st['phase']} -> {new} ({d['step']})")
                        st["phase"] = new
                if IDLAD and d.get("k") == "IDENTITY_STATE" and d.get("t_meas") is not None:
                    st["idlad_tm"] = d["t_meas"]  # S12-17 W13: the last accepted measurement at the ladder's entry
                if d.get("k") != "objective" or not d.get("published"):
                    continue
                if first_obj_wall is None:
                    first_obj_wall = d["wall"]
                    if st["phase"] == "mission":
                        st["phase"] = "relay"
                    out(f"EVENT first objective epoch={d['epoch']} goal={d['goal']} drone={d['drone']}")
                if mode == "s3":
                    arm_t = arm_p.stat().st_mtime if arm_p.exists() else None
                    if arm_t is None or d["wall"] < arm_t:
                        abort("arm", f"objective before arming: {line[:200]}")
                    reason = d.get("reason", "")
                    if not d.get("hold") and IDLAD and "idlad_search" in reason:
                        # S12-17 W13 (S12-9 Z5b, scoring only): a search goal is judged against the target's truth at
                        # the time of its last accepted measurement, not now
                        a_ = actors[TARGET]
                        pm = actor_xy(a_["waypoints_t_x_y_z_yaw"], a_["period_s"], st.get("idlad_tm") or st["t"] or 0.0)
                        gh = math.hypot(d["goal"][0] - pm[0], d["goal"][1] - pm[1])
                        if gh > WRONG_M:
                            abort("search", f"search goal {d['goal']} is {gh:.1f} m from {TARGET} at its last measurement")
                    elif not d.get("hold") and IDLAD and ("idlad_" in reason or reason.startswith("unconfirmed_")):
                        pass  # Z5b: an UNCONFIRMED follow and the give-up return are judged by the clearance aborts only
                    elif not d.get("hold"):
                        pn = person_now()
                        gh = math.hypot(d["goal"][0] - pn[0], d["goal"][1] - pn[1])
                        if gh > WRONG_M:
                            abort("wrong", f"wrong target: follow goal {d['goal']} is {gh:.1f} m from {TARGET}")
        # supervisor 2026-11-12: findings name the current target; the 6 m / 60 s finding is for a person
        # target only (a followed car keeps moving), so it is dropped when the target is a car
        if (mode == "s3" and actors[TARGET].get("class") != "car" and first_obj_wall is not None
                and not finding_done and now - first_obj_wall >= 60.0 and st["q"]):
            pn = person_now()
            h = math.hypot(st["q"][0] - pn[0], st["q"][1] - pn[1])
            finding_done = True
            out(("FINDING not within 6 m" if h > 6.0 else "EVENT within 6 m") +
                f" of {TARGET} 60 s after the first objective: horizontal {h:.2f} m")
        try:
            with open(follow_p, "rb") as f:
                f.seek(max(0, follow_p.stat().st_size - 300000))
                tail = f.read().decode(errors="replace")
            al = [json.loads(x)["wall"] for x in tail.splitlines() if '"k": "alive"' in x]
            if al:
                alive_seen = True
                if now - al[-1] > 3.0:
                    abort("trk", f"tracker not alive (last alive {now - al[-1]:.1f} s ago)")
            elif alive_seen:
                abort("trk", "tracker not alive (no alive line)")
        except (OSError, ValueError):
            pass
        if alive_seen and now - last_relay_check >= 5.0:  # the relay starts after the tracker
            last_relay_check = now
            if container == "self":
                r = subprocess.run(["pgrep", "-f", "tools/vla_relay.py"], capture_output=True, text=True)
            else:
                r = subprocess.run(["docker", "exec", container, "pgrep", "-f", "vla_relay.py"],
                                   capture_output=True, text=True)
            if r.returncode != 0:
                abort("relay", "relay process not running")
        if not st["armed"] and arm_p.exists():
            st["armed"] = True
            out(f"EVENT armed (altitude rule active) sim={st['t']}")
        if now - last_summary >= 10.0 and st["q"]:
            last_summary = now
            out(f"STATUS sim={st['t']:.1f} q={tuple(round(v, 2) for v in st['q'])} phase={st['phase']} "
                f"minobs={st['minobs'][0]:.2f}({st['minobs'][1]}) minactor={st['minact'][0]:.2f}"
                f"({st['minact'][1]}) vmax={ {k: round(v, 2) for k, v in st['vmax'].items()} } poses={st['n']}"
                f" cars(box_min,at,cyl_min,at)={ {k: (round(v[0], 2), v[1], round(v[2], 2), v[3]) for k, v in st['cars'].items()} }"
                f" zmin_mission={st['zmin_mission']} zmin_armed={st['zmin_armed']}")
        time.sleep(0.5)
    out(f"END minobs={st['minobs']} minactor={st['minact']} vmax={st['vmax']} cars(box_min,at,cyl_min,at)={st['cars']}"
        f" zmin_mission={st['zmin_mission']} zmin_armed={st['zmin_armed']}")


if __name__ == "__main__":
    if sys.argv[1] == "--offline":
        offline(*sys.argv[2:5])
    elif sys.argv[1] == "--offline-altitude":
        offline_altitude(*sys.argv[2:4])
    else:
        live(*sys.argv[1:9])
