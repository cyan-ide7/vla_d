"""E7 speed-ladder course (S12-5 STEP 3; reports/s11_design.md section 7; untracked, test only).

Reads the base world and truth and writes, with the same world NAME (scenario, canonical world and gz topics
unchanged), one variant per rung:
  vla_follow_lit_01_e7r3.sdf + targets_truth_e7r3.json   the 3 m/s rung: car at 2.5 m/s
The red car, from the S5 v2 start (59.66, 40.58) facing 14.9 deg (straight ahead of the s5shadow scenario's hover
heading), drives:
  1 accelerate      15 m straight, 0 -> v at 1.5 m/s^2
  2 arc R25         a moving arc left, radius 25 m, to heading 90 deg
  3 north           25 m north, then stops
  4 stop            8 s
  5 speed-up        25 m north, 0 -> v at 1.0 m/s^2
  6 arc R15         a moving arc left, radius 15 m, to heading 180 deg
  7 west            95 m west at v, then stopped for good
The blue car and the walking person are frozen as in the S5 variants (make_s5_world.py). Keyframes every 0.1 s with an
explicit t = 0 frame (gz Catmull-Rom between keyframes; the dense keyframes keep the spline on the arcs). The car's yaw
is the path heading. Truth files are SCORING ONLY (spec R2): `s5_segments` names the course segments for the analysis.
Usage: python3 make_e7_world.py [--speed 2.5] [--suffix e7r3]
"""
import argparse
import json
import math
import re
from pathlib import Path

here = Path(__file__).resolve().parent
T_START, T_END, DT = 120.0, 3000.0, 0.1
START, YAW0 = (59.66, 40.58), 0.2604187819813647  # START_V2 / YAW_V2 of make_s5_world.py
BLUE_FROZEN = (20.0, -1.8, math.pi)
PERSON_FROZEN = (30.0, -5.5, 0.0)


def path_pieces():
    """[(kind, length, name, (radius, turn))]: the course geometry, independent of speed."""
    turn1 = math.pi / 2 - YAW0
    return [("line", 15.0, "1 accelerate", None), ("arc", 25.0 * turn1, "2 arc R25", (25.0, turn1)),
            ("line", 25.0, "3 north", None), ("line", 25.0, "5 speed-up north", None),
            ("arc", 15.0 * math.pi / 2, "6 arc R15", (15.0, math.pi / 2)), ("line", 95.0, "7 west steady", None)]


def pose_at(s):
    """(x, y, yaw) at arc length s along the course."""
    x, y, h = START[0], START[1], YAW0
    for kind, length, _, arc in path_pieces():
        d = min(s, length)
        if kind == "line":
            x, y = x + d * math.cos(h), y + d * math.sin(h)
        else:
            r, turn = arc
            dh = turn * d / length
            cx, cy = x - r * math.sin(h), y + r * math.cos(h)  # centre to the left
            h2 = h + dh
            x, y, h = cx + r * math.sin(h2), cy - r * math.cos(h2), h2
        s -= d
        if s <= 1e-9:
            break
    return x, y, h


def profile(v):
    """[(t, s)] every DT: the speed profile along the course, and the named segments (name, t0, t1, s0, s1)."""
    L = [p[1] for p in path_pieces()]
    s_end = [sum(L[:k + 1]) for k in range(len(L))]
    out, segs = [], []
    t, s, speed = T_START, 0.0, 0.0
    stop_at = s_end[2]  # the end of "3 north"
    seg_bounds = [(0.0, s_end[0], "1 accelerate", 1.5), (s_end[0], s_end[1], "2 arc R25", None),
                  (s_end[1], s_end[2], "3 north", None)]
    out.append((t, s))
    for s0, s1, name, acc in seg_bounds:
        t0 = t
        while s < s1 - 1e-9:
            speed = min(v, speed + (acc or 99.0) * DT) if acc else v
            s = min(s1, s + speed * DT)
            t += DT
            out.append((t, s))
        segs.append((name, t0, t, s0, s1))
    speed = 0.0
    segs.append(("4 stop 8 s", t, t + 8.0, stop_at, stop_at))
    t += 8.0
    out.append((t, s))
    for s0, s1, name, acc in ((s_end[2], s_end[3], "5 speed-up north", 1.0), (s_end[3], s_end[4], "6 arc R15", None),
                              (s_end[4], s_end[5], "7 west steady", None)):
        t0 = t
        while s < s1 - 1e-9:
            speed = min(v, speed + acc * DT) if acc else v
            s = min(s1, s + speed * DT)
            t += DT
            out.append((t, s))
        segs.append((name, t0, t, s0, s1))
    segs.append(("stopped for good", t, T_END, s_end[5], s_end[5]))
    out.append((T_END, s))
    return out, segs


def traj(wps):
    return "".join(f"<waypoint><time>{t:.3f}</time><pose>{x:.3f} {y:.3f} 0.000 0 0 {a:.4f}</pose></waypoint>"
                   for t, x, y, a in wps)


def replace_traj(sdf, name, wps):
    m = re.search(rf'(<actor name="{name}">.*?<trajectory id="0" type="move">)(.*?)(</trajectory>)', sdf, re.S)
    assert m and sdf.count(f'<actor name="{name}">') == 1, name
    return sdf[:m.start(2)] + traj(wps) + sdf[m.end(2):]


def frozen(p):
    return [(0.0, p[0], p[1], p[2]), (T_END, p[0], p[1], p[2])]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=2.5)
    ap.add_argument("--suffix", default="e7r3")
    a = ap.parse_args()
    prof, segs = profile(a.speed)
    wps = [(0.0, START[0], START[1], YAW0)]
    for t, s in prof:
        x, y, h = pose_at(s)
        wps.append((t, x, y, h))
    base_sdf = (here / "vla_follow_lit_01.sdf").read_text()
    base_truth = json.loads((here / "targets_truth.json").read_text())
    sdf = replace_traj(base_sdf, "target_car_red", wps)
    sdf = replace_traj(sdf, "target_car_blue", frozen(BLUE_FROZEN))
    sdf = replace_traj(sdf, "target_person", frozen(PERSON_FROZEN))
    (here / f"vla_follow_lit_01_{a.suffix}.sdf").write_text(sdf)
    truth = json.loads(json.dumps(base_truth))
    truth["note"] += (f" E7 course {a.suffix} (make_e7_world.py): red car at {a.speed} m/s from {START};"
                      " blue car and walking person frozen.")
    truth["actors"]["target_car_red"] = {"class": "car", "colour": "red", "period_s": T_END,
                                         "waypoints_t_x_y_z_yaw": [[t, x, y, 0.0, h] for t, x, y, h in wps]}
    truth["actors"]["target_car_blue"] = {"class": "car", "colour": "blue", "period_s": T_END,
                                          "waypoints_t_x_y_z_yaw": [[t, x, y, 0.0, h] for t, x, y, h in frozen(BLUE_FROZEN)]}
    truth["actors"]["target_person"] = {"class": "person", "period_s": T_END,
                                        "waypoints_t_x_y_z_yaw": [[t, x, y, 0.0, h] for t, x, y, h in frozen(PERSON_FROZEN)]}
    truth["s5_segments"] = [{"name": n, "t0": round(t0, 2), "t1": round(t1, 2), "from": [round(c, 2) for c in pose_at(s0)[:2]],
                             "to": [round(c, 2) for c in pose_at(s1)[:2]]} for n, t0, t1, s0, s1 in segs]
    (here / f"targets_truth_{a.suffix}.json").write_text(json.dumps(truth, indent=1) + "\n")
    print(a.suffix, "waypoints", len(wps), "course", round(sum(p[1] for p in path_pieces()), 1), "m; segments:")
    for s in truth["s5_segments"]:
        print("  ", s)


if __name__ == "__main__":
    main()
