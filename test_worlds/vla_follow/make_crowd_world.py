"""City-street crowd world (S12-5 STEP 5; reports/s12_tracking_design.md section e; untracked, test only, LOCAL ASSETS).

Identities without a download: every new car / walker is a copy of a local model directory with a UNIQUE directory name,
UNIQUE texture file names, UNIQUE material names and a UNIQUE mesh file name (the S1 gotchas: one material name -> one
material; one texture file name -> one texture), the body texture recoloured with PIL:
  cars (copies of hatchback_red): car_darkred (value x0.70), car_orangered (hue +14 deg), car_maroon (hue -8 deg, value
    x0.55), car_redtwin (the red texture's exact pixels under a new file name: an identical look-alike)
  walkers (copies of person_walking): walker_1..walker_8, T-shirt hue per walker (6 distinct hues); walker_7 wears
    walker_1's T-shirt and walker_8 walker_2's, each with jeans of another brightness (near-identical pairs)
Placement, all in the open area north of the road, inside the S2 / s5shadow hover point's view ((50, 38), heading
~15 deg, field +-60 deg) and >= 8 m from it:
  target_car_red: the E7 rung-3 course (make_e7_world.py, 2.5 m/s from sim 120)
  car_redtwin: from (62, 49) east 24 m along y 49 at 2.5 m/s and back, looping (parallel to the target's first leg, 5 m)
  car_orangered: along y 56 from x 60 to 92 at 2.0 m/s and back, looping; car_darkred parked (66, 51), car_maroon
    parked (86, 40)
  walkers: walker_1/walker_2 cross the target's first leg (x 66 / x 71, y 36 <-> 48, 1.3 m/s, looping); walker_3..6
    walk alongside it (y 38 / 39.5 / 46.5 / 48, x 60 <-> 80, 1.2-1.5 m/s, looping); walker_7 / walker_8 stand at (76, 52)
    / (84, 47)
The blue car and the walking person of the base world are frozen as in the S5 variants. Keyframes every 0.1 s, explicit
t = 0, loops by the actor script. Truth targets_truth_crowd.json (SCORING ONLY, R2): every actor with class, period_s
and "identity_group" (target / look-alike / twin / walker / other).
Usage: python3 make_crowd_world.py [--variant b|c1|c2|c3]
S12-7 X1d variants c (each = variant b's actors, with car_redtwin re-planned; clearance check written BEFORE flying:
s12/s12_7/step1/crowd_c_clearance.py):
  c1  the identical twin PARKED NEARER the drone than the target at seed time, both in view: (54.0, 43.7) facing the
      target's heading (14.9 deg), ~7 m from the hover point (the target ~10 m).
  c2  the twin crosses IN FRONT of the target during the target's 8 s stop at (92.72, 93.60) (sim 150-158), east to west
      along y 98.51 (its body 1.5 m from the target's front bumper: 93.60 + 2.34 + 1.5 + 1.07), centre at x 92.72 at sim
      154.0, 2.5 m/s, from (125, 98.51) to (55, 98.51), parked before and after; the far side of the target from the drone.
  c3  a building C3W (x 74..86, y 104..120.5, 10 m high) west of the E7 north leg; after its stop the target drives north to
      (92.72, 126) (2.5 m/s to y 104, then 5.5 m/s), west along y 126 to (66, 126), south along x 66 to (66, 110) at 5.5 m/s
      and parks there for good (behind C3W
      from the north leg and the corner); the twin, parked at (60, 126) facing west (hidden behind C3W from the north leg),
      drives west along y 126 at 4.0 m/s from the moment the target starts south (its 1 s turn done): it emerges on the
      target's line, ahead of the target's coasted prediction.
S12-6 variant b (s12_crowd_t0b ABORT 1.97 m to car_redtwin: the target's left turn north at x ~80-90 cuts across the
twin's and orangered's shuttle lines, and the drone follows on the inside of the turn): car_redtwin shuttles x 60..72
(still parallel to the first leg, 5 m north), car_orangered x 60..78, walker_4 along y 37.5, walker_5 along y 47.5
and walker_6 x 60..74, walker_8 stands at
(88, 44) (outside the turn). Everything else as the default. Writes vla_follow_lit_01_crowd_b.sdf /
targets_truth_crowd_b.json; the default files are unchanged (byte-identical regeneration).
"""
import sys
import colorsys
import json
import math
import re
import shutil
from pathlib import Path

import numpy as np
from PIL import Image

here = Path(__file__).resolve().parent
M = here / "models"
DT, T_END = 0.1, 3000.0


def hsv_shift(img, dh_deg=0.0, vmul=1.0, only_red=True):
    a = np.asarray(img.convert("RGB")).astype(np.float32) / 255.0
    mx, mn = a.max(2), a.min(2)
    sat = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0)
    hue = np.zeros_like(mx)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    d = np.maximum(mx - mn, 1e-6)
    hue = np.where(mx == r, ((g - b) / d) % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) / 6.0
    sel = (sat > 0.35) & ((hue < 0.06) | (hue > 0.94)) if only_red else (sat > 0.15)
    hue2 = (hue + dh_deg / 360.0) % 1.0
    val2 = np.clip(mx * vmul, 0, 1)
    # back to RGB (vectorised HSV -> RGB)
    h6 = hue2 * 6; i = np.floor(h6).astype(int) % 6; f = h6 - np.floor(h6)
    p, q, t = val2 * (1 - sat), val2 * (1 - sat * f), val2 * (1 - sat * (1 - f))
    rgb = np.stack([np.choose(i, [val2, q, p, p, t, val2]), np.choose(i, [t, val2, val2, q, p, p]),
                    np.choose(i, [p, p, t, val2, val2, q])], -1)
    out = np.where(sel[..., None], rgb, a)
    return Image.fromarray((out * 255).round().astype(np.uint8))


def make_car(name, dh, vmul, exact=False):
    src, dst = M / "hatchback_red", M / name
    if dst.exists():
        shutil.rmtree(dst)
    (dst / "meshes").mkdir(parents=True)
    (dst / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version>'
                                      f'<sdf version="1.6">model.sdf</sdf><description>S12-5 crowd identity (local copy of '
                                      f'hatchback_red, CC0)</description></model>\n')
    tex = Image.open(src / "meshes/hatchback.png")
    (tex.copy() if exact else hsv_shift(tex, dh, vmul)).save(dst / f"meshes/{name}.png")
    mtl = (src / "meshes/hatchback.mtl").read_text()
    mtl = mtl.replace("newmtl Hatchback", f"newmtl Hatchback_{name}").replace("newmtl Wheels3", f"newmtl Wheels3_{name}")
    # the wheel texture the red model's .mtl names is not on disk (the blue copy keeps the same reference): kept as is
    mtl = mtl.replace("map_Ka hatchback.png", f"map_Ka {name}.png").replace("map_Kd hatchback.png", f"map_Kd {name}.png")
    (dst / f"meshes/{name}.mtl").write_text(mtl)
    obj = (src / "meshes/hatchback_metric.obj").read_text()
    obj = obj.replace("mtllib hatchback.mtl", f"mtllib {name}.mtl").replace("usemtl Hatchback\n", f"usemtl Hatchback_{name}\n")
    obj = obj.replace("usemtl Wheels3\n", f"usemtl Wheels3_{name}\n")
    (dst / f"meshes/{name}_metric.obj").write_text(obj)
    return f"model://{name}/meshes/{name}_metric.obj"


def make_walker(name, shirt_hue, jeans_v):
    src, dst = M / "person_walking", M / name
    if dst.exists():
        shutil.rmtree(dst)
    (dst / "meshes").mkdir(parents=True); (dst / "materials/textures").mkdir(parents=True)
    (dst / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version>'
                                      f'<sdf version="1.6">model.sdf</sdf><description>S12-5 crowd identity (local copy of '
                                      f'person_walking)</description></model>\n')
    dae = (src / "meshes/walking.dae").read_text()
    for f in sorted((src / "materials/textures").glob("*.png")):
        stem = f.stem
        new = f"{name}_{stem}"
        img = Image.open(f)
        if stem == "tshirt02_texture":
            a = np.asarray(img.convert("RGB")).astype(np.float32) / 255.0
            gray = a.mean(2, keepdims=True)
            r, g, b = colorsys.hsv_to_rgb(shirt_hue / 360.0, 0.85, 1.0)
            img = Image.fromarray((np.clip(gray * np.array([r, g, b]) * 1.3, 0, 1) * 255).astype(np.uint8))
        elif stem == "jeans_basic_diffuse":
            a = np.asarray(img.convert("RGB")).astype(np.float32)
            img = Image.fromarray(np.clip(a * jeans_v, 0, 255).astype(np.uint8))
        img.save(dst / f"materials/textures/{new}.png")
        dae = dae.replace(f"../materials/textures/{stem}.png", f"../materials/textures/{new}.png")
        dae = dae.replace(f"{stem}_png", f"{new}_png")
    dae = dae.replace('"v2_', f'"{name}_').replace('"#v2_', f'"#{name}_')
    (dst / f"meshes/{name}.dae").write_text(dae)
    return f"model://{name}/meshes/{name}.dae"


def legs_to_wps(start, legs, t0=0.0):
    """legs: [("go", (x, y), v) | ("stop", s)] -> 0.1 s keyframes (t, x, y, yaw), 1 s turns on the spot."""
    x, y = start; yaw = 0.0
    if legs and legs[0][0] == "go":
        yaw = math.atan2(legs[0][1][1] - y, legs[0][1][0] - x)
    out = [(0.0, x, y, yaw)]
    t = t0
    if t0 > 0:
        out.append((t0, x, y, yaw))
    for leg in legs:
        if leg[0] == "stop":
            t += leg[1]; out.append((t, x, y, yaw)); continue
        (nx, ny), v = leg[1], leg[2]
        ny_ = math.atan2(ny - y, nx - x)
        if abs(math.remainder(ny_ - yaw, 2 * math.pi)) > 1e-6:
            n = int(round(1.0 / DT)); da = math.remainder(ny_ - yaw, 2 * math.pi)
            for k in range(1, n + 1):
                out.append((t + k * DT, x, y, yaw + da * k / n))
            t += 1.0; yaw = ny_
        d = math.hypot(nx - x, ny - y); n = max(1, int(round(d / v / DT)))
        for k in range(1, n + 1):
            out.append((t + k * d / v / n, x + (nx - x) * k / n, y + (ny - y) * k / n, yaw))
        t += d / v; x, y = nx, ny
    return out


def smooth_path(points, radius, speeds, t0, accel=1.5, decel=3.0, dt=DT):
    """S12-7 c3: a polyline with every corner replaced by a moving arc of `radius`, flown with a speed profile that
    ramps between the per-leg cruise `speeds` at `accel` (and brakes to rest at the end at `decel`): no instant speed
    change and no turn on the spot, which a constant-velocity tracker cannot follow (s12_id_c3: the car restarted at
    2.5 m/s from rest and the track coasted in place). -> keyframes (t, x, y, yaw) every dt from t0, starting at rest."""
    P = [np.array(q, float) for q in points]
    samples, leg_of = [], []
    for k in range(len(P) - 1):
        a, b = P[k], P[k + 1]
        if k > 0:  # start after the previous fillet
            a = P[k] + radius * (b - P[k]) / np.linalg.norm(b - P[k])
        if k + 2 < len(P):
            b = P[k + 1] - radius * (P[k + 1] - P[k]) / np.linalg.norm(P[k + 1] - P[k])
        n = max(2, int(np.linalg.norm(b - a) / 0.05))
        for j in range(n):
            samples.append(a + (b - a) * j / n); leg_of.append(k)
        if k + 2 < len(P):  # quadratic Bezier fillet through the corner (close to a circular arc)
            c, d = P[k + 1], P[k + 1] + radius * (P[k + 2] - P[k + 1]) / np.linalg.norm(P[k + 2] - P[k + 1])
            for j in range(40):
                u = j / 40
                samples.append((1 - u) ** 2 * b + 2 * (1 - u) * u * c + u * u * d); leg_of.append(k)
    samples.append(P[-1]); leg_of.append(len(P) - 2)
    S = np.r_[0.0, np.cumsum([np.linalg.norm(samples[i + 1] - samples[i]) for i in range(len(samples) - 1)])]
    vmax = np.array([speeds[k] for k in leg_of])
    v = vmax.copy(); v[0] = 0.0
    for i in range(1, len(S)):  # forward: accelerate
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * accel * (S[i] - S[i - 1])))
    v[-1] = 0.0
    for i in range(len(S) - 2, -1, -1):  # backward: brake to rest at the end, and down to slower legs
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * decel * (S[i + 1] - S[i])))
    tt = [t0]
    for i in range(1, len(S)):
        tt.append(tt[-1] + (S[i] - S[i - 1]) / max(0.5 * (v[i] + v[i - 1]), 0.05))
    tt = np.array(tt)
    out = []
    for t in np.arange(t0, tt[-1], dt):
        i = int(np.clip(np.searchsorted(tt, t), 1, len(tt) - 1)); f = (t - tt[i - 1]) / max(tt[i] - tt[i - 1], 1e-9)
        q = samples[i - 1] + f * (samples[i] - samples[i - 1])
        dd = samples[min(i + 1, len(samples) - 1)] - samples[max(i - 2, 0)]
        out.append((round(float(t), 3), float(q[0]), float(q[1]), math.atan2(dd[1], dd[0])))
    out.append((round(float(tt[-1]), 3), float(P[-1][0]), float(P[-1][1]), out[-1][3]))
    return out


def back_and_forth(a, b, v):
    return legs_to_wps(a, [("go", b, v), ("go", a, v)])


def traj_xml(wps):
    return "".join(f"<waypoint><time>{t:.3f}</time><pose>{x:.3f} {y:.3f} 0.000 0 0 {a:.4f}</pose></waypoint>"
                   for t, x, y, a in wps)


def actor_xml(name, uri, wps):
    return (f'\n    <actor name="{name}">\n      <skin><filename>{uri}</filename><scale>1.0</scale></skin>\n'
            f'      <animation name="move"><filename>{uri}</filename><scale>1.0</scale><interpolate_x>true</interpolate_x>'
            f'</animation>\n      <script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start>\n'
            f'        <trajectory id="0" type="move">{traj_xml(wps)}</trajectory></script>\n    </actor>')


def frozen(p):
    return [(0.0, p[0], p[1], p[2]), (T_END, p[0], p[1], p[2])]


def replace_traj(sdf, name, wps):
    m = re.search(rf'(<actor name="{name}">.*?<trajectory id="0" type="move">)(.*?)(</trajectory>)', sdf, re.S)
    assert m and sdf.count(f'<actor name="{name}">') == 1, name
    return sdf[:m.start(2)] + traj_xml(wps) + sdf[m.end(2):]


# S12-18 W18 (reports/s12_18.md §2; S12-8 §2.7): world c4, the swap behind a narrow occluder. The target follows E7 to
# the end of its 8 s stop, drives north to y C4_Y, turns west (moving arc R 4 m) and brakes to rest at C4_STOP, behind
# the box C4W (6 m along the west leg, 2.2 m deep, 4 m high, just south of the leg: its shadow on the leg is a band) from the follow positions on the north leg. The twin (the target's
# exact texture) stands in view at seed time (C4_TWIN_SEED; farther from the hover point than the target, so the
# nearest rule seeds the target and the seed is ambiguous: look-alikes known), leaves at C4_TWIN_LEAVE along x 60 to its
# hide (C4_TWIN_HIDE, facing west, in the wall's shadow) and, C4_TWIN_DELAY s after the target vanishes behind the wall
# (C4_T_HIDDEN, from c4_check.py), drives out west along the target's line at 2.5 m/s and parks at C4_TWIN_END.
C4_Y, C4_STOP = 110.0, (81.0, 110.0)
C4_WALL = (83.0, 107.1, 6.0, 2.2, 4.0)  # centre x, y, size x, y, z: 6 m along the target's west leg, just south of it
C4_TWIN_SEED, C4_TWIN_LEAVE, C4_TWIN_HIDE, C4_TWIN_END = (66.0, 47.0), 95.0, (76.0, 110.0), (30.0, 110.0)
C4_T_HIDDEN, C4_TWIN_DELAY = None, 1.0
C4_TARGET = []


def c4_variant(target, cars):
    stop_end = max(w[0] for w in target if w[0] <= 160.0 and abs(w[1] - 92.72) < 0.01 and abs(w[2] - 93.599) < 0.01)
    head = [w for w in target if w[0] <= stop_end]
    tail = smooth_path([(head[-1][1], head[-1][2]), (92.72, C4_Y), C4_STOP], 4.0, [2.5, 2.5], stop_end)
    C4_TARGET[:] = head + [w for w in tail[1:] if w[0] > stop_end + 1e-9] + [(T_END, C4_STOP[0], C4_STOP[1], math.pi)]
    t_go = (C4_T_HIDDEN or 170.0) + C4_TWIN_DELAY
    a = legs_to_wps(C4_TWIN_SEED, [("go", (60.0, 52.0), 2.5), ("go", (60.0, C4_Y), 2.5), ("go", C4_TWIN_HIDE, 2.5),
                                    ("go", (C4_TWIN_HIDE[0] - 0.01, C4_TWIN_HIDE[1]), 0.5)], t0=C4_TWIN_LEAVE)
    a = [(0.0, C4_TWIN_SEED[0], C4_TWIN_SEED[1], math.radians(14.9))] + a[1:]
    assert a[-1][0] < t_go, (a[-1][0], t_go)
    b = smooth_path([C4_TWIN_HIDE, C4_TWIN_END], 4.0, [2.5], t_go)
    cars["car_redtwin"] = (cars["car_redtwin"][0], a + [(t_go, a[-1][1], a[-1][2], math.pi)] + b[1:] + [(T_END,) + b[-1][1:]], "twin")
    cx, cy, sx, sy, sz = C4_WALL
    return (f'\n    <model name="wall_C4W"><static>true</static><pose>{cx} {cy} {sz / 2} 0 0 0.0</pose>\n'
            f"      <link name=\"link\"><collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>\n"
            f"        <visual name=\"v\"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>\n"
            "          <material><ambient>0.6 0.55 0.5 1</ambient><diffuse>0.6 0.55 0.5 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>\n"
            "        </visual></link></model>")


def main():
    e7 = json.loads((here / "targets_truth_e7r3.json").read_text())["actors"]["target_car_red"]["waypoints_t_x_y_z_yaw"]
    target = [(w[0], w[1], w[2], w[4]) for w in e7]
    cars = {"car_darkred": (make_car("car_darkred", 0.0, 0.70), frozen((66.0, 51.0, 0.0)), "look-alike"),
            "car_orangered": (make_car("car_orangered", 14.0, 1.0), back_and_forth((60.0, 56.0), (92.0, 56.0), 2.0), "look-alike"),
            "car_maroon": (make_car("car_maroon", -8.0, 0.55), frozen((86.0, 40.0, math.pi / 2)), "look-alike"),
            "car_redtwin": (make_car("car_redtwin", 0, 1, exact=True), back_and_forth((62.0, 49.0), (86.0, 49.0), 2.5), "twin")}
    hues = [200, 120, 50, 280, 30, 160, 200, 120]
    jeans = [1.0, 1.0, 0.8, 1.2, 0.9, 1.1, 0.55, 1.5]
    paths = [back_and_forth((66.0, 36.0), (66.0, 48.0), 1.3), back_and_forth((71.0, 48.0), (71.0, 36.0), 1.3),
             back_and_forth((60.0, 38.0), (80.0, 38.0), 1.4), back_and_forth((80.0, 39.5), (60.0, 39.5), 1.2),
             back_and_forth((60.0, 46.5), (80.0, 46.5), 1.5), back_and_forth((80.0, 48.0), (60.0, 48.0), 1.3),
             frozen((76.0, 52.0, -math.pi / 2)), frozen((84.0, 47.0, math.pi))]
    walkers = {f"walker_{i + 1}": (make_walker(f"walker_{i + 1}", hues[i], jeans[i]), paths[i], "walker") for i in range(8)}
    variant = sys.argv[sys.argv.index("--variant") + 1] if "--variant" in sys.argv else ""
    assert variant in ("", "b", "c1", "c2", "c3", "c4"), variant
    variant_b = variant in ("b", "c1", "c2", "c3", "c4")
    if variant_b:
        cars["car_redtwin"] = (cars["car_redtwin"][0], back_and_forth((60.0, 49.0), (72.0, 49.0), 2.5), "twin")
        cars["car_orangered"] = (cars["car_orangered"][0], back_and_forth((60.0, 56.0), (78.0, 56.0), 2.0), "look-alike")
        for n, path in (("walker_4", back_and_forth((80.0, 37.5), (60.0, 37.5), 1.2)),
                        ("walker_5", back_and_forth((60.0, 47.5), (74.0, 47.5), 1.5)),
                        ("walker_6", back_and_forth((74.0, 48.0), (60.0, 48.0), 1.3)),
                        ("walker_8", frozen((88.0, 44.0, math.pi)))):
            walkers[n] = (walkers[n][0], path, "walker")
    extra_sdf = ""
    # S12-7: --delay S shifts the target's whole course S seconds later (an operator selection can take minutes; the
    # actors' scripts cannot wait for it). Files get the suffix _w<S>. Logistics only: the geometry is unchanged.
    delay = float(sys.argv[sys.argv.index("--delay") + 1]) if "--delay" in sys.argv else 0.0
    if delay > 0.0:
        target = [target[0]] + [(t + delay, x, y, a) for t, x, y, a in target[1:] if t + delay < T_END] + [(T_END,) + target[-1][1:]]
    if variant == "c1":
        cars["car_redtwin"] = (cars["car_redtwin"][0], frozen((54.0, 43.7, math.radians(14.9))), "twin")
    elif variant == "c2":
        y2, x_c, t_c, v2 = 93.60 + 2.34 + 1.5 + 1.07, 92.72, 154.0, 2.5
        t_go = t_c - (125.0 - x_c) / v2
        w2 = legs_to_wps((125.0, y2), [("go", (55.0, y2), v2)], t0=t_go)
        cars["car_redtwin"] = (cars["car_redtwin"][0], w2 + [(T_END,) + w2[-1][1:]], "twin")  # parked after: no loop
    elif variant == "c3":
        # the target: E7 up to the end of its stop, then north / west / south behind C3W, parked for good
        stop_end = max(w[0] for w in target if w[0] <= 160.0 and abs(w[1] - 92.72) < 0.01 and abs(w[2] - 93.599) < 0.01)
        head = [w for w in target if w[0] <= stop_end]
        # S12-7 (user decision 2026-11-18, "car speeds away first"; own fix after s12_id_c3): from the stop, accelerate
        # (1.5 m/s^2) north to 2.5 m/s, at y 104 on to 5.5 m/s (faster than the drone's 3 m/s cap), moving arcs of R 4 m
        # round C3W's corner (west) and down its west side (south), braking (3 m/s^2) to rest at (66, 110)
        tail = smooth_path([(head[-1][1], head[-1][2]), (92.72, 104.0), (92.72, 126.0), (66.0, 126.0), (66.0, 110.0)],
                           4.0, [2.5, 5.5, 5.5, 5.5], stop_end)
        target = head + [(t, x, y, a) for t, x, y, a in tail[1:] if t > stop_end + 1e-9] + [(T_END, 66.0, 110.0, -math.pi / 2)]
        # the twin goes when the target, at (66, 126), has finished its 1 s turn south
        # the twin goes when the target, out of its arc at (66, ~122), heads south
        t_south = min(t for t, x, y, a in target if t > stop_end and abs(x - 66.0) < 0.05 and y < 122.0)
        w3 = smooth_path([(60.0, 126.0), (20.0, 126.0)], 4.0, [4.0], t_south, accel=2.0)  # 4 m/s: within T2r's 0.5-2 ratio of 5.5
        # an explicit t = 0 keyframe (gz re-bases the first keyframe to t = 0) and parked after the run (no loop)
        cars["car_redtwin"] = (cars["car_redtwin"][0], [(0.0,) + w3[0][1:]] + w3 + [(T_END,) + w3[-1][1:]], "twin")
        extra_sdf = ('\n    <model name="building_C3W"><static>true</static><pose>80.0 112.25 5.0 0 0 0.0</pose>\n'
                     "      <link name=\"link\"><collision name='c'><geometry><box><size>12 16.5 10</size></box></geometry></collision>\n"
                     "        <visual name=\"v\"><geometry><box><size>12 16.5 10</size></box></geometry>\n"
                     "          <material><ambient>0.6 0.55 0.5 1</ambient><diffuse>0.6 0.55 0.5 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>\n"
                     "        </visual></link></model>")
    elif variant == "c4":
        extra_sdf = c4_variant(target, cars)
        target[:] = C4_TARGET
    suffix = {"": "", "b": "_b"}.get(variant, "_" + variant) + (f"_w{int(delay)}" if delay > 0.0 else "")
    sdf = (here / "vla_follow_lit_01.sdf").read_text()
    sdf = replace_traj(sdf, "target_car_red", target)
    sdf = replace_traj(sdf, "target_car_blue", frozen((20.0, -1.8, math.pi)))
    sdf = replace_traj(sdf, "target_person", frozen((30.0, -5.5, 0.0)))
    add = "".join(actor_xml(n, uri, w) for n, (uri, w, _) in {**cars, **walkers}.items()) + extra_sdf
    i = sdf.rindex("</world>")
    sdf = sdf[:i] + add + "\n  " + sdf[i:]
    (here / f"vla_follow_lit_01_crowd{suffix}.sdf").write_text(sdf)
    truth = json.loads((here / "targets_truth.json").read_text())
    truth["note"] += " Crowd variant (make_crowd_world.py): E7 rung-3 target, 4 car identities, 8 walkers (local assets)."
    truth["actors"]["target_car_red"] = {"class": "car", "colour": "red", "identity_group": "target", "period_s": T_END,
                                         "waypoints_t_x_y_z_yaw": [[t, x, y, 0.0, a] for t, x, y, a in target]}
    truth["actors"]["target_car_blue"]["waypoints_t_x_y_z_yaw"] = [[t, x, y, 0.0, a] for t, x, y, a in frozen((20.0, -1.8, math.pi))]
    truth["actors"]["target_person"]["waypoints_t_x_y_z_yaw"] = [[t, x, y, 0.0, a] for t, x, y, a in frozen((30.0, -5.5, 0.0))]
    for n, a in truth["actors"].items():
        a.setdefault("identity_group", "other")
        a["period_s"] = T_END
    for n, (uri, w, grp) in {**cars, **walkers}.items():
        truth["actors"][n] = {"class": "car" if n.startswith("car_") else "person", "identity_group": grp,
                              "period_s": round(w[-1][0], 3) if len(w) > 2 else T_END, "mesh": uri,
                              "waypoints_t_x_y_z_yaw": [[t, x, y, 0.0, a] for t, x, y, a in w]}
    (here / f"targets_truth_crowd{suffix}.json").write_text(json.dumps(truth, indent=1) + "\n")
    print("crowd world:", len(cars), "cars,", len(walkers), "walkers;", sum(len(w) for _, w, _ in {**cars, **walkers}.values()), "keyframes")


if __name__ == "__main__":
    main()
