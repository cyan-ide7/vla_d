#!/usr/bin/env python3
"""S10 live camera viewer (user approval 2026-11-13 (3): the user watches flights). DISPLAY ONLY.

A separate host process. It reads, never writes, anything the flight uses:
- the camera frames from the same gz topic the detector reads (throttled by gz transport to VIEW_HZ, 4 Hz);
- tails of the flight's own logs: detections (detect_live.jsonl), the tracker (follow_live.jsonl: accepted box,
  state ACQUIRING / TRACKING / COASTING / REACQUIRING / LOST), the VLM brain's verdicts (brain/brain.jsonl), the
  relay's policy decisions (relay_live.jsonl: rule, why), the planner's own height (mppi/mppi_track.jsonl, planner
  frame) and the terrain / floor (ros_drone_nav.log: VERTICAL_TERRAIN, VERTICAL_SAFETY_STATE).
It publishes nothing, opens no socket for sending, and holds no lock any flight process takes; it draws with
OpenCV on the CPU (no GPU work beyond the window). Its own CPU is logged every 10 s to <out>/viewer_cpu.csv
(process CPU seconds / wall seconds); target < 0.1 core.
Usage: python3 vla_viewer.py <recording live dir> <relay_live.jsonl> <scratch run dir S> [out dir]
"""
import json
import os
import re
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node, SubscribeOptions

VIEW_HZ = float(os.environ.get("VIEW_HZ", "4"))
SCALE = float(os.environ.get("VIEW_SCALE", "0.5"))
WORLD = os.environ.get("VLA_WORLD", "vla_follow_lit_01")
TOPIC = f"/world/{WORLD}/model/x500_lidar_3d_0/link/stereo_tof_link/sensor/stereo_left/image"
FLOOR_ABOVE_TERRAIN_M = 2.25

live, relay_path, S = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
out = Path(sys.argv[4]) if len(sys.argv) > 4 else S
STATE_COLOURS = {"TRACKING": (0, 200, 0), "COASTING": (0, 200, 255), "REACQUIRING": (0, 140, 255),
                 "ACQUIRING": (255, 200, 0), "LOST": (0, 0, 255)}


class Tail:
    """New complete lines of a file that may not exist yet; reads only what was appended."""

    def __init__(self, path: Path, from_end: bool = False):
        self.path, self.pos, self.buf, self.from_end = path, None, b"", from_end

    def lines(self):
        try:
            with open(self.path, "rb") as f:
                if self.pos is None:
                    f.seek(0, os.SEEK_END)
                    self.pos = f.tell() if self.from_end else 0
                f.seek(self.pos)
                data = f.read(1 << 20)
                self.pos += len(data)
        except OSError:
            return []
        self.buf += data
        *done, self.buf = self.buf.split(b"\n")
        return [d.decode("utf-8", "ignore") for d in done]


def last_line(path: Path, size: int = 4096):
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            end = f.tell()
            f.seek(max(0, end - size))
            parts = f.read().split(b"\n")
        for p in reversed(parts):
            if p.strip():
                return p.decode("utf-8", "ignore")
    except OSError:
        pass
    return None


frame = {"img": None, "stamp": None}
lock = threading.Lock()


def on_image(msg: Image) -> None:
    # The latest frame only; decoding happens in the draw loop at VIEW_HZ.
    with lock:
        frame["img"] = (msg.width, msg.height, msg.data)
        frame["stamp"] = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9


node = Node()
opts = SubscribeOptions()
opts.msgs_per_sec = int(max(1, VIEW_HZ))
assert node.subscribe(Image, TOPIC, on_image, opts), TOPIC

det_t, trk_t = Tail(live / "detect_live.jsonl", True), Tail(live / "follow_live.jsonl", True)
brain_t, relay_t = Tail(live / "brain" / "brain.jsonl", True), Tail(relay_path, True)
ros_t = None
st = {"dets": [], "det_stamp": None, "track_box": None, "track_cls": None, "state": "-", "track_stamp": None,
      "verdict": "-", "rule": "-", "why": "", "z": None, "terrain": None, "floor": None, "terrain_src": "-"}
cpu_log = open(out / "viewer_cpu.csv", "a")
cpu_log.write("wall,cpu_s,wall_s,cores\n")
t0_wall, t0_cpu, last_cpu_log = time.time(), time.process_time(), time.time()
run_dir = None
cv2.namedWindow("VLA follow (display only)", cv2.WINDOW_AUTOSIZE)
period = 1.0 / VIEW_HZ
while True:
    tick = time.time()
    for line in det_t.lines():
        if '"k": "det"' in line:
            d = json.loads(line)
            st["dets"], st["det_stamp"] = d.get("det", []), d.get("stamp")
    for line in trk_t.lines():
        if '"k": "meas"' in line:
            d = json.loads(line)
            st["state"], st["track_cls"], st["track_stamp"] = d.get("state", st["state"]), d.get("cls"), d.get("stamp")
            acc = d.get("accepted")
            st["track_box"] = acc[2] if acc and len(acc) > 2 else None
        elif '"k": "transition"' in line or '"k": "est"' in line:
            d = json.loads(line)
            st["state"] = d.get("state", d.get("to", st["state"]))
    for line in brain_t.lines():
        if '"k": "verdict"' in line:
            d = json.loads(line)
            st["verdict"] = f'{d.get("verdict")} ({d.get("why")}, {d.get("ms", 0):.0f} ms)'
    for line in relay_t.lines():
        if '"k": "policy"' in line:
            d = json.loads(line)
            st["rule"], st["why"] = d.get("rule", "-"), d.get("why", "")
    if run_dir is None and (S / "run_dir").exists():
        run_dir = Path((S / "run_dir").read_text().strip())
        ros_t = Tail(run_dir / "ros_drone_nav.log", True)
    if run_dir is not None:
        ll = last_line(run_dir / "mppi" / "mppi_track.jsonl")
        if ll and '"p"' in ll:
            try:
                st["z"] = json.loads(ll)["p"][2]
            except (ValueError, KeyError, IndexError):
                pass
        for line in ros_t.lines():
            if "VERTICAL_TERRAIN " in line:
                m = re.search(r"z=(\S+) source=(\S+)", line)
                if m:
                    z = float(m.group(1))
                    st["terrain"], st["terrain_src"] = (None if np.isnan(z) else z), m.group(2)
            elif "VERTICAL_SAFETY_STATE" in line:
                m = re.search(r"floor=(\S+)", line)
                if m:
                    st["floor"] = float(m.group(1))
    with lock:
        img = frame["img"]
        stamp = frame["stamp"]
    if img is not None:
        w, h, data = img
        a = np.frombuffer(data, np.uint8)
        a = a.reshape(h, w, -1)[:, :, :3] if a.size >= w * h * 3 else a.reshape(h, w)
        view = cv2.resize(cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if a.ndim == 3 else cv2.cvtColor(a, cv2.COLOR_GRAY2BGR),
                          None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
        for cls, conf, x1, y1, x2, y2 in st["dets"]:
            cv2.rectangle(view, (int(x1 * SCALE), int(y1 * SCALE)), (int(x2 * SCALE), int(y2 * SCALE)), (180, 180, 180), 1)
            cv2.putText(view, f"{cls} {conf:.2f}", (int(x1 * SCALE), max(10, int(y1 * SCALE) - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 180, 180), 1)
        colour = STATE_COLOURS.get(st["state"], (255, 255, 255))
        if st["track_box"] and st["state"] == "TRACKING":
            x1, y1, x2, y2 = st["track_box"]
            cv2.rectangle(view, (int(x1 * SCALE), int(y1 * SCALE)), (int(x2 * SCALE), int(y2 * SCALE)), colour, 2)
        floor = st["floor"] if st["terrain"] is None else st["terrain"] + FLOOR_ABOVE_TERRAIN_M
        rows = [
            (f"TRACK {st['state']}  cls={st['track_cls'] or '-'}", colour),
            (f"VLM   {st['verdict']}", (255, 255, 255)),
            (f"RELAY {st['rule']}  {st['why'][:48]}", (255, 255, 255)),
            (f"HEIGHT {st['z']:.2f} m (planner)" if st["z"] is not None else "HEIGHT -", (255, 255, 255)),
            (f"FLOOR {floor:.2f} m  terrain {st['terrain_src']}" if floor is not None else "FLOOR -", (255, 255, 255)),
            (f"frame {stamp:.1f} s  dets {st['det_stamp'] or 0:.1f} s  display only", (160, 160, 160)),
        ]
        cv2.rectangle(view, (0, 0), (view.shape[1], 14 * len(rows) + 6), (0, 0, 0), -1)
        for i, (text, c) in enumerate(rows):
            cv2.putText(view, text, (4, 14 * (i + 1)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, c, 1)
        cv2.imshow("VLA follow (display only)", view)
    key = cv2.waitKey(1)
    if key in (ord("q"), 27) or (live / "stop").exists() and (live / "stop").stat().st_mtime > t0_wall:
        break
    now = time.time()
    if now - last_cpu_log >= 10.0:
        cpu, wall = time.process_time() - t0_cpu, now - t0_wall
        cpu_log.write(f"{now:.1f},{cpu:.2f},{wall:.1f},{cpu / wall:.3f}\n")
        cpu_log.flush()
        last_cpu_log = now
    time.sleep(max(0.0, period - (time.time() - tick)))
cpu, wall = time.process_time() - t0_cpu, time.time() - t0_wall
cpu_log.write(f"{time.time():.1f},{cpu:.2f},{wall:.1f},{cpu / max(wall, 1e-6):.3f}\n")
cpu_log.close()
cv2.destroyAllWindows()
