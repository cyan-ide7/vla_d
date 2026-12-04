"""Host-side gz capture for the VLA follow tests.

Modes:
  record <out_dir> <seconds>
      Left RGB -> JPEG q95 (every frame) + raw PNG for the first 100 frames, written by a
      writer thread (bounded queue; drops are counted, never silent). Drone true pose from
      /world/<w>/dynamic_pose/info -> poses.csv (SCORING ONLY, spec R2).
  capture <out_dir> <seconds>
      Subscribe + decode only, latest frame only, nothing written: the capture-cost phase.
  infer <out_dir> <seconds>
      Latest frame only (queue of 1, older frames dropped and counted) -> detector on the GPU.
      No image is saved in the hot path. Per-frame latency and detections -> JSONL.

Run with nice, threads capped:
  GZ_PARTITION=OMEN16:ubuntu GZ_IP=127.0.0.1 OMP_NUM_THREADS=2 nice -n 10 \
    ~/venvs/vla-detector-cu126/bin/python -I vla_host_capture.py <mode> <out_dir> <seconds>
"""
from __future__ import annotations

import csv
import json
import os
import queue
import resource
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("YOLO_AUTOINSTALL", "False")
os.environ.setdefault("OMP_NUM_THREADS", "2")
sys.path.append("/usr/lib/python3/dist-packages")  # gz python bindings
import numpy as np  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402

WORLD = "vla_follow_lit_01"
MODEL = "x500_lidar_3d_0"
TOPIC_IMG = f"/world/{WORLD}/model/{MODEL}/link/stereo_tof_link/sensor/stereo_left/image"
TOPIC_POSE = f"/world/{WORLD}/dynamic_pose/info"

mode, out_dir, seconds = sys.argv[1], Path(sys.argv[2]), float(sys.argv[3])
out_dir.mkdir(parents=True, exist_ok=True)
stats = {"received": 0, "dropped": 0, "written": 0, "poses": 0}
lock = threading.Lock()


def stamp_of(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9


# ---- pose recording (record mode only) ----
pose_rows: list = []


def on_pose(msg: Pose_V) -> None:
    for p in msg.pose:
        if p.name == MODEL:
            pose_rows.append((stamp_of(msg), p.position.x, p.position.y, p.position.z,
                              p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z))
            stats["poses"] += 1
            return


# ---- image handling ----
if mode == "record":
    q: queue.Queue = queue.Queue(maxsize=8)
else:
    q = queue.Queue(maxsize=1)  # latest frame only


def on_image(msg: Image) -> None:
    stats["received"] += 1
    item = (stamp_of(msg), msg.width, msg.height, msg.data, time.monotonic())
    if mode == "record":
        try:
            q.put_nowait(item)
        except queue.Full:
            stats["dropped"] += 1
        return
    # latest-wins: replace whatever is waiting
    with lock:
        try:
            q.get_nowait()
            stats["dropped"] += 1
        except queue.Empty:
            pass
        q.put_nowait(item)


node = Node()
assert node.subscribe(Image, TOPIC_IMG, on_image), TOPIC_IMG
if mode == "record":
    assert node.subscribe(Pose_V, TOPIC_POSE, on_pose), TOPIC_POSE

t_end = time.monotonic() + seconds
frames_csv = []
lat = []

if mode == "record":
    import cv2  # noqa: E402
    stop_file = Path(os.environ["STOP_FILE"]) if os.environ.get("STOP_FILE") else None
    while (time.monotonic() < t_end and not (stop_file and stop_file.exists())) or not q.empty():
        try:
            stamp, w, h, data, _ = q.get(timeout=1.0)
        except queue.Empty:
            continue
        bgr = cv2.cvtColor(np.frombuffer(data, np.uint8).reshape(h, w, 3), cv2.COLOR_RGB2BGR)
        name = f"{stamp:011.3f}"
        cv2.imwrite(str(out_dir / f"left_{name}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
        if stats["written"] < 100:
            cv2.imwrite(str(out_dir / f"left_{name}.png"), bgr)
        frames_csv.append((stamp, f"left_{name}.jpg"))
        stats["written"] += 1
        if time.monotonic() > t_end + 10 or (stop_file and stop_file.exists() and q.empty()):
            break
elif mode == "capture":
    while time.monotonic() < t_end:
        try:
            stamp, w, h, data, _ = q.get(timeout=1.0)
        except queue.Empty:
            continue
        _ = np.frombuffer(data, np.uint8).reshape(h, w, 3)  # decode cost only, no copy
        stats["written"] += 1
elif mode == "infer":
    import torch  # noqa: E402
    torch.set_num_threads(2)
    from ultralytics import YOLO  # noqa: E402
    weights = os.environ.get("VLA_WEIGHTS", str(Path.home() / "Downloads/model_weights/full_finetune.pt"))
    classes = os.environ.get("VLA_CLASSES")
    model = YOLO(weights)
    if classes:
        model.set_classes(classes.split(","))
    model.to("cuda")
    model.predict(np.zeros((960, 1280, 3), np.uint8), imgsz=640, half=True, verbose=False)
    log = open(out_dir / "infer.jsonl", "w")
    while time.monotonic() < t_end:
        try:
            stamp, w, h, data, t_recv = q.get(timeout=1.0)
        except queue.Empty:
            continue
        rgb = np.frombuffer(data, np.uint8).reshape(h, w, 3)
        queue_age_ms = (time.monotonic() - t_recv) * 1000.0
        t0 = time.perf_counter()
        r = model.predict(rgb[:, :, ::-1], imgsz=640, conf=0.25, half=True, verbose=False)[0]
        torch.cuda.synchronize()
        ms = (time.perf_counter() - t0) * 1000.0
        lat.append(ms)
        log.write(json.dumps({"stamp": stamp, "ms": round(ms, 2),
                              "queue_age_ms": round(queue_age_ms, 2),
                              "det": [[r.names[int(b.cls)], round(float(b.conf), 3)] + [round(v, 1) for v in b.xyxy[0].tolist()]
                                      for b in r.boxes]}) + "\n")
        stats["written"] += 1
    log.close()
    stats["vram_max_alloc_mb"] = round(torch.cuda.max_memory_allocated() / 1e6, 1)

node.unsubscribe(TOPIC_IMG)
if mode == "record":
    node.unsubscribe(TOPIC_POSE)
    with open(out_dir / "poses.csv", "w", newline="") as f:
        csv.writer(f).writerows([("stamp", "x", "y", "z", "qw", "qx", "qy", "qz")] + pose_rows)
    with open(out_dir / "frames.csv", "w", newline="") as f:
        csv.writer(f).writerows([("stamp", "file")] + frames_csv)
if lat:
    stats["latency_ms"] = {p: round(float(np.percentile(lat, p)), 2) for p in (50, 95, 99)}
    stats["latency_ms"]["max"] = round(max(lat), 2)
stats["rss_max_mb"] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1)
stats["mode"] = mode
(out_dir / f"{mode}_stats.json").write_text(json.dumps(stats, indent=1))
print(json.dumps(stats))
