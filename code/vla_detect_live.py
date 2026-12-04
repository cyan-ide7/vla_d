"""PERCEPTION loop (host, detector venv): gz left RGB -> fine-tune detector -> UDP to the tracker.

Latest frame only (queue of 1; older frames dropped and counted). Each frame's detections
go to 127.0.0.1:47810 as JSON with the IMAGE stamp; also logged to <out>/detect_live.jsonl.
v8: after loading, the first WARMUP real frames are inferred and not sent (CUDA init and
cudnn autotune happen before takeoff); then <out>/detect_ready is written. Runs until
<out>/stop exists or <seconds> elapse.
Flight E controls (files in <out>, read every frame): `stride` (text "N": infer every Nth received
frame; default env STRIDE or 1) and `pause` (present: no inference at all, frames still drained).
Every inference logs wall start/end (sim time is mapped offline from the gz world-stats log).
Run:
  GZ_PARTITION=OMEN16:ubuntu GZ_IP=127.0.0.1 OMP_NUM_THREADS=2 nice -n 10 \
    ~/venvs/vla-detector-cu126/bin/python -I vla_detect_live.py <out_dir> <seconds>
"""
from __future__ import annotations

import json
import os
import queue
import resource
import socket
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("YOLO_AUTOINSTALL", "False")
os.environ.setdefault("OMP_NUM_THREADS", "2")
sys.path.append("/usr/lib/python3/dist-packages")  # gz python bindings
import numpy as np  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402
from gz.transport13 import Node  # noqa: E402

WORLD = os.environ.get("VLA_WORLD", "vla_follow_lit_01")
MODEL = "x500_lidar_3d_0"
TOPIC_IMG = f"/world/{WORLD}/model/{MODEL}/link/stereo_tof_link/sensor/stereo_left/image"
IMGSZ = int(os.environ.get("IMGSZ", "960"))
CONF = float(os.environ.get("CONF", "0.25"))
DEST = ("127.0.0.1", 47810)
WARMUP = int(os.environ.get("WARMUP", "20"))
# S12-4 U5 (T2r): HSV=1 adds an "hsv" list per box (152-d HSV descriptor of reports/s12_tracking_design.md §b, the
# bench's hsv_desc, 0.17 ms per crop on the CPU). Off (default): the record is byte-identical to before.
HSV = os.environ.get("HSV", "0") == "1"


def hsv_desc(bgr):
    """s12/reid/embed_det_hsv.py hsv_desc, unchanged: inner box, H18 x S8 chromatic + V8, Hellinger, L2."""
    import cv2
    h, w = bgr.shape[:2]
    c = bgr[int(0.05 * h):max(int(0.95 * h), int(0.05 * h) + 1), int(0.1 * w):max(int(0.9 * w), int(0.1 * w) + 1)]
    hsv = cv2.cvtColor(np.ascontiguousarray(c), cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(np.float32)
    chrom = hsv[(hsv[:, 1] > 40) & (hsv[:, 2] > 40)]
    h2 = np.histogram2d(chrom[:, 0], chrom[:, 1], bins=[18, 8], range=[[0, 180], [0, 256]])[0].ravel() if len(chrom) else np.zeros(144)
    v1 = np.histogram(hsv[:, 2], bins=8, range=(0, 256))[0].astype(np.float64)
    h2 = h2 / max(h2.sum(), 1) * (len(chrom) / max(len(hsv), 1)); v1 = v1 / max(v1.sum(), 1) * 0.5
    d = np.sqrt(np.r_[h2, v1]); return d / max(np.linalg.norm(d), 1e-9)

out_dir, seconds = Path(sys.argv[1]), float(sys.argv[2])
out_dir.mkdir(parents=True, exist_ok=True)
stats = {"received": 0, "dropped": 0, "processed": 0}
q: queue.Queue = queue.Queue(maxsize=1)
lock = threading.Lock()


def on_image(msg: Image) -> None:
    stats["received"] += 1
    item = (msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, msg.width, msg.height, msg.data, time.monotonic())
    with lock:
        try:
            q.get_nowait()
            stats["dropped"] += 1
        except queue.Empty:
            pass
        q.put_nowait(item)


import torch  # noqa: E402
torch.set_num_threads(2)
from ultralytics import YOLO  # noqa: E402
model = YOLO(os.environ.get("VLA_WEIGHTS", str(Path.home() / "Downloads/model_weights/full_finetune.pt")))
model.to("cuda")
t_loaded = time.time()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
node = Node()
assert node.subscribe(Image, TOPIC_IMG, on_image), TOPIC_IMG
log = open(out_dir / "detect_live.jsonl", "w", buffering=1)
lat = []
t_end = time.monotonic() + seconds
warm = 0
t_warm0 = time.time()
while warm < WARMUP and time.monotonic() < t_end:
    try:
        stamp, w, h, data, t_recv = q.get(timeout=1.0)
    except queue.Empty:
        continue
    t0 = time.perf_counter()
    model.predict(np.frombuffer(data, np.uint8).reshape(h, w, 3)[:, :, ::-1], imgsz=IMGSZ, conf=CONF, half=True, verbose=False)
    torch.cuda.synchronize()
    log.write(json.dumps({"k": "warmup", "i": warm, "stamp": round(stamp, 4), "ms": round((time.perf_counter() - t0) * 1000, 2),
                          "wall": round(time.time(), 3)}) + "\n")
    warm += 1
stats["t_loaded"], stats["t_warm_start"], stats["t_ready"] = t_loaded, t_warm0, time.time()
(out_dir / "detect_ready").write_text(json.dumps({"loaded": t_loaded, "warm_start": t_warm0, "ready": time.time(), "warmup": warm}))
stop_file = out_dir / "stop"
pause_file, stride_file = out_dir / "pause", out_dir / "stride"
stride_default = int(os.environ.get("STRIDE", "1"))
n_seen = 0
mode_prev = None
while time.monotonic() < t_end and not stop_file.exists():
    try:
        stamp, w, h, data, t_recv = q.get(timeout=1.0)
    except queue.Empty:
        continue
    try:
        stride = int(stride_file.read_text().strip()) if stride_file.exists() else stride_default
    except ValueError:
        stride = stride_default
    paused = pause_file.exists()
    mode = "pause" if paused else f"stride{stride}"
    if mode != mode_prev:
        log.write(json.dumps({"k": "mode", "mode": mode, "wall": round(time.time(), 3), "stamp": round(stamp, 4)}) + "\n")
        mode_prev = mode
    n_seen += 1
    if paused or (n_seen % stride) != 0:
        stats["skipped"] = stats.get("skipped", 0) + 1
        continue
    t_start_wall = time.time()
    rgb = np.frombuffer(data, np.uint8).reshape(h, w, 3)
    queue_age_ms = (time.monotonic() - t_recv) * 1000.0
    t0 = time.perf_counter()
    r = model.predict(rgb[:, :, ::-1], imgsz=IMGSZ, conf=CONF, half=True, verbose=False)[0]
    torch.cuda.synchronize()
    ms = (time.perf_counter() - t0) * 1000.0
    lat.append(ms)
    rec = {"k": "det", "stamp": round(stamp, 4), "wall": round(time.time(), 3), "t_start_wall": round(t_start_wall, 4),
           "t_end_wall": round(time.time(), 4), "stride": stride, "ms": round(ms, 2), "queue_age_ms": round(queue_age_ms, 2),
           "age_at_send_ms": round((time.monotonic() - t_recv) * 1000.0, 2),
           "det": [[r.names[int(b.cls)], round(float(b.conf), 3)] + [round(v, 1) for v in b.xyxy[0].tolist()]
                   for b in r.boxes]}
    if HSV:
        bgr = rgb[:, :, ::-1]
        hs = []
        for b in r.boxes:
            x1, y1, x2, y2 = [int(round(v)) for v in b.xyxy[0].tolist()]
            x1, y1 = max(0, x1), max(0, y1); x2, y2 = min(w, max(x2, x1 + 1)), min(h, max(y2, y1 + 1))
            hs.append([round(float(v), 4) for v in hsv_desc(bgr[y1:y2, x1:x2])])
        rec["hsv"] = hs
    try:
        sock.sendto(json.dumps(rec).encode(), DEST)
    except OSError:
        pass
    log.write(json.dumps(rec) + "\n")
    stats["processed"] += 1
node.unsubscribe(TOPIC_IMG)
log.close()
if lat:
    stats["latency_ms"] = {p: round(float(np.percentile(lat, p)), 2) for p in (50, 95, 99)}
stats["vram_max_alloc_mb"] = round(torch.cuda.max_memory_allocated() / 1e6, 1)
stats["rss_max_mb"] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1)
(out_dir / "detect_live_stats.json").write_text(json.dumps(stats, indent=1))
print(json.dumps(stats))
