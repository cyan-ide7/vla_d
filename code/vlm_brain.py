"""S6 VLM brain (host process, VLM venv; ASYNC: motion never waits for it). Florence-2-base FP16, pinned revision,
HF offline. Takes the camera frames itself (gz left RGB, the detector's topic; ring buffer by image stamp).

Protocol (UDP JSON, localhost): the tracker -> brain 47814, brain -> the tracker 47813.
  tracker -> {"k": "ground_req", "stamp": s, "dets": [[cls, conf, x1, y1, x2, y2], ...]}   while it has no target
  brain   -> {"k": "seed", "stamp": s, "box": [..], "cls": c, "match_iou": v, "spec": {...}}  start rule met
             {"k": "no_target", "stamp": s, "why": ...}                                        not met: retry later
  tracker -> {"k": "verify_req", "id": n, "stamp": s, "box": [..], "why": "acquired|reacquired|periodic"}
  brain   -> {"k": "verdict", "id": n, "stamp": s, "verdict": "positive|negative", "caption": ...}
A late or missing answer changes nothing: the tracker keeps its provisional track until a NEGATIVE verdict arrives.
S12-7 (X1) SEED_AMBIG=1 (default ON; 0 = the S6 seed rule, unchanged): a ground_req is answered by seed_ambig.seed_candidates
(detector boxes of the class whose HSV colour matches the colour word AND whose tight-crop caption names it): 1 candidate
grounded -> seed; 0 -> no_target; >= 2 -> {"k": "ambiguous_seed", "stamp", "candidates": [...]} with each candidate's crop
saved in <log_dir>/cands/. Row 5 (ROW5 in the tracker): {"k": "cap_req", "id", "stamp", "box", "why"} -> a tight-crop
caption {"k": "caption", ...} (logged by the tracker; it never drops the track).
Only the newest ground_req is served; verify requests are served oldest first, after a pending ground_req.
Usage: HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 ~/venvs/vla-vlm-cu126/bin/python -I vlm_brain.py <log_dir> "<command>" [seconds]"""
import json, os, socket, sys, threading, time
from collections import OrderedDict
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, torch
from PIL import Image as PImage
import vlm_lib as V
import seed_ambig as SA
from transformers import AutoProcessor, Florence2ForConditionalGeneration
sys.path.append("/usr/lib/python3/dist-packages")  # gz python bindings only (system scipy there breaks the venv's)
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
sys.path.remove("/usr/lib/python3/dist-packages")

log_dir, command = Path(sys.argv[1]), sys.argv[2]
seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 2400.0
log_dir.mkdir(parents=True, exist_ok=True)
log = open(log_dir / "brain.jsonl", "a", buffering=1)
def w(**k):
    k.setdefault("wall", round(time.time(), 3)); log.write(json.dumps(k) + "\n")
spec = V.parse_command(command)
chain = (["finetune:" + spec["ft_class"]] if spec["source"] == "finetune" else
         ["finetune:none", "worldv2:" + str(spec["worldv2_text"]) + " (not loaded in flight: no detector boxes -> florence_only)", "florence_only -> no target"])
w(k="spec", spec=spec, chain=chain)
ACCEPT = V.FT_MATCH.get(spec["ft_class"], (spec["ft_class"],)) if spec["ft_class"] else ()
REPO, REV = "florence-community/Florence-2-base", "00921df66db728a9ceb750f5eca43e5c203a2051"
proc = AutoProcessor.from_pretrained(REPO, revision=REV)
model = Florence2ForConditionalGeneration.from_pretrained(REPO, revision=REV, torch_dtype=torch.float16).to("cuda").eval()
BEAMS = int(os.environ.get("VLM_BEAMS", "3"))
SEED_AMBIG = os.environ.get("SEED_AMBIG", "1") == "1"

def run(task, img, text=""):
    inputs = proc(text=task + text, images=img, return_tensors="pt").to("cuda", torch.float16)
    t0 = time.perf_counter()
    with torch.no_grad():
        ids = model.generate(input_ids=inputs["input_ids"], pixel_values=inputs["pixel_values"], max_new_tokens=64,
                             num_beams=BEAMS, do_sample=False)
    torch.cuda.synchronize()
    return proc.post_process_generation(proc.batch_decode(ids, skip_special_tokens=False)[0], task=task, image_size=img.size), (time.perf_counter() - t0) * 1000

for _ in range(3):
    run("<CAPTION_TO_PHRASE_GROUNDING>", PImage.new("RGB", (1280, 960)), spec["phrase"])
w(k="ready", gpu_alloc_mb=round(torch.cuda.memory_allocated() / 1e6, 1), beams=BEAMS)

# ---------------- frames (gz), the same topic as the detector
WORLD, MODEL = "vla_follow_lit_01", "x500_lidar_3d_0"
TOPIC = f"/world/{WORLD}/model/{MODEL}/link/stereo_tof_link/sensor/stereo_left/image"
frames, flock = OrderedDict(), threading.Lock()
def on_img(msg):
    s = round(msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, 3)
    with flock:
        frames[s] = (msg.width, msg.height, msg.data, time.time())
        while len(frames) > 60:  # ~8 s at 7.5 Hz
            frames.popitem(last=False)
node = Node()
assert node.subscribe(Image, TOPIC, on_img)
def frame(s):
    with flock:
        f = frames.get(round(s, 3))
    if f is None:
        return None
    wdt, hgt, data, _ = f
    return PImage.fromarray(np.frombuffer(data, np.uint8).reshape(hgt, wdt, 3))

# ---------------- requests
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); rx.bind(("127.0.0.1", 47814)); rx.setblocking(False)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); TRACKER = ("127.0.0.1", 47813)
send = lambda m: tx.sendto(json.dumps(m).encode(), TRACKER)
ground_req, verify_q, gap_req = None, [], None
if os.environ.get("VLM_PERFRAME", "0") == "1":
    # S6 hover load test: Florence grounding of the command phrase on EVERY new camera frame (the newest one;
    # frames that arrive during a call are counted as skipped). Nothing is sent to the tracker.
    last, t_end = None, time.time() + seconds
    while time.time() < t_end and not (log_dir / "stop").exists():
        with flock:
            newest = next(reversed(frames)) if frames else None
            skipped = sum(1 for k in frames if last is not None and last < k < newest) if newest is not None else 0
            rx_wall = frames[newest][3] if newest is not None else None
        if newest is None or newest == last:
            time.sleep(0.003); continue
        img = frame(newest)
        a = time.time()
        out, ms = run("<CAPTION_TO_PHRASE_GROUNDING>", img, spec["phrase"])
        w(k="perframe", stamp=newest, ms=round(ms, 1), wait_ms=round((a - rx_wall) * 1000, 1), skipped=skipped,
          n_boxes=len(out["<CAPTION_TO_PHRASE_GROUNDING>"]["bboxes"]))
        last = newest
    w(k="end"); sys.exit(0)
t_end = time.time() + seconds
while time.time() < t_end and not (log_dir / "stop").exists():
    while True:
        try:
            m = json.loads(rx.recvfrom(65536)[0]); m["_rx"] = time.time()
        except BlockingIOError:
            break
        if m.get("k") == "ground_req":
            ground_req = m
        elif m.get("k") == "verify_req":
            verify_q.append(m)
        elif m.get("k") == "gap_req":
            gap_req = m
        elif m.get("k") == "cap_req":
            verify_q.append(m)
    if ground_req is not None:
        m, ground_req = ground_req, None
        img = frame(m["stamp"])
        if img is None:
            w(k="no_frame", req="ground", stamp=m["stamp"]); continue
        out, ms = run("<CAPTION_TO_PHRASE_GROUNDING>", img, spec["phrase"])
        boxes = out["<CAPTION_TO_PHRASE_GROUNDING>"]["bboxes"]
        if SEED_AMBIG and ACCEPT:
            t0 = time.perf_counter()
            arr = np.asarray(img)
            sa = SA.seed_candidates(arr, m.get("dets", []), spec, boxes,
                                    lambda crop: run("<CAPTION>", PImage.fromarray(crop))[0]["<CAPTION>"], ACCEPT)
            sa_ms = (time.perf_counter() - t0) * 1000 + ms
            if sa["decision"] == "seed":
                md = sa["seed"]; mi = max(V.iou(g, md[2:6]) for g in boxes)
                r = {"k": "seed", "stamp": m["stamp"], "box": md[2:6], "cls": md[0], "match_iou": round(mi, 3),
                     "spec_phrase": spec["phrase"], "rule": "seed_ambig_single"}
            elif sa["decision"] == "ambiguous":
                cdir = log_dir / "cands"; cdir.mkdir(exist_ok=True)
                cl = []
                for k, c in enumerate(sa["candidates"]):
                    f = cdir / f"{m['stamp']:011.3f}_{k}.jpg"
                    img.crop(V.tight_crop(c["box"], *img.size)).save(f, quality=95)
                    cl.append({**c, "crop": str(f)})
                r = {"k": "ambiguous_seed", "stamp": m["stamp"], "candidates": cl, "spec_phrase": spec["phrase"]}
            else:
                r = {"k": "no_target", "stamp": m["stamp"], "why": "seed_ambig_" + sa["why"]}
            send(r)
            w(**r, req="ground", ms=round(sa_ms, 1), age_ms=round((time.time() - m["_rx"]) * 1000, 1),
              boxes=[[round(v, 1) for v in b] for b in boxes], checked=sa["checked"])
            continue
        mi, md = V.match_detection(boxes, m.get("dets", []), ACCEPT) if ACCEPT else (0.0, None)
        if md is not None:
            r = {"k": "seed", "stamp": m["stamp"], "box": md[2:6], "cls": md[0], "match_iou": round(mi, 3), "spec_phrase": spec["phrase"]}
        else:
            r = {"k": "no_target", "stamp": m["stamp"], "why": f"best_match_iou{mi:.2f}" if ACCEPT else "florence_only"}
        send(r)
        w(**r, req="ground", ms=round(ms, 1), age_ms=round((time.time() - m["_rx"]) * 1000, 1), boxes=[[round(v, 1) for v in b] for b in boxes])
        continue
    if verify_q:
        m = verify_q.pop(0)
        img = frame(m["stamp"])
        if img is None:
            w(k="no_frame", req="verify", stamp=m["stamp"], id=m.get("id")); continue
        crop = img.crop(V.tight_crop(m["box"], *img.size))
        out, ms = run("<CAPTION>", crop)
        cap = out["<CAPTION>"]
        if m.get("k") == "cap_req":  # row 5: a candidate's caption, logged by the tracker (never a veto)
            r = {"k": "caption", "id": m.get("id"), "stamp": m["stamp"], "caption": cap, "box": m["box"],
                 "names_colour": SA.caption_names(cap, spec["colour"]) if spec.get("colour") else None, "why": m.get("why")}
            send(r)
            w(**r, req="cap", ms=round(ms, 1), age_ms=round((time.time() - m["_rx"]) * 1000, 1))
            continue
        r = {"k": "verdict", "id": m.get("id"), "stamp": m["stamp"], "verdict": V.caption_verdict(cap, spec), "caption": cap, "why": m.get("why")}
        send(r)
        w(**r, req="verify", ms=round(ms, 1), age_ms=round((time.time() - m["_rx"]) * 1000, 1), box=m["box"])
        continue
    if gap_req is not None:  # S7 gap-fill: the lowest priority (after a target search and identity checks)
        m, gap_req = gap_req, None
        img = frame(m["stamp"])
        if img is None:
            w(k="no_frame", req="gap", stamp=m["stamp"]); send({"k": "gap", "stamp": m["stamp"], "boxes": []}); continue
        out, ms = run("<CAPTION_TO_PHRASE_GROUNDING>", img, spec["phrase"])
        boxes = [[round(v, 1) for v in b] for b in out["<CAPTION_TO_PHRASE_GROUNDING>"]["bboxes"]]
        send({"k": "gap", "stamp": m["stamp"], "boxes": boxes})
        w(k="gap", req="gap", stamp=m["stamp"], ms=round(ms, 1), age_ms=round((time.time() - m["_rx"]) * 1000, 1), boxes=boxes)
        continue
    time.sleep(0.005)
w(k="end")
