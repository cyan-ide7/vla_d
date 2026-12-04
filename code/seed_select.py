"""S12-7 STEP 1b (X1): AMBIGUOUS_SEED on the tracker side (vla_follow_live.py, BRAIN=1 and SEED_AMBIG=1). No truth, no
world names (spec R2, I5).

When the brain reports two or more candidates for the commanded phrase, nothing is seeded and no estimate goes to the
relay (it holds; before any seed it has never taken control, so it publishes nothing). Each candidate gets a track of its
own (vla_track.Track, the commanded class's configuration) so that its identity is kept by position while the operator
decides: every processed frame's class candidates are assigned to these tracks greedily by Mahalanobis distance (each
detection to at most one track, inside each track's own gate). The operator's selection file <live>/select holds
"<index>" (a listed candidate) or "nearest" (the candidate nearest the camera AT THE DECLARATION, i.e. the distances
listed). The selected candidate's track becomes the commanded track; the others are dropped. No timeout guess: without a
selection the hold lasts until the flight ends. Never selected from truth (R2).

S12-8 Y5a (the user's decision D3, 2026-11-19): SEED_RULE=nearest = the operator's STANDING rule, applied by the tracker at
the declaration without waiting for the file: the candidate nearest the camera at the declaration (as the file's
"nearest"), logged SEED_SELECTED with rule=standing_nearest. SEED_RULE empty (default) = wait for the file, unchanged."""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

import numpy as np


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


class SeedAmbiguity:
    def __init__(self, new_track, live_dir: Path, log_fn, rule: str = ""):
        self.new_track, self.live, self.log = new_track, Path(live_dir), log_fn
        self.rule = (rule or "").strip().lower()
        if self.rule not in ("", "nearest"):
            raise ValueError(f"SEED_RULE must be empty or 'nearest', not {rule!r}")
        self.active = None  # {"stamp", "cands": [...], "tracks": {index: Track}}
        self.n_decl = 0

    # ---------------------------------------------------------------- declaration
    def declare(self, msg, frame, cam_xy, now):
        """msg: the brain's {"k": "ambiguous_seed", "stamp", "candidates": [{index, box, caption, hsv, grounded_iou,
        crop}]}; frame: the tracker's recent entry (stamp, dets, cands) for that stamp. Returns the listed record or None
        (the frame's measurements are gone)."""
        if frame is None:
            return None
        listed, tracks = [], {}
        for k, c in enumerate(msg["candidates"]):
            m = max(frame[2], key=lambda q: _iou(q.box, c["box"]), default=None)
            if m is None or _iou(m.box, c["box"]) < 0.9:
                listed.append({"index": k, "box": c["box"], "world": None, "dist_m": None, "caption": c.get("caption"),
                               "crop": c.get("crop"), "hsv_red": (c.get("hsv") or {}).get("red"), "measured": False})
                continue
            tr = self.new_track()
            tr.offer([m], calm=False)
            tr._seed_last_meas = (m.stamp, list(m.box))  # (stamp, box) of its last measurement: the identity check's crop
            tracks[k] = tr
            d = math.hypot(m.position[0] - cam_xy[0], m.position[1] - cam_xy[1])
            listed.append({"index": k, "box": [round(float(v), 1) for v in c["box"]],
                           "world": [round(float(v), 2) for v in m.position[:3]], "dist_m": round(d, 2),
                           "caption": c.get("caption"), "crop": c.get("crop"), "hsv_red": (c.get("hsv") or {}).get("red"),
                           "measured": True})
        self.n_decl += 1
        self.active = {"stamp": msg["stamp"], "cands": listed, "tracks": tracks, "declared_now": now, "n": self.n_decl}
        rec = {"ev": "AMBIGUOUS_SEED", "n": self.n_decl, "stamp": msg["stamp"], "now": now, "candidates": listed}
        self.log(**rec)
        (self.live / "ambiguous_seed.json").write_text(json.dumps({**rec, "wall": round(time.time(), 3),
                                                                    "select_file": str(self.live / "select")}, indent=1))
        return rec

    # ---------------------------------------------------------------- identity while waiting
    def offer(self, cands, cam_xy):
        """One processed frame's class candidates: greedy assignment by Mahalanobis d2 inside each track's gate."""
        if self.active is None or not cands or not self.active["tracks"]:
            return
        pairs = []
        for k, tr in self.active["tracks"].items():
            if tr.state.name == "LOST" or cands[0].stamp < tr.t:
                continue
            x, P = tr.predict_to(cands[0].stamp)
            H = np.zeros((3, 6)); H[:, 0:3] = np.eye(3)
            for j, m in enumerate(cands):
                S = H @ P @ H.T + m.cov
                r = m.position - H @ x
                d2 = float(r @ np.linalg.solve(S, r))
                if tr.state.name == "REACQUIRING":
                    ok = float(np.linalg.norm(r[:2])) <= max(3.0, tr.gate_radius(cands[0].stamp))
                else:
                    ok = d2 <= tr.cfg.gate_chi2
                if ok:
                    pairs.append((d2, k, j))
        used_t, used_m = set(), set()
        for d2, k, j in sorted(pairs):
            if k in used_t or j in used_m:
                continue
            used_t.add(k); used_m.add(j)
            tr = self.active["tracks"][k]
            if tr.offer([cands[j]], calm=False, cam_xy=cam_xy) is not None:
                tr._seed_last_meas = (cands[j].stamp, list(cands[j].box))

    def step(self, now):
        if self.active is not None:
            for tr in self.active["tracks"].values():
                tr.step(now)

    # ---------------------------------------------------------------- the operator's selection
    def poll_selection(self, now):
        """-> (track, record) when <live>/select holds a valid choice, else None. The file is renamed after use."""
        if self.active is None:
            return None
        if self.rule == "nearest":
            txt, source = "nearest", "standing_nearest"  # the operator's standing rule, applied at the declaration
        else:
            f = self.live / "select"
            if not f.exists():
                return None
            txt, source = f.read_text().strip().lower(), "operator_file"
            f.rename(self.live / f"select.used.{self.active['n']}")
        cands = self.active["cands"]
        if txt == "nearest":
            meas = [c for c in cands if c["dist_m"] is not None]
            pick = min(meas, key=lambda c: c["dist_m"])["index"] if meas else None
        else:
            try:
                pick = int(txt)
            except ValueError:
                pick = None
        if pick is None or pick not in self.active["tracks"]:
            self.log(ev="select_invalid", text=txt, now=now, valid=sorted(self.active["tracks"]))
            return None
        tr = self.active["tracks"][pick]
        x = tr.x[0:3].round(3).tolist()
        rec = {"ev": "seed_selected", "rule": source, "text": txt, "index": pick, "now": now, "state": tr.state.name, "x": x,
               "declared_stamp": self.active["stamp"], "wait_s": round(now - self.active["declared_now"], 2)}
        self.log(**rec)
        self.active = None
        (self.live / "ambiguous_seed.json").rename(self.live / f"ambiguous_seed.done.{rec['index']}.{self.n_decl}.json")
        return tr, rec
