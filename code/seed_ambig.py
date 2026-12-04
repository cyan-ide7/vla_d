"""S12-7 STEP 1b (X1): the seed's candidate rule, shared by the live brain (vlm_brain.py, SEED_AMBIG=1) and the unit tests
on recorded frames (s12/s12_7/step1/test_seed_ambig.py). No truth, no world names (spec R2, I5).

"Follow the red car" when several cars fit. Today the brain grounds the phrase, and the seed is whichever grounded box
overlaps a detector box best (vlm_lib.match_detection): with several red cars in view Florence-2 returns a box for each
of them (s12_crowd_t0b / t0c: 3 boxes, each matching a detector box at IoU >= 0.83), and the largest-IoU pair wins, so the
choice between them is not a decision of the system. Here:

  candidates = detector boxes of the commanded class (vlm_lib.FT_MATCH) whose HSV colour matches the colour word
               (colour_word.matches: chromatic share >= 0.10 and the word's hue share >= 0.50, from the S12 bench).
               S12-8 Y1f: the caption NEVER removes an HSV-matching box from the candidates. (S12-7 also required the
               tight-crop caption to name the colour: a target whose caption had no colour word was dropped, and a
               second reddish car whose caption said "red" became the single candidate, seeded with no ambiguity.)
               Every candidate's tight-crop Florence-2 caption is still computed and logged (caption, caption_ok).
  exactly 1  -> seed it, if a grounded box overlaps it at IoU >= 0.5 (today's start rule), else keep looking;
  0          -> keep looking (today's behaviour);
  2 or more  -> AMBIGUOUS_SEED: list the candidates; no seed; the operator selects.

Without a colour word in the command every detector box of the class is a candidate (no colour test, no caption test).
A colour word without a hue band (white, black, grey, ...) has no HSV test: there the caption test decides (as before)."""
import re

import numpy as np

import colour_word as CW
import vlm_lib as V


def caption_names(caption, colour):
    c = " " + re.sub(r"[^a-z ]", " ", caption.lower()) + " "
    return f" {colour} " in c


def seed_candidates(img_rgb, dets, spec, grounded_boxes, caption_fn, accept=None):
    """img_rgb: HxWx3 uint8 RGB array (the frame); dets: [[cls, conf, x1, y1, x2, y2], ...] (the detector's, the frame of
    the request); caption_fn(crop_rgb_array) -> caption (Florence '<CAPTION>' on the tight crop, vlm_lib.tight_crop).
    -> {"decision": "seed"|"none"|"ambiguous", "why": str, "seed": det or None, "candidates": [...], "checked": [...]}
    Each checked entry: index (in dets), box, conf, hsv stats, hsv_ok, caption (or None when the HSV test failed:
    no caption is computed for it), caption_ok, grounded_iou (best IoU with a grounded box), candidate."""
    accept = accept if accept is not None else V.FT_MATCH.get(spec["ft_class"], (spec["ft_class"],))
    colour = spec.get("colour")
    h, w = img_rgb.shape[:2]
    checked = []
    for i, d in enumerate(dets):
        if accept and d[0] not in accept:
            continue
        x1, y1, x2, y2 = (int(round(v)) for v in d[2:6])
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w, max(x2, x1 + 1)), min(h, max(y2, y1 + 1))
        st = CW.colour_stats_rgb(img_rgb[y1:y2, x1:x2]) if colour else None
        hsv_res = CW.matches(st, colour) if colour else None
        hue_band = hsv_res is not None  # False for a colour word without a hue band (white, black, grey, ...)
        hsv_ok = bool(hsv_res) if hue_band else True
        cap = None
        cap_ok = hsv_ok if not colour else False
        if colour and hsv_ok:
            cx1, cy1, cx2, cy2 = V.tight_crop(d[2:6], w, h)
            cap = caption_fn(np.ascontiguousarray(img_rgb[cy1:cy2, cx1:cx2]))
            cap_ok = caption_names(cap, colour)
        gi = max((V.iou(g, d[2:6]) for g in grounded_boxes), default=0.0)
        # S12-8 Y1f: with a hue band the HSV test alone decides (the caption is logged, never a veto); without one the
        # caption is the only colour test left.
        candidate = hsv_ok if (not colour or hue_band) else bool(hsv_ok and cap_ok)
        checked.append({"index": i, "box": [round(float(v), 1) for v in d[2:6]], "conf": d[1], "hsv": st, "hsv_ok": hsv_ok,
                        "caption": cap, "caption_ok": cap_ok, "grounded_iou": round(float(gi), 3),
                        "candidate": bool(candidate)})
    cands = [c for c in checked if c["candidate"]]
    if not cands:
        return {"decision": "none", "why": "no_candidate", "seed": None, "candidates": [], "checked": checked}
    if len(cands) == 1:
        c = cands[0]
        if c["grounded_iou"] >= 0.5:
            return {"decision": "seed", "why": "single_candidate", "seed": dets[c["index"]], "candidates": cands,
                    "checked": checked}
        return {"decision": "none", "why": f"single_candidate_not_grounded_iou{c['grounded_iou']:.2f}", "seed": None,
                "candidates": cands, "checked": checked}
    return {"decision": "ambiguous", "why": f"{len(cands)}_candidates", "seed": None, "candidates": cands,
            "checked": checked}
