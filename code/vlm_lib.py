"""S6 VLM brain: shared logic (no model code here). Command -> target spec, the detector-match rule, the
caption verdict rule. Used by vlm_bench.py (offline) and vlm_brain.py (host process).

Target spec chain (logged): the noun maps to a fine-tune class -> 'finetune'; else the stock yolov8s-worldv2 with
the free-text noun -> 'worldv2'; else (no detector box at all for it) 'florence_only' (no objective: the tracker
needs detector boxes; reported, never flown)."""
import re

FINETUNE_CLASSES = ("pedestrian", "people", "bicycle", "car", "van", "truck", "tricycle", "awning-tricycle", "bus", "motor")
NOUN_TO_FT = {
    "person": "pedestrian", "pedestrian": "pedestrian", "man": "pedestrian", "woman": "pedestrian", "human": "pedestrian",
    "walker": "pedestrian", "people": "people", "car": "car", "hatchback": "car", "sedan": "car", "vehicle": "car",
    "van": "van", "truck": "truck", "lorry": "truck", "bus": "bus", "bicycle": "bicycle", "bike": "bicycle",
    "motorcycle": "motor", "motorbike": "motor", "scooter": "motor", "tricycle": "tricycle",
}
# detector classes accepted as a match for each fine-tune class (the live tracker already merges car/van)
FT_MATCH = {"car": ("car", "van"), "van": ("car", "van"), "pedestrian": ("pedestrian", "people"), "people": ("pedestrian", "people")}
COLOURS = ("red", "blue", "green", "white", "black", "yellow", "grey", "gray", "silver", "orange", "brown", "purple", "pink")
# caption synonyms per fine-tune class (the verdict rule looks for one of them in a tight-crop caption)
CAPTION_NOUNS = {
    "car": ("car", "hatchback", "vehicle", "suv", "sedan", "minivan", "van", "toy car"),
    "van": ("van", "car", "vehicle", "minivan"),
    "pedestrian": ("person", "man", "woman", "people", "boy", "girl", "figure", "human", "pedestrian", "statue"),
    "truck": ("truck", "lorry", "pickup"),
}
STOP_WORDS = ("follow", "track", "the", "a", "an", "that", "this", "please", "go", "to", "after", "chase")


def parse_command(cmd):
    """'follow the red car' -> {'phrase': 'the red car', 'colour': 'red', 'noun': 'car', 'ft_class': 'car',
    'source': 'finetune'}; outside the fine-tune classes -> source 'worldv2' with the free-text noun."""
    words = [w for w in re.findall(r"[a-z\-]+", cmd.lower())]
    content = [w for w in words if w not in STOP_WORDS]
    colour = next((w for w in content if w in COLOURS), None)
    nouns = [w for w in content if w not in COLOURS]
    noun = nouns[-1] if nouns else ""
    ft = NOUN_TO_FT.get(noun)
    phrase = " ".join(["the"] + ([colour] if colour else []) + nouns) if nouns else cmd
    return {"command": cmd, "phrase": phrase, "colour": colour, "noun": noun, "ft_class": ft,
            "source": "finetune" if ft else "worldv2", "worldv2_text": None if ft else " ".join(nouns)}


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


def match_detection(grounded_boxes, det_boxes, accept_classes, thr=0.5):
    """The brief's start rule: a grounded box must overlap a detector box of the target class with IoU >= thr.
    det_boxes: [[cls, conf, x1, y1, x2, y2], ...]. -> (best_iou, det or None) over all grounded boxes."""
    best = (0.0, None)
    for g in grounded_boxes:
        for d in det_boxes:
            if accept_classes and d[0] not in accept_classes:
                continue
            v = iou(g, d[2:6])
            if v > best[0]:
                best = (v, d)
    return best if best[0] >= thr else (best[0], None)


def caption_verdict(caption, spec):
    """Identity verdict from a tight-crop caption: positive iff a noun synonym of the target class is present and,
    when the command names a colour, that colour word is present and no OTHER colour word precedes the noun.
    -> 'positive' | 'negative'. (Captions are short, e.g. 'a red car parked on the side of a road'.)"""
    c = " " + re.sub(r"[^a-z ]", " ", caption.lower()) + " "
    cls = spec.get("ft_class") or "car"
    nouns = CAPTION_NOUNS.get(cls, (spec.get("noun") or "",))
    has_noun = any(f" {n} " in c or f" {n}s " in c for n in nouns)
    if not has_noun:
        return "negative"
    col = spec.get("colour")
    if not col:
        return "positive"
    if f" {col} " not in c:
        return "negative"
    others = [w for w in COLOURS if w != col and f" {w} " in c and not (col in ("grey", "gray") and w in ("grey", "gray"))]
    return "negative" if others and min(c.index(f" {w} ") for w in others) < c.index(f" {col} ") else "positive"


def tight_crop(box, w, h, margin=0.10, min_px=24):
    """The tight crop used for captions: the box plus 10 % of its size on each side, at least min_px wide/high."""
    x1, y1, x2, y2 = box
    bw, bh = max(x2 - x1, min_px), max(y2 - y1, min_px)
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    hw, hh = bw * (0.5 + margin), bh * (0.5 + margin)
    return (int(max(0, cx - hw)), int(max(0, cy - hh)), int(min(w, cx + hw)), int(min(h, cy + hh)))
