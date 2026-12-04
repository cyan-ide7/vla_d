"""S12-7 STEP 1b: the colour-word test on a box crop (HSV), shared by the offline facts, the bench threshold derivation
and the live brain (vlm_brain.py SEED_AMBIG; the VLM venv has no OpenCV, so the HSV conversion is numpy here and equals
OpenCV's 8-bit COLOR_RGB2HSV on the bench crops, checked by check_hsv.py). Pixels: the bench's inner box (hsv_desc: 10 %
off each side, 5 % top/bottom) and its chromatic mask (S > 40 and V > 40 of 255; H 0..180 as OpenCV).
colour_stats_rgb(rgb uint8 HxWx3) -> {chroma: chromatic share of the inner box, <word>: share of the CHROMATIC pixels
whose hue lies in the word's band, hue_med, val_med, sat_med}. Bands (OpenCV half-degrees): red H <= 10 or H >= 170
(+-20 deg), orange 11..22, yellow 23..34, green 35..85, blue 86..130, purple 131..169.
matches(stats, word): chroma >= CHROMA_MIN and share[word] >= SHARE_MIN. Thresholds from the S12 bench crops
(derive_thresholds.txt: red car 813 crops red share p1 0.736, chroma p1 0.171; the other 1555 crops red share max 0.352):
CHROMA_MIN 0.10, SHARE_MIN 0.50 -> red car 813/813, others 0/1555; blue cars as 'blue' 172/172. A colour word without a
hue band (white, black, grey, silver, brown, pink) -> None (no HSV test)."""
import numpy as np

BANDS = {"red": ((0, 10), (170, 180)), "orange": ((11, 22),), "yellow": ((23, 34),), "green": ((35, 85),),
         "blue": ((86, 130),), "purple": ((131, 169),)}
CHROMA_MIN = 0.10
SHARE_MIN = 0.50


def rgb_to_hsv_cv(rgb):
    """OpenCV's 8-bit RGB2HSV in numpy: H 0..180, S, V 0..255 (uint8 rounding as cv2)."""
    a = rgb.reshape(-1, 3).astype(np.float64)
    r, g, b = a[:, 0], a[:, 1], a[:, 2]
    v = a.max(1); mn = a.min(1); diff = v - mn
    s = np.where(v > 0, diff * 255.0 / np.where(v > 0, v, 1.0), 0.0)
    d = np.where(diff > 0, diff, 1.0)
    h = np.where(v == r, 60.0 * (g - b) / d, np.where(v == g, 120.0 + 60.0 * (b - r) / d, 240.0 + 60.0 * (r - g) / d))
    h = np.where(diff > 0, h, 0.0)
    h = np.where(h < 0, h + 360.0, h)
    out = np.stack([np.clip(np.round(h / 2.0), 0, 180), np.clip(np.round(s), 0, 255), v], 1)
    return out.astype(np.float32)


def inner(img):
    h, w = img.shape[:2]
    return img[int(0.05 * h):max(int(0.95 * h), int(0.05 * h) + 1), int(0.1 * w):max(int(0.9 * w), int(0.1 * w) + 1)]


def colour_stats_rgb(rgb):
    hsv = rgb_to_hsv_cv(np.ascontiguousarray(inner(np.asarray(rgb, np.uint8))))
    ch = hsv[(hsv[:, 1] > 40) & (hsv[:, 2] > 40)]
    out = {"chroma": round(len(ch) / max(len(hsv), 1), 4), "n_px": int(len(hsv))}
    for word, bands in BANDS.items():
        m = np.zeros(len(ch), bool)
        for lo, hi in bands:
            m |= (ch[:, 0] >= lo) & (ch[:, 0] <= hi)
        out[word] = round(float(m.mean()) if len(ch) else 0.0, 4)
    out["hue_med"] = round(float(np.median(ch[:, 0])), 1) if len(ch) else None
    out["val_med"] = round(float(np.median(ch[:, 2])), 1) if len(ch) else None
    out["sat_med"] = round(float(np.median(ch[:, 1])), 1) if len(ch) else None
    return out


def colour_stats(bgr):
    """BGR input (OpenCV images)."""
    return colour_stats_rgb(np.asarray(bgr)[:, :, ::-1])


def matches(stats, word, chroma_min=None, share_min=None):
    if word not in BANDS:
        return None
    cm = CHROMA_MIN if chroma_min is None else chroma_min
    sm = SHARE_MIN if share_min is None else share_min
    return stats["chroma"] >= cm and stats[word] >= sm
