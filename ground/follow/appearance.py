"""Body appearance for re-identification: what someone is wearing, as a small colour signature.

Faces name people, but only when they face the camera and are close. Clothes are visible from every side
and much further away, so the tracker uses them to:
  - not swap two people who cross paths (a red shirt can't suddenly become a blue one), and
  - recognise the SAME person when they come back from behind the couch or out of frame.

Signature = hue/saturation/value histograms of the torso band and the legs band of the person box (centre
part only, to keep the background out), square-rooted so a dot product is the Bhattacharyya similarity:
1.0 = same colours, ~0 = nothing in common. Cheap (no model), works on any frame.

Kept in memory for the session only, never saved: it's what someone wore today, not who they are.
"""

from __future__ import annotations

import numpy as np

H_BINS, S_BINS, V_BINS = 12, 3, 3
BANDS = ((0.18, 0.50), (0.55, 0.92))         # torso, legs (fractions of box height)
X_KEEP = (0.25, 0.75)                         # middle half of the box width: less background


def bgr_to_hsv(img: np.ndarray) -> np.ndarray:
    """OpenCV-style HSV (H 0..180, S and V 0..255) in numpy, so the sim needs no OpenCV."""
    f = img.astype(np.float32) / 255.0
    b, g, r = f[..., 0], f[..., 1], f[..., 2]
    v = f.max(axis=-1)
    mn = f.min(axis=-1)
    d = v - mn
    s = np.where(v > 0, d / np.maximum(v, 1e-9), 0.0)
    h = np.zeros_like(v)
    nz = d > 1e-9
    rm = nz & (v == r)
    gm = nz & (v == g) & ~rm
    bm = nz & ~rm & ~gm
    h[rm] = ((g - b)[rm] / d[rm]) % 6
    h[gm] = (b - r)[gm] / d[gm] + 2
    h[bm] = (r - g)[bm] / d[bm] + 4
    return np.stack([h * 30.0, s * 255.0, v * 255.0], axis=-1)


def _hist(hsv: np.ndarray) -> np.ndarray:
    px = hsv.reshape(-1, 3)
    if len(px) == 0:
        return np.zeros(H_BINS * S_BINS * V_BINS, np.float32)
    h = np.minimum((px[:, 0] / 180.0 * H_BINS).astype(int), H_BINS - 1)
    s = np.minimum((px[:, 1] / 256.0 * S_BINS).astype(int), S_BINS - 1)
    v = np.minimum((px[:, 2] / 256.0 * V_BINS).astype(int), V_BINS - 1)
    h = np.where(s == 0, 0, h)                # greys/black/white: hue is meaningless, pool it
    idx = (h * S_BINS + s) * V_BINS + v
    out = np.bincount(idx, minlength=H_BINS * S_BINS * V_BINS).astype(np.float32)
    return out / out.sum()


def signature_from_hsv_bands(bands: list[np.ndarray]) -> np.ndarray:
    v = np.sqrt(np.concatenate([_hist(b) for b in bands]))
    n = np.linalg.norm(v)
    return (v / n).astype(np.float32) if n > 0 else v


def signature(frame: np.ndarray, det) -> np.ndarray | None:
    """Colour signature of one person box in a BGR frame (None if the box is too small to say)."""
    H, W = frame.shape[:2]
    x0 = int((det.x + det.w * X_KEEP[0]) * W)
    x1 = int((det.x + det.w * X_KEEP[1]) * W)
    if x1 - x0 < 4:
        return None
    bands = []
    for a, b in BANDS:
        y0, y1 = int((det.y + det.h * a) * H), int((det.y + det.h * b) * H)
        y0, y1 = max(0, y0), min(H, y1)
        if y1 - y0 < 4:
            return None
        crop = frame[y0:y1, max(0, x0):min(W, x1)]
        bands.append(bgr_to_hsv(crop[:: max(1, crop.shape[0] // 24), :: max(1, crop.shape[1] // 16)]))
    return signature_from_hsv_bands(bands)


def signature_from_colours(shirt_bgr, pants_bgr, rng: np.random.Generator | None = None,
                           noise: float = 18.0) -> np.ndarray:
    """What `signature` would see for someone in these clothes (with lighting noise): for the sim."""
    rng = rng or np.random.default_rng()
    bands = []
    for colour in (shirt_bgr, pants_bgr):
        patch = np.clip(np.asarray(colour, np.float32) + rng.normal(0, noise, (12, 8, 3)), 0, 255)
        bands.append(bgr_to_hsv(patch.astype(np.uint8)))
    return signature_from_hsv_bands(bands)


def similarity(a: np.ndarray | None, b: np.ndarray | None) -> float | None:
    if a is None or b is None:
        return None
    return float(np.dot(a, b))
