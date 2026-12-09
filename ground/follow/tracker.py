"""Tiny IoU tracker: keeps a stable id on each person across frames so we follow ONE person."""

from __future__ import annotations

from ground.follow.types import Detection, Track


def iou(a: Detection, b: Detection) -> float:
    x1, y1 = max(a.x, b.x), max(a.y, b.y)
    x2, y2 = min(a.x + a.w, b.x + b.w), min(a.y + a.h, b.y + b.h)
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = a.area + b.area - inter
    return inter / union if union > 0 else 0.0


class Tracker:
    def __init__(self, iou_min: float = 0.2, max_age_s: float = 1.0, centre_gate: float = 0.15):
        self.iou_min = iou_min
        self.max_age_s = max_age_s
        self.centre_gate = centre_gate      # fallback match on centre distance (fast motion / yawing)
        self.tracks: dict[int, Track] = {}
        self._next = 1

    def update(self, dets: list[Detection], t: float) -> list[Track]:
        unmatched = list(range(len(dets)))
        for tr in sorted(self.tracks.values(), key=lambda tr: -tr.hits):
            best, best_score = None, 0.0
            for i in unmatched:
                d = dets[i]
                score = iou(tr.det, d)
                if score < self.iou_min:
                    dist = ((tr.det.cx - d.cx) ** 2 + (tr.det.cy - d.cy) ** 2) ** 0.5
                    score = 0.5 * (1 - dist / self.centre_gate) if dist < self.centre_gate else 0.0
                if score > best_score:
                    best, best_score = i, score
            if best is not None:
                d = dets[best]
                tr.det, tr.last_t, tr.hits = d, t, tr.hits + 1
                if d.name:
                    tr.names[d.name] = tr.names.get(d.name, 0) + 1
                unmatched.remove(best)
        for i in unmatched:
            d = dets[i]
            tr = Track(id=self._next, det=d, first_t=t, last_t=t)
            if d.name:
                tr.names[d.name] = 1
            self.tracks[self._next] = tr
            self._next += 1
        for tid in [k for k, tr in self.tracks.items() if t - tr.last_t > self.max_age_s]:
            del self.tracks[tid]
        return [tr for tr in self.tracks.values() if tr.last_t == t]
