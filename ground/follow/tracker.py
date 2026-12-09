"""Person tracker: keeps a stable id on each person across frames so we follow ONE person.

Association uses box overlap (IoU), a centre-distance fallback (fast motion / yawing), and, when the
camera gives clothing signatures, appearance:
  - a detection whose clothes clearly differ from a track's can't continue that track, so two people
    crossing paths don't swap ids;
  - a track that disappears is remembered for `memory_s`; if someone wearing the same clothes shows up
    again (back from behind the couch, back into frame), they get their OLD id and name back.
Names (face votes) and the pilot's confirmations ride on the track, so they survive all of that.
"""

from __future__ import annotations

import numpy as np

from ground.follow.appearance import similarity
from ground.follow.types import Detection, Track


def iou(a: Detection, b: Detection) -> float:
    x1, y1 = max(a.x, b.x), max(a.y, b.y)
    x2, y2 = min(a.x + a.w, b.x + b.w), min(a.y + a.h, b.y + b.h)
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = a.area + b.area - inter
    return inter / union if union > 0 else 0.0


class Tracker:
    def __init__(self, iou_min: float = 0.2, max_age_s: float = 1.0, centre_gate: float = 0.15,
                 app_gate: float = 0.55, reid_min: float = 0.8, reid_margin: float = 0.08,
                 memory_s: float = 20.0, app_weight: float = 0.5, feature_alpha: float = 0.2):
        self.iou_min = iou_min
        self.max_age_s = max_age_s
        self.centre_gate = centre_gate      # fallback match on centre distance (fast motion / yawing)
        self.app_gate = app_gate            # clothes less similar than this = not the same person
        self.reid_min = reid_min            # clothes at least this similar = the person who left came back
        self.reid_margin = reid_margin      # ...and clearly more like them than like anyone else who left
        self.memory_s = memory_s            # how long a lost person is remembered (session only)
        self.app_weight = app_weight
        self.feature_alpha = feature_alpha
        self.tracks: dict[int, Track] = {}
        self.lost: dict[int, Track] = {}
        self._next = 1

    # ------------------------------------------------------------------ main
    def update(self, dets: list[Detection], t: float) -> list[Track]:
        pairs = []
        for tid, tr in self.tracks.items():
            for i, d in enumerate(dets):
                s = self._score(tr, d)
                if s > 0:
                    pairs.append((s, tid, i))
        used_t, used_d = set(), set()
        for _s, tid, i in sorted(pairs, reverse=True):           # best pairs first (greedy)
            if tid in used_t or i in used_d:
                continue
            used_t.add(tid)
            used_d.add(i)
            self._continue(self.tracks[tid], dets[i], dets, t)
        for i, d in enumerate(dets):
            if i in used_d:
                continue
            tr = self._reidentify(d, t)
            if tr is None:
                tr = Track(id=self._next, det=d, first_t=t, last_t=t, feature=d.feature)
                self._next += 1
                self._vote(tr, d)
                self._raised(tr, d, t)
            else:
                self._continue(tr, d, dets, t)
            self.tracks[tr.id] = tr
        for tid in [k for k, tr in self.tracks.items() if t - tr.last_t > self.max_age_s]:
            self.lost[tid] = self.tracks.pop(tid)
        for tid in [k for k, tr in self.lost.items() if t - tr.last_t > self.memory_s]:
            del self.lost[tid]
        return [tr for tr in self.tracks.values() if tr.last_t == t]

    # ------------------------------------------------------------------ pilot answers
    def confirm(self, track_id: int, name: str) -> bool:
        tr = self.tracks.get(track_id) or self.lost.get(track_id)
        if tr is None:
            return False
        tr.confirmed = name
        tr.rejected.discard(name)
        for other in list(self.tracks.values()) + list(self.lost.values()):   # one Andy at a time
            if other is not tr and other.confirmed == name:
                other.confirmed = None
        return True

    def reject(self, track_id: int, name: str) -> bool:
        tr = self.tracks.get(track_id) or self.lost.get(track_id)
        if tr is None:
            return False
        tr.rejected.add(name)
        if tr.confirmed == name:
            tr.confirmed = None
        return True

    # ------------------------------------------------------------------ helpers
    def _score(self, tr: Track, d: Detection) -> float:
        geo = iou(tr.det, d)
        if geo < self.iou_min:
            dist = ((tr.det.cx - d.cx) ** 2 + (tr.det.cy - d.cy) ** 2) ** 0.5
            geo = 0.5 * (1 - dist / self.centre_gate) if dist < self.centre_gate else 0.0
        if geo <= 0:
            return 0.0
        app = similarity(tr.feature, d.feature)
        if app is None:
            return geo
        if app < self.app_gate:
            return 0.0                                          # different clothes: not this track
        return geo + self.app_weight * app

    def _reidentify(self, d: Detection, t: float) -> Track | None:
        if d.feature is None or not self.lost:
            return None
        scored = sorted(((similarity(tr.feature, d.feature) or 0.0, tid) for tid, tr in self.lost.items()),
                        reverse=True)
        best, tid = scored[0]
        second = scored[1][0] if len(scored) > 1 else 0.0
        # also must look more like the lost person than like anyone currently in view
        in_view = max((similarity(tr.feature, d.feature) or 0.0 for tr in self.tracks.values()
                       if tr.last_t == t), default=0.0)
        if best >= self.reid_min and best - max(second, in_view) >= self.reid_margin:
            tr = self.lost.pop(tid)
            tr.reidentified += 1
            return tr
        return None

    def _continue(self, tr: Track, d: Detection, dets: list[Detection], t: float) -> None:
        tr.det, tr.last_t, tr.hits = d, t, tr.hits + 1
        self._vote(tr, d)
        self._raised(tr, d, t)
        if d.feature is not None:
            crowded = any(o is not d and iou(o, d) > 0.15 for o in dets)   # overlapping someone: colours mix
            if tr.feature is None:
                tr.feature = d.feature
            elif not crowded:
                a = self.feature_alpha
                f = (1 - a) * np.asarray(tr.feature) + a * np.asarray(d.feature)
                tr.feature = (f / (np.linalg.norm(f) + 1e-9)).astype(np.float32)

    @staticmethod
    def _raised(tr: Track, d: Detection, t: float) -> None:
        if d.raised:
            if tr.raised_since is None or t - tr.raised_last > 0.5:
                tr.raised_since = t
            tr.raised_last = t
        elif d.raised is False and t - tr.raised_last > 0.4:      # forgive a missed frame or two
            tr.raised_since = None

    @staticmethod
    def _vote(tr: Track, d: Detection) -> None:
        if d.name:
            tr.names[d.name] = tr.names.get(d.name, 0) + 1
        elif d.maybe:
            tr.maybes[d.maybe[0]] = tr.maybes.get(d.maybe[0], 0) + 1
