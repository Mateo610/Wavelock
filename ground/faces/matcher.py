"""Put names on person detections: look for a face in the head region of each person box.

Faces are found in an upscaled crop of the top of each box (small, distant faces are where the
detector struggles), embedded, and matched against the gallery. A name is only set when the gallery is
confident; the tracker then needs 2 agreeing votes before a track carries the name, and keeps it when
the person turns away.
"""

from __future__ import annotations

from dataclasses import dataclass

from ground.follow.types import Detection


@dataclass
class FaceStats:
    people_checked: int = 0
    faces_found: int = 0
    named: int = 0


class FaceMatcher:
    def __init__(self, engine, gallery, head_frac: float = 0.4, target_face_px: int = 96,
                 min_face_px: int = 20, ask_threshold: float = 0.35):
        self.engine = engine              # FaceEngine (or a stand-in with .detect/.embed)
        self.gallery = gallery
        self.head_frac = head_frac        # top 40% of a person box holds the head (standing or sitting)
        self.target_face_px = target_face_px
        self.min_face_px = min_face_px    # below this, recognition is guesswork: don't try
        self.ask_threshold = ask_threshold   # below the gallery's bar but above this: "Is this Andy?"
        self.stats = FaceStats()
        self.last_scores: dict[int, float] = {}

    def annotate(self, frame, detections: list[Detection]) -> list[Detection]:
        import cv2

        if len(self.gallery) == 0:
            return detections
        H, W = frame.shape[:2]
        for d in detections:
            self.stats.people_checked += 1
            x0, y0 = int(d.x * W), int(d.y * H)
            x1, y1 = int((d.x + d.w) * W), int((d.y + d.h * self.head_frac) * H)
            if x1 - x0 < self.min_face_px or y1 - y0 < self.min_face_px:
                continue
            crop = frame[y0:y1, x0:x1]
            expected = max(1.0, (x1 - x0) * 0.6)        # a face is roughly 60% of shoulder width
            scale = min(4.0, max(1.0, self.target_face_px / expected))
            if scale > 1.0:
                crop = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
            faces = [f for f in self.engine.detect(crop)
                     if min(f.box[2], f.box[3]) / scale >= self.min_face_px]
            if not faces:
                continue
            self.stats.faces_found += 1
            face = max(faces, key=lambda f: f.box[2] * f.box[3])
            m = self.gallery.match(self.engine.embed(crop, face))
            self.last_scores[id(d)] = m.score
            if m.name:
                d.name = m.name
                self.stats.named += 1
            elif m.best and m.score >= self.ask_threshold:
                d.maybe = (m.best, m.score)
        return detections
