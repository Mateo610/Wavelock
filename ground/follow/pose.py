"""Is this person raising a hand? MediaPipe PoseLandmarker on each person box from the DRONE camera.

"Raise a hand above your head and hold it 1.5 s" is the lock-on gesture ("follow me"). It's seen by the
drone itself, so it picks the person doing it out of everyone in view. That's why it's an arm raised
over the head, not the plan's "hands to chest": from 2-4 m away an arm above the head changes a person's
whole outline, small hand shapes don't.

The model (pose_landmarker_lite, Apache-2.0) downloads once to ~/.cache/wavelock.
"""

from __future__ import annotations

import logging
import urllib.request
from pathlib import Path

from ground.follow.types import Detection

log = logging.getLogger("wavelock.follow")

MODEL_URLS = [
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/"
    "pose_landmarker_lite.task",
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/"
    "pose_landmarker_lite.task",
]
MODEL_PATH = Path.home() / ".cache" / "wavelock" / "pose_landmarker_lite.task"

NOSE, L_SHOULDER, R_SHOULDER, L_ELBOW, R_ELBOW, L_WRIST, R_WRIST = 0, 11, 12, 13, 14, 15, 16


def arm_raised(lm, min_visibility: float = 0.5) -> bool:
    """lm: 33 pose landmarks with .x .y (image coords, y DOWN) and .visibility.
    Raised = a visible wrist above the head (nose) and its elbow above the shoulder line."""
    def vis(i):
        return getattr(lm[i], "visibility", 1.0) >= min_visibility

    if not vis(NOSE):
        return False
    shoulder_y = min(lm[L_SHOULDER].y, lm[R_SHOULDER].y)
    torso = abs((lm[L_SHOULDER].y + lm[R_SHOULDER].y) / 2 - lm[NOSE].y) or 0.1
    for wrist, elbow in ((L_WRIST, L_ELBOW), (R_WRIST, R_ELBOW)):
        if vis(wrist) and vis(elbow) and lm[wrist].y < lm[NOSE].y - 0.2 * torso and lm[elbow].y < shoulder_y:
            return True
    return False


def ensure_model(path: Path = MODEL_PATH) -> Path:
    if path.exists() and path.stat().st_size > 1_000_000:
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    errors = []
    for url in MODEL_URLS:
        try:
            log.info("downloading pose model: %s", url)
            urllib.request.urlretrieve(url, path)
            if path.stat().st_size > 1_000_000:
                return path
        except Exception as e:  # noqa: BLE001 - try the next one
            errors.append(f"{url}: {e}")
    raise RuntimeError("could not download the pose model:\n" + "\n".join(errors))


class PoseChecker:
    """Marks Detection.raised on each person box (crop, upscale, PoseLandmarker in IMAGE mode)."""

    def __init__(self, model: Path | None = None, min_box_px: int = 40, crop_h: int = 256):
        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision

        self._mp = mp
        opts = vision.PoseLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=str(model or ensure_model())),
            running_mode=vision.RunningMode.IMAGE, num_poses=1,
            min_pose_detection_confidence=0.5, min_pose_presence_confidence=0.5)
        self._pose = vision.PoseLandmarker.create_from_options(opts)
        self.min_box_px = min_box_px
        self.crop_h = crop_h

    def annotate(self, frame, dets: list[Detection]) -> list[Detection]:
        import cv2

        H, W = frame.shape[:2]
        for d in dets:
            # a little room above the head: a raised arm sticks out of the person box
            x0, x1 = int(max(0, d.x - d.w * 0.25) * W), int(min(1, d.x + d.w * 1.25) * W)
            y0, y1 = int(max(0, d.y - d.h * 0.25) * H), int(min(1, d.y + d.h) * H)
            if y1 - y0 < self.min_box_px or x1 - x0 < 8:
                continue
            crop = frame[y0:y1, x0:x1]
            s = self.crop_h / crop.shape[0]
            crop = cv2.resize(crop, (max(1, int(crop.shape[1] * s)), self.crop_h))
            img = self._mp.Image(image_format=self._mp.ImageFormat.SRGB,
                                 data=cv2.cvtColor(crop, cv2.COLOR_BGR2RGB))
            res = self._pose.detect(img)
            d.raised = bool(res.pose_landmarks) and arm_raised(res.pose_landmarks[0])
        return dets
