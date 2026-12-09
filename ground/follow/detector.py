"""Person detector: MediaPipe ObjectDetector (EfficientDet-Lite0, COCO 'person'), CPU, ~20-30 fps at 720p.

The model downloads once to ~/.cache/wavelock. Google moved the MediaPipe model files to Hugging Face
(litert-community); the old storage.googleapis.com path is kept as a fallback.
"""

from __future__ import annotations

import logging
import urllib.request
from pathlib import Path

from ground.follow.types import Detection

log = logging.getLogger("wavelock.follow")

MODEL_URLS = [
    "https://huggingface.co/litert-community/MediaPipe-ObjectDetector-EfficientDet-Lite0/resolve/main/"
    "efficientdet_lite0_float16.tflite",
    "https://storage.googleapis.com/mediapipe-models/object_detector/efficientdet_lite0/float16/1/"
    "efficientdet_lite0.tflite",
]
MODEL_PATH = Path.home() / ".cache" / "wavelock" / "efficientdet_lite0_float16.tflite"


def ensure_model(path: Path = MODEL_PATH) -> Path:
    if path.exists() and path.stat().st_size > 100_000:
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    errors = []
    for url in MODEL_URLS:
        try:
            log.info("downloading person detector: %s", url)
            urllib.request.urlretrieve(url, path)
            if path.stat().st_size > 100_000:
                return path
        except Exception as e:  # noqa: BLE001 - try the next mirror
            errors.append(f"{url}: {e}")
    raise RuntimeError("could not download the person detector model:\n" + "\n".join(errors))


class PersonDetector:
    def __init__(self, score_threshold: float = 0.45, max_people: int = 5, model: Path | None = None):
        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision

        self._mp = mp
        opts = vision.ObjectDetectorOptions(
            base_options=mp_python.BaseOptions(model_asset_path=str(model or ensure_model())),
            running_mode=vision.RunningMode.VIDEO,
            max_results=max_people,
            score_threshold=score_threshold,
            category_allowlist=["person"],
        )
        self._det = vision.ObjectDetector.create_from_options(opts)
        self._last_ms = -1

    def detect(self, frame_bgr, t: float) -> list[Detection]:
        import cv2

        h, w = frame_bgr.shape[:2]
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        ms = max(int(t * 1000), self._last_ms + 1)          # VIDEO mode needs strictly increasing stamps
        self._last_ms = ms
        res = self._det.detect_for_video(self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb), ms)
        out = []
        for d in res.detections:
            b = d.bounding_box
            out.append(Detection(x=max(0.0, b.origin_x / w), y=max(0.0, b.origin_y / h),
                                 w=min(1.0, b.width / w), h=min(1.0, b.height / h),
                                 score=float(d.categories[0].score)))
        return out
