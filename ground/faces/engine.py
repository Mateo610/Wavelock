"""Face detection + recognition with OpenCV's built-in models (no extra dependencies).

  YuNet  (cv2.FaceDetectorYN):  finds faces + 5 landmarks            ~230 KB, Apache-2.0
  SFace  (cv2.FaceRecognizerSF): aligned face -> 128-d embedding      ~37 MB,  Apache-2.0
Both from the OpenCV Model Zoo; downloaded once to ~/.cache/wavelock. Same person: cosine >= 0.363
(OpenCV's published SFace threshold); we use a stricter default for safety (see gallery.py).
"""

from __future__ import annotations

import logging
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import numpy as np

log = logging.getLogger("wavelock.faces")
CACHE = Path.home() / ".cache" / "wavelock"
ZOO = "https://github.com/opencv/opencv_zoo/raw/main/models/"
HF = "https://huggingface.co/opencv/"
MODELS = {
    "yunet": ("face_detection_yunet_2023mar.onnx", 200_000, [
        ZOO + "face_detection_yunet/face_detection_yunet_2023mar.onnx",
        HF + "face_detection_yunet/resolve/main/face_detection_yunet_2023mar.onnx",
    ]),
    "sface": ("face_recognition_sface_2021dec.onnx", 30_000_000, [
        ZOO + "face_recognition_sface/face_recognition_sface_2021dec.onnx",
        HF + "face_recognition_sface/resolve/main/face_recognition_sface_2021dec.onnx",
    ]),
}


def ensure_model(key: str) -> Path:
    name, min_size, urls = MODELS[key]
    path = CACHE / name
    if path.exists() and path.stat().st_size >= min_size:
        return path
    CACHE.mkdir(parents=True, exist_ok=True)
    errors = []
    for url in urls:
        try:
            log.info("downloading %s", url)
            urllib.request.urlretrieve(url, path)
            if path.stat().st_size >= min_size:          # Git LFS pointer files are ~130 bytes
                return path
            errors.append(f"{url}: got {path.stat().st_size} bytes (LFS pointer / error page?)")
        except Exception as e:  # noqa: BLE001 - try the next mirror
            errors.append(f"{url}: {e}")
    path.unlink(missing_ok=True)
    raise RuntimeError(f"could not download {name}:\n" + "\n".join(errors))


@dataclass
class Face:
    box: tuple[float, float, float, float]     # x, y, w, h in pixels of the image it was found in
    score: float
    raw: np.ndarray                             # YuNet row (box + 5 landmarks + score) for alignment


class FaceEngine:
    def __init__(self, min_score: float = 0.8):
        import cv2

        self.cv2 = cv2
        self.det = cv2.FaceDetectorYN.create(str(ensure_model("yunet")), "", (320, 320), min_score, 0.3, 50)
        self.rec = cv2.FaceRecognizerSF.create(str(ensure_model("sface")), "")

    def detect(self, img: np.ndarray) -> list[Face]:
        h, w = img.shape[:2]
        self.det.setInputSize((w, h))
        _, faces = self.det.detect(img)
        if faces is None:
            return []
        return [Face(box=tuple(float(v) for v in f[:4]), score=float(f[14]), raw=f) for f in faces]

    def embed(self, img: np.ndarray, face: Face) -> np.ndarray:
        aligned = self.rec.alignCrop(img, face.raw)
        v = self.rec.feature(aligned).astype(np.float32).ravel()
        return v / (np.linalg.norm(v) + 1e-9)
