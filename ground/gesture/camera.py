"""Open the gesture camera. Prefers the Arducam by stable /dev/v4l/by-id path."""

from __future__ import annotations

import time
from pathlib import Path

ARDUCAM_GLOB = "usb-Arducam*-video-index0"
BY_ID = Path("/dev/v4l/by-id")
# First probe of this Arducam on Pablo came in upside down.
ARDUCAM_ROTATE = 180
WIDTH, HEIGHT = 1280, 720


def find_arducam() -> str | None:
    if not BY_ID.is_dir():
        return None
    matches = sorted(BY_ID.glob(ARDUCAM_GLOB))
    return str(matches[0]) if matches else None


def resolve_camera(spec: int | str | None = None) -> int | str:
    """None / 'auto' -> Arducam if present, else index 0. Digit strings become ints."""
    if spec is None or spec == "auto":
        return find_arducam() or 0
    if isinstance(spec, str) and spec.isdigit():
        return int(spec)
    return spec


def default_rotate(camera: int | str | None = None) -> int:
    cam = resolve_camera(camera)
    arducam = find_arducam()
    if arducam and (cam == arducam or cam == 0):
        return ARDUCAM_ROTATE
    return 0


def open_camera(spec: int | str | None = None, width: int = WIDTH, height: int = HEIGHT,
                retries: int = 8):
    import cv2

    camera = resolve_camera(spec)
    cap = None
    for _ in range(max(1, retries)):
        cap = cv2.VideoCapture(camera, cv2.CAP_V4L2)
        if cap.isOpened():
            break
        cap.release()
        if camera != 0:
            cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
            if cap.isOpened():
                camera = 0
                break
            cap.release()
        time.sleep(0.25)
    if cap is None:
        cap = cv2.VideoCapture(camera, cv2.CAP_V4L2)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return cap, camera


def orient(frame, rotate: int = 0, mirror: bool = True):
    """Rotate so the pilot is upright, then mirror so the pilot's right is image-right."""
    import cv2

    if rotate == 90:
        frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    elif rotate == 180:
        frame = cv2.rotate(frame, cv2.ROTATE_180)
    elif rotate == 270:
        frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    if mirror:
        frame = cv2.flip(frame, 1)
    return frame
