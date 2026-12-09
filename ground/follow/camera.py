"""Perception from a real video stream (Gazebo camera or the WiFiLink): newest frame -> person boxes.

Video is read on its own thread and only the NEWEST frame is kept, so a slow detector never builds up
lag (old frames are dropped, not queued). perceive() runs the detector on that frame.
"""

from __future__ import annotations

import threading
import time

from ground.follow.appearance import signature
from ground.follow.runner import Perception


class CameraPerception:
    def __init__(self, source, detector, matcher=None, pose=None):
        self.source = source            # ground.video.VideoSource (opened here)
        self.detector = detector        # PersonDetector or anything with .detect(frame, t)
        self.matcher = matcher          # ground.faces.FaceMatcher: puts names on people (optional)
        self.pose = pose                # ground.follow.pose.PoseChecker: raised hands (optional)
        self._frame = None
        self._frame_t = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.fps = 0.0
        self._det_lock = threading.Lock()
        self._cached: Perception | None = None
        self._thread = threading.Thread(target=self._read, daemon=True, name="wavelock-video")

    def start(self) -> CameraPerception:
        self.source.open()
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2)
        self.source.close()

    def _read(self) -> None:
        n, t0 = 0, time.monotonic()
        while not self._stop.is_set():
            ok, frame = self.source.read()
            if not ok:
                time.sleep(0.005)
                continue
            with self._lock:
                self._frame, self._frame_t = frame, time.monotonic()
            n += 1
            if n % 30 == 0:
                self.fps = 30 / max(time.monotonic() - t0, 1e-6)
                t0 = time.monotonic()

    def latest(self):
        with self._lock:
            return self._frame, self._frame_t

    def __call__(self) -> Perception:
        """Detections for the newest frame. Safe to call from several threads (follow loop + UI): each
        frame is run through the detector once and the result shared."""
        frame, t = self.latest()
        if frame is None or time.monotonic() - t > 0.5:      # no video / stale video = nobody seen
            return Perception(t=time.monotonic(), detections=[], frame=frame)
        with self._det_lock:
            if self._cached is None or self._cached.t != t:
                dets = self.detector.detect(frame, t)
                for d in dets:                      # clothing colours: re-ID when faces aren't visible
                    d.feature = signature(frame, d)
                if self.matcher is not None:
                    dets = self.matcher.annotate(frame, dets)
                if self.pose is not None:
                    dets = self.pose.annotate(frame, dets)
                self._cached = Perception(t=t, detections=dets, frame=frame)
            return self._cached
