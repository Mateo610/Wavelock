"""Gestures inside the single ground process: a webcam on Pablo, no window. The dashboard shows the
annotated frame (/gesture.mjpg) and the last result."""

from __future__ import annotations

import logging
import threading
import time

from ground.gesture.engine import EngineConfig, GestureEngine

log = logging.getLogger("wavelock.gesture")


class GestureService:
    def __init__(self, station, camera: int | str = 0, pilot_facing: bool = False):
        self.station = station
        self.camera = camera
        self.engine = GestureEngine(EngineConfig(pilot_behind_drone=not pilot_facing))
        self.status = "starting"
        self.last = ""                      # last gesture + result
        self.frame = None                   # annotated BGR frame for the dashboard
        self.fps = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> GestureService:
        self._thread = threading.Thread(target=self._run, daemon=True, name="wavelock-gestures")
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)

    def _run(self) -> None:
        try:
            import cv2
            import mediapipe as mp

            from ground.gesture.live import draw_overlay, ensure_model, hands_from_result, make_landmarker

            landmarker = make_landmarker(ensure_model())
            cap = cv2.VideoCapture(self.camera)
            if not cap.isOpened():
                self.status = f"error: can't open camera {self.camera}"
                return
        except Exception as e:  # noqa: BLE001 - optional input
            self.status = f"error: {e}"
            log.warning("gestures unavailable: %s", e)
            return
        self.status = "ok"
        n, t_fps = 0, time.monotonic()
        last_ts = 0
        try:
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    self.status = "error: camera stopped"
                    time.sleep(0.2)
                    continue
                self.status = "ok"
                frame = cv2.flip(frame, 1)
                t = time.monotonic()
                ts = max(int(t * 1000), last_ts + 1)          # MediaPipe needs strictly increasing stamps
                last_ts = ts
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                hands = hands_from_result(landmarker.detect_for_video(image, ts))
                for ev in self.engine.update(t, hands):
                    if ev.command is None:
                        self.last = f"{ev.gesture}: {ev.note}"
                    else:
                        d = self.station.submit(ev.command, wait=False)
                        self.last = f"{ev.gesture}: {'OK' if d.accepted else 'REFUSED'} {d.reason}"
                    log.info("gesture %s", self.last)
                self.frame = draw_overlay(frame, hands, self.engine, t, self.last)
                n += 1
                if n % 30 == 0:
                    self.fps = 30 / max(time.monotonic() - t_fps, 1e-6)
                    t_fps = time.monotonic()
        finally:
            cap.release()

    def state(self) -> dict:
        t = time.monotonic()
        return {"status": self.status, "last": self.last, "command_mode": self.engine.in_command_mode(t),
                "fps": round(self.fps, 1)}
