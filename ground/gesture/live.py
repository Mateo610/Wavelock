"""Live gesture control from a webcam (MediaPipe HandLandmarker, Tasks API).

    # dry run: just show recognized gestures and the commands they'd send
    python -m ground.gesture.live

    # fly the simulator
    sim/run_sitl.sh &
    python -m ground.gesture.live --url tcp:127.0.0.1:5760

    # record a session for replay / dataset building
    python -m ground.gesture.live --record data/gestures/session1.jsonl

Keys:  q = quit   l = LAND (pilot)   a = ABORT
Needs: pip install -e ".[vision]"  (mediapipe + opencv). The hand model downloads on first run.
"""

from __future__ import annotations

import argparse
import json
import logging
import time
import urllib.request
from pathlib import Path

from ground.arbiter import Command

from .classifier import Hand
from .engine import HOLD_S, EngineConfig, GestureEngine

MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/"
             "float16/1/hand_landmarker.task")
MODEL_PATH = Path.home() / ".cache" / "wavelock" / "hand_landmarker.task"

HAND_EDGES = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10),
              (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (0, 17), (17, 18),
              (18, 19), (19, 20)]


def ensure_model(path: Path = MODEL_PATH) -> Path:
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        print(f"downloading hand model -> {path}")
        urllib.request.urlretrieve(MODEL_URL, path)
    return path


def make_landmarker(model: Path):
    from mediapipe.tasks import python as mp_python
    from mediapipe.tasks.python import vision

    opts = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=str(model)),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.6,
        min_tracking_confidence=0.5,
    )
    return vision.HandLandmarker.create_from_options(opts)


def hands_from_result(result) -> list[Hand]:
    """MediaPipe HandLandmarkerResult -> our Hand objects (frame is already mirrored)."""
    out = []
    for lms, cats in zip(result.hand_landmarks, result.handedness, strict=False):
        cat = cats[0] if cats else None
        name = cat.category_name if cat else "Right"
        out.append(Hand([(p.x, p.y, p.z) for p in lms], name, float(cat.score) if cat else 1.0))
    return out


def hands_to_json(hands: list[Hand]) -> list[dict]:
    return [{"lm": [list(p) for p in h.landmarks], "handedness": h.handedness, "score": h.score}
            for h in hands]


def hands_from_json(items: list[dict]) -> list[Hand]:
    return [Hand([tuple(p) for p in it["lm"]], it.get("handedness", "Right"), it.get("score", 1.0))
            for it in items]


def draw_overlay(img, hands: list[Hand], engine: GestureEngine, t: float, status: str = ""):
    """Draw landmarks, recognized pose, hold progress, command-mode banner and the last decision."""
    import cv2

    h_px, w_px = img.shape[:2]
    for hand, pose in zip(hands, engine.last_poses, strict=False):
        pts = [(int(x * w_px), int(y * h_px)) for x, y, _ in hand.landmarks]
        for a, b in HAND_EDGES:
            cv2.line(img, pts[a], pts[b], (255, 255, 255), 2)
        for p in pts:
            cv2.circle(img, p, 4, (0, 200, 255), -1)
        label = pose.name + (f" {pose.direction}" if pose.direction else "") + f" {pose.confidence:.2f}"
        cv2.putText(img, label, (pts[0][0] - 40, pts[0][1] + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 0), 2)
    in_mode = engine.in_command_mode(t)
    banner = "COMMAND MODE" if in_mode else "hold both palms open to start"
    cv2.rectangle(img, (0, 0), (w_px, 36), (0, 140, 0) if in_mode else (60, 60, 60), -1)
    cv2.putText(img, banner, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cand, prog = engine.hold_progress(t)
    if cand:
        cv2.rectangle(img, (10, 46), (10 + int(300 * prog), 62), (0, 200, 255), -1)
        cv2.rectangle(img, (10, 46), (310, 62), (255, 255, 255), 1)
        cv2.putText(img, cand, (320, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    if status:
        cv2.putText(img, status, (10, h_px - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return img


def main() -> None:
    import cv2
    import mediapipe as mp

    ap = argparse.ArgumentParser()
    ap.add_argument("--url", help="MAVLink connection (omit for dry run)")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--record", help="write frames to this JSONL file")
    ap.add_argument("--pilot-facing", action="store_true", help="drone faces the pilot (mirror left/right)")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    station = None
    if args.url:
        from ground.link import MavLink
        from ground.station import Station
        link = MavLink(args.url)
        link.connect(timeout=60)
        link.wait_for(lambda s: s.rangefinder_m is not None, 60)
        link.ensure_origin(60)
        station = Station(link)

    landmarker = make_landmarker(ensure_model())
    engine = GestureEngine(EngineConfig(pilot_behind_drone=not args.pilot_facing))
    cap = cv2.VideoCapture(args.camera)
    rec = open(args.record, "a") if args.record else None   # noqa: SIM115
    status = "dry run" if station is None else "connected"
    print("gesture hold times:", HOLD_S)

    def submit(cmd: Command) -> str:
        if station is None:
            return f"(dry run) {cmd.action} {cmd.model_dump(include={'dx', 'dy', 'dz', 'yaw_deg'})}"
        d = station.submit(cmd)
        return ("OK " if d.accepted else "REFUSED ") + d.reason

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            frame = cv2.flip(frame, 1)                       # mirror: pilot's right = image right
            t = time.monotonic()
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            res = landmarker.detect_for_video(image, int(t * 1000))
            hands = hands_from_result(res)
            for ev in engine.update(t, hands):
                status = f"{ev.gesture}: " + (submit(ev.command) if ev.command else ev.note)
                print(status)
            if rec:
                rec.write(json.dumps({"t": t, "hands": hands_to_json(hands)}) + "\n")
            cv2.imshow("wavelock gestures", draw_overlay(frame, hands, engine, t, status))
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("l"):
                status = "LAND: " + submit(Command(source="pilot_ui", action="land"))
            if key == ord("a"):
                status = "ABORT: " + submit(Command(source="abort", action="abort"))
    finally:
        cap.release()
        cv2.destroyAllWindows()
        if rec:
            rec.close()


if __name__ == "__main__":
    main()
