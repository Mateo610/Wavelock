"""Live gesture control from the Arducam / webcam (MediaPipe HandLandmarker, Tasks API).

    # dry run: just show recognized gestures and the commands they'd send
    python -m ground.gesture.live

    # fly the simulator
    sim/run_sitl.sh &
    python -m ground.gesture.live --url tcp:127.0.0.1:5760

    # record a session for replay / dataset building
    python -m ground.gesture.live --record data/gestures/session1.jsonl

Signs: open palm = take off · closed fist = kill · 1-4 fingers = keep moving at that speed
       both palms up = forward · both backs of the hands = back · more fingers on one hand turns that way
       put fingers down to stop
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

from ground.arbiter import Arbiter, Command, Limits

from .camera import default_rotate, open_camera, orient
from .classifier import Hand
from .engine import HOLD_S, EngineConfig, GestureEngine

MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/"
             "float16/1/hand_landmarker.task")
MODEL_PATH = Path.home() / ".cache" / "wavelock" / "hand_landmarker.task"
# Gazebo room is 24 m. Hand flying there is faster than the 0.5 m/s real-drone indoor cap.
SIM_SPEED_MS = 2.5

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
        min_hand_detection_confidence=0.45,
        min_hand_presence_confidence=0.45,
        min_tracking_confidence=0.4,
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


PREVIEW_SIZE = (480, 270)
WINDOW_NAME = "Wavelock hands"

_COMMAND = {
    "open_palm": "open palm → takeoff",
    "fist": "fist → kill",
}


def detected_control(engine: GestureEngine, hands: list[Hand] | None = None) -> str:
    """What the current hand pose would do, before the hold timer fires."""
    if engine.circle_busy:
        way = "clockwise" if engine.circle_omega > 0 else "counterclockwise"
        return f"index circle → drone {way}"
    if not engine.armed:
        named_up = [p for p in engine.last_poses if p.name in ("open_palm", "steer")
                    and (p.name == "open_palm" or p.direction == "up")]
        if named_up:
            return "drone on ground → takeoff"
    named = [p for p in engine.last_poses if p.name != "none"]
    if not named:
        if hands:
            fingers = (engine.last_poses[0].detail.get("fingers") if engine.last_poses else None) or {}
            bits = "".join(
                {"index": "I", "middle": "M", "ring": "R", "pinky": "P", "thumb": "T"}[k]
                + {"ext": "+", "curl": "-", "mid": "?"}[fingers.get(k, "mid")]
                for k in ("index", "middle", "ring", "pinky", "thumb")
            )
            return f"hand seen, pose unclear {bits}"
        return "no hand"
    pose = max(named, key=lambda p: p.confidence)
    ups = [(h, p) for h, p in zip(hands or [], engine.last_poses, strict=False)
           if p.name == "steer" and p.direction == "up"]
    if len(ups) < 2:
        ups = [(None, p) for p in named if p.name == "steer" and p.direction == "up"]
    if len(ups) >= 2:
        if ups[0][0] is not None:
            left_p = min(ups, key=lambda hp: hp[0].landmarks[0][0])[1]
            right_p = max(ups, key=lambda hp: hp[0].landmarks[0][0])[1]
        else:
            left_p, right_p = ups[0][1], ups[1][1]
        left_n = int(left_p.detail.get("level", 1))
        right_n = int(right_p.detail.get("level", 1))
        back = left_p.detail.get("facing") == "back" and right_p.detail.get("facing") == "back"
        way = "back" if back else "forward"
        turn = ""
        if left_n > right_n:
            turn = ", yaw left"
        elif right_n > left_n:
            turn = ", yaw right"
        return f"both hands {way} L{left_n}/R{right_n}{turn}"
    if pose.name in ("steer", "point", "vsign") and pose.direction:
        level = int(pose.detail.get("level", 2 if pose.name == "vsign" else 1))
        if pose.direction == "up" and level == 1:
            return "index up → climb 25% or circle"
        return f"{level} finger{'s' if level != 1 else ''} {pose.direction} → steer {pose.direction} L{level}"
    return _COMMAND.get(pose.name, pose.name)


def draw_overlay(img, hands: list[Hand], engine: GestureEngine, t: float, status: str = ""):
    """Draw landmarks, the sign being detected, hold progress, and the last command."""
    import cv2

    h_px, w_px = img.shape[:2]
    for hand, _pose in zip(hands, engine.last_poses, strict=False):
        pts = [(int(x * w_px), int(y * h_px)) for x, y, _ in hand.landmarks]
        for a, b in HAND_EDGES:
            cv2.line(img, pts[a], pts[b], (255, 255, 255), 2)
        for p in pts:
            cv2.circle(img, p, 3, (0, 200, 255), -1)
    cv2.rectangle(img, (0, 0), (w_px, 28), (0, 140, 0), -1)
    cv2.putText(img, detected_control(engine, hands), (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    cand, prog = engine.hold_progress(t)
    if cand:
        cv2.rectangle(img, (8, 34), (8 + int((w_px - 16) * prog), 46), (0, 200, 255), -1)
        cv2.rectangle(img, (8, 34), (w_px - 8, 46), (255, 255, 255), 1)
        cv2.putText(img, cand, (8, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    if status:
        cv2.putText(img, status[:42], (8, h_px - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return img


def show_preview(frame, hands, engine: GestureEngine, t: float, status: str = "") -> int:
    """Small always-on window: webcam plus the sign and command being detected."""
    import cv2

    small = cv2.resize(frame, PREVIEW_SIZE)
    draw_overlay(small, hands, engine, t, status)
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, *PREVIEW_SIZE)
    if not getattr(show_preview, "placed", False):
        cv2.moveWindow(WINDOW_NAME, 16, 40)
        show_preview.placed = True
    cv2.imshow(WINDOW_NAME, small)
    return cv2.waitKey(1) & 0xFF


def main() -> None:
    import cv2
    import mediapipe as mp

    ap = argparse.ArgumentParser()
    ap.add_argument("--url", help="MAVLink connection (omit for dry run)")
    ap.add_argument("--camera", default="auto", help="camera index, path, or auto (Arducam if plugged in)")
    ap.add_argument("--rotate", type=int, default=None, choices=[0, 90, 180, 270],
                    help="rotate the camera image (Arducam default 180)")
    ap.add_argument("--record", help="write frames to this JSONL file")
    ap.add_argument("--pilot-facing", action="store_true", help="drone faces the pilot (mirror left/right)")
    ap.add_argument("--no-window", action="store_true", help="no preview window (log only)")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    link = None
    station = None

    def connect_station():
        from ground.link import MavLink
        from ground.station import Station
        fresh = MavLink(args.url)
        try:
            fresh.connect(timeout=8)
            fresh.wait_for(lambda s: s.rangefinder_m is not None, 15)
            fresh.ensure_origin(15)
            # Gazebo room is 24 m; the play box is triple the old ±2 m indoor box.
            return fresh, Station(fresh, arbiter=Arbiter(Limits(box_half_xy_m=6.0, max_speed_ms=SIM_SPEED_MS)))
        except Exception:
            fresh.close()
            raise

    # Open the camera before MAVLink. A second window that fails on a busy camera
    # must not steal SERIAL0 from the window that already has the Arducam.
    cap, camera = open_camera(args.camera)
    if not cap.isOpened():
        raise SystemExit(
            f"can't open camera {args.camera}. "
            "The Arducam may already be in use by another hand window."
        )

    if args.url:
        try:
            link, station = connect_station()
        except Exception:
            cap.release()
            raise

    landmarker = make_landmarker(ensure_model())
    engine = GestureEngine(EngineConfig(pilot_behind_drone=not args.pilot_facing, max_speed_ms=SIM_SPEED_MS))
    rotate = default_rotate(camera) if args.rotate is None else args.rotate
    rec = open(args.record, "a") if args.record else None   # noqa: SIM115
    status = "dry run" if station is None else "connected"
    print(f"camera {camera} rotate {rotate}")
    print("signs: open palm = take off · fist = kill · 1-4 fingers = steer speed · both palms up = forward · both backs of hands = back · unequal fingers yaw")
    print("gesture hold times:", HOLD_S)

    def submit(cmd: Command) -> str:
        if station is None:
            if args.url:
                return "waiting for vehicle"
            return (f"(dry run) {cmd.action} "
                    f"{cmd.model_dump(include={'dx', 'dy', 'dz', 'yaw_deg', 'vx', 'vy', 'vz', 'yaw_rate'})}")
        d = station.submit(cmd)
        if not d.accepted and d.reason == "mode: not armed":
            return "REFUSED not armed — hold an open palm to take off"
        return ("OK " if d.accepted else "REFUSED ") + d.reason

    def apply(ev) -> str:
        if ev.gesture == "kill":
            if station is None:
                return "kill: waiting for vehicle" if args.url else "kill: (dry run) motor kill"
            station.kill()
            return "kill: motors stopped"
        if ev.command:
            return f"{ev.gesture}: " + submit(ev.command)
        return f"{ev.gesture}: {ev.note}"

    try:
        while True:
            if args.url:
                stale = link is None or not link.alive()
                if stale:
                    status = "link lost, reconnecting"
                    if link is not None:
                        try:
                            link.close()
                        except Exception:
                            pass
                    try:
                        link, station = connect_station()
                        status = "connected"
                        print(status)
                    except Exception as e:  # noqa: BLE001 - keep the window up while SITL restarts
                        link, station = None, None
                        status = f"waiting for vehicle ({e})"
                        time.sleep(0.4)
            ok, frame = cap.read()
            if not ok:
                break
            frame = orient(frame, rotate)
            t = time.monotonic()
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            res = landmarker.detect_for_video(image, int(t * 1000))
            hands = hands_from_result(res)
            armed = bool(station is not None and station.link.snapshot().armed)
            for ev in engine.update(t, hands, armed=armed):
                status = apply(ev)
                streaming = bool(ev.command and ev.command.action == "velocity")
                if not streaming or not getattr(apply, "streaming", False):
                    print(status)
                apply.streaming = streaming
            if rec:
                rec.write(json.dumps({"t": t, "hands": hands_to_json(hands)}) + "\n")
            key = 255
            if not args.no_window:
                key = show_preview(frame, hands, engine, t, status or detected_control(engine))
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
        if link is not None:
            link.close()
        try:
            landmarker.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
