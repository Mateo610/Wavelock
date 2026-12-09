"""Follow people with the drone camera: Gazebo now, the real WiFiLink later.

    python -m ground.follow.live --detect-only                     # 1. just show person boxes (no drone)
    python -m ground.follow.live --url tcp:127.0.0.1:5760          # 2. Gazebo: fly + follow (PS controller)
    python -m ground.follow.live --url udpin:0.0.0.0:14550 --codec h265   # real drone
    python -m ground.follow.live --url ... --goto andy             # Options = go to Andy (face gallery)

PS controller: hold X = take off · Options = follow (or --goto NAME) on/off · O = land · [] = hold
               /\\ = manual sticks · L1+R1 = KILL
Keyboard (in the window): f = follow on/off · h = hold · l = land · q = quit
The window needs a desktop (NoMachine or a monitor); over plain SSH add --no-window.
"""

from __future__ import annotations

import argparse
import logging
import os
import time

from ground.follow.camera import CameraPerception
from ground.follow.runner import BehaviorRunner, Perception, Status

GREEN, YELLOW, RED, WHITE = (60, 220, 60), (0, 200, 255), (40, 40, 230), (255, 255, 255)


def draw(frame, p: Perception, status: Status | None, fps: float):
    import cv2

    h, w = frame.shape[:2]
    target = status.track_id if status else None
    shown = {}
    if status:
        for tr in status.tracks:
            shown[id(tr.det)] = tr
    for d in p.detections:
        tr = shown.get(id(d))
        colour = GREEN if tr is not None and tr.id == target else YELLOW
        x0, y0, x1, y1 = int(d.x * w), int(d.y * h), int((d.x + d.w) * w), int((d.y + d.h) * h)
        cv2.rectangle(frame, (x0, y0), (x1, y1), colour, 2)
        tag = f"#{tr.id} " if tr else ""
        name = f"{tr.name} " if tr and tr.name else (f"{tr.maybe}? " if tr and tr.maybe else "")
        hand = "HAND UP " if tr is not None and tr.raised_for(tr.last_t) > 0 else ""
        label = f"{tag}{name}{hand}{d.score:.2f}"
        cv2.putText(frame, label, (x0, max(18, y0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
    line = f"{fps:4.1f} fps  people {len(p.detections)}"
    if status and status.behavior:
        dist = "--" if status.distance_m is None else f"{status.distance_m:.1f} m"
        line += f"  |  {status.behavior}: {status.state}  {dist}"
        if status.detail and status.state not in ("following",):
            line += f"  ({status.detail[:50]})"
    cv2.rectangle(frame, (0, 0), (w, 30), (0, 0, 0), -1)
    cv2.putText(frame, line, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, RED if "lost" in line else WHITE, 2)
    return frame


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", help="MAVLink connection (omit with --detect-only)")
    ap.add_argument("--codec", default="h264", choices=["h264", "h265"], help="h264 = Gazebo, h265 = drone")
    ap.add_argument("--port", type=int, default=5600)
    ap.add_argument("--detect-only", action="store_true", help="show person boxes only, no drone")
    ap.add_argument("--no-window", action="store_true", help="no video window (plain SSH)")
    ap.add_argument("--no-gamepad", action="store_true")
    ap.add_argument("--hfov", type=float, default=None, help="camera horizontal FOV in deg (default 103)")
    ap.add_argument("--goto", metavar="NAME", help="Options / f go to this enrolled person instead of follow")
    ap.add_argument("--no-faces", action="store_true", help="don't recognise faces (skip the gallery)")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s", datefmt="%H:%M:%S")
    if not args.detect_only and not args.url:
        ap.error("--url is required unless --detect-only")

    import cv2

    from ground.follow.controller import FollowController
    from ground.follow.detector import PersonDetector
    from ground.follow.types import CameraModel
    from ground.video import VideoSource

    cam_model = CameraModel(hfov_deg=args.hfov) if args.hfov else CameraModel()
    print("loading person detector...")
    matcher = None
    if not args.no_faces:
        from ground.faces import FaceMatcher, Gallery

        gallery = Gallery()
        if len(gallery):
            from ground.faces.engine import FaceEngine

            matcher = FaceMatcher(FaceEngine(), gallery)
            print(f"face gallery: {', '.join(gallery.people())}")
        elif args.goto:
            ap.error(f"--goto {args.goto}: nobody is enrolled (python -m ground.faces enroll ...)")
    if args.goto and matcher is not None and args.goto.lower() not in matcher.gallery.people():
        ap.error(f"--goto {args.goto}: not enrolled; enrolled: {', '.join(matcher.gallery.people())}")
    perception = CameraPerception(VideoSource(args.codec, args.port), PersonDetector(), matcher).start()
    print(f"video: RTP {args.codec} on UDP {args.port}")

    link = station = runner = pad = gc = None
    if not args.detect_only:
        from ground.link import MavLink
        from ground.station import Station

        link = MavLink(args.url)
        link.connect(timeout=60)
        link.wait_for(lambda s: s.rangefinder_m is not None, 60)
        link.ensure_origin(60)
        station = Station(link)
        runner = BehaviorRunner(station, perception, FollowController(cam=cam_model))
        station.behaviors = runner
        if not args.no_gamepad:
            try:
                os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
                from ground.gamepad.controller import GamepadController
                from ground.gamepad.live import Pad

                pad, gc = Pad(), GamepadController(station, goto_target=args.goto)
            except Exception as e:  # noqa: BLE001 - controller is optional here
                print(f"(no gamepad: {e})")

    from ground.arbiter import Command

    shown_events = shown_pad = 0
    try:
        while True:
            now = time.monotonic()
            if gc is not None:
                gc.update(pad.poll(now))
                for msg in gc.events[shown_pad:]:
                    print(f"  pad: {msg}")
                shown_pad = len(gc.events)
            if runner is not None:
                for msg in runner.events[shown_events:]:
                    print(f"  follow: {msg}")
                shown_events = len(runner.events)
            p = perception()
            status = runner.status if runner is not None else None
            if not args.no_window and p.frame is not None:
                cv2.imshow("wavelock follow (q quits)", draw(p.frame.copy(), p, status, perception.fps))
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if station is not None and key in (ord("f"), ord("h"), ord("l")):
                    action = {ord("h"): "hold", ord("l"): "land"}.get(key)
                    target = None
                    if action is None:
                        start = "goto_person" if args.goto else "follow"
                        action = "stop_follow" if runner.active else start
                        target = args.goto.lower() if action == "goto_person" else None
                    d = station.submit(Command(source="pilot_ui", action=action, target=target))
                    print(f"  key: {action}: {'OK' if d.accepted else 'REFUSED'} - {d.reason}")
            else:
                time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        if runner is not None:
            runner.stop("quit")
        perception.close()
        if link is not None:
            link.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
