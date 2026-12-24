"""Wavelock ground app: ONE process, ONE MAVLink connection, every input, and a dashboard for the laptop.

    uv run python -m ground.app --url tcp:127.0.0.1:5760                      # SITL / Gazebo
    uv run python -m ground.app --url udpin:0.0.0.0:14550 --codec h265         # real drone over wfb-ng

Then open the printed URL on the laptop (or phone). What runs, each optional and shown on the dashboard:
  PS controller (all the usual buttons; hold Create = talk with --mic) · drone camera + person boxes +
  follow / go-to (face gallery) · voice: typed, laptop mic from the dashboard, or a mic on Pablo ·
  gestures from the Arducam / webcam on Pablo (--gestures auto) · MCP for an LLM on http://127.0.0.1:8765/mcp
Why one process: a UDP port (14550) can only be read by one program, and one Station means one arbiter
and one priority lock, so the gamepad really does outrank voice, voice outranks gestures, and so on.
"""

from __future__ import annotations

import argparse
import logging
import os
import socket
import threading
import time

log = logging.getLogger("wavelock.app")


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", required=True, help="MAVLink: tcp:127.0.0.1:5760 (SITL), udpin:0.0.0.0:14550")
    g = ap.add_argument_group("dashboard")
    g.add_argument("--host", default="0.0.0.0", help="dashboard address (0.0.0.0 = reachable from the LAN)")
    g.add_argument("--http-port", type=int, default=8080)
    g.add_argument("--no-token", action="store_true", help="no dashboard token (only with --host 127.0.0.1)")
    g = ap.add_argument_group("camera / follow / faces")
    g.add_argument("--no-video", action="store_true")
    g.add_argument("--codec", default="h264", choices=["h264", "h265"], help="h264 = Gazebo, h265 = drone")
    g.add_argument("--video-port", type=int, default=5600)
    g.add_argument("--hfov", type=float, help="camera horizontal FOV in degrees (default 103)")
    g.add_argument("--no-faces", action="store_true")
    g.add_argument("--goto", metavar="NAME", help="Options on the controller = go to this enrolled person")
    g.add_argument("--no-wave", action="store_true", help="no lock-on by raising a hand at the drone")
    g = ap.add_argument_group("inputs")
    g.add_argument("--no-gamepad", action="store_true")
    g.add_argument("--no-voice", action="store_true", help="no voice at all (typed commands included)")
    g.add_argument("--whisper", default="large-v3-turbo", help="speech model ('none' = typed commands only)")
    g.add_argument("--whisper-device", default="auto")
    g.add_argument("--mic", action="store_true", help="mic on THIS machine: hold Create on the pad to talk")
    g.add_argument("--ollama", help="LLM for free-form phrasing, e.g. http://localhost:11434")
    g.add_argument("--llm-model", default="qwen2.5:7b-instruct")
    g.add_argument("--gestures", metavar="CAMERA", nargs="?", const="auto",
                   help="gesture camera: auto (Arducam), index, or path")
    g.add_argument("--pilot-facing", action="store_true", help="gestures: the drone faces the pilot")
    g.add_argument("--mcp-port", type=int, default=8765, help="MCP over HTTP (0 = off)")
    g.add_argument("--mcp-host", default="127.0.0.1", help="MCP has no auth: keep it on localhost/tunnel")
    g = ap.add_argument_group("safety")
    g.add_argument("--pilot-takeoff", action="store_true",
                   help="no automatic takeoff: pilot climbs in ALT_HOLD, then GUIDED (first real flights)")
    g.add_argument("--log", default="logs/decisions.jsonl")
    return ap


def main(argv: list[str] | None = None) -> None:
    args = build_parser().parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s", datefmt="%H:%M:%S")
    for noisy in ("httpx", "uvicorn", "mcp"):
        logging.getLogger(noisy).setLevel(logging.WARNING)
    if args.no_token and args.host not in ("127.0.0.1", "localhost", "::1"):
        raise SystemExit("--no-token is only allowed with --host 127.0.0.1 (anyone on the network could fly)")

    from ground.link import MavLink
    from ground.station import Station

    from .core import App
    from .web import DashboardServer, load_token

    print(f"connecting to {args.url} ...")
    link = MavLink(args.url)
    try:
        link.connect(timeout=120)
    except TimeoutError:
        raise SystemExit(f"No heartbeat from {args.url}. Is SITL running? (With Gazebo, SITL only starts "
                         "talking once Gazebo is up: check the run_gazebo_sitl.sh window.)") from None
    print("waiting for rangefinder + EKF origin ...")
    link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    if not link.ensure_origin(60):
        print("WARNING: EKF origin not confirmed yet; takeoff will be refused until it is")
    station = Station(link, log_path=args.log, assisted_takeoff=not args.pilot_takeoff)

    gallery = _gallery(args)
    voice = None if args.no_voice else _voice(args, station, gallery)
    app = App(station, voice=voice, gallery=gallery, goto_target=args.goto.lower() if args.goto else None)
    if voice is not None:
        app.components["voice"] = "typed commands" + ("" if voice.stt_status == "off" else " + speech")
    _camera(args, app, gallery)
    if args.gestures is not None:
        from ground.gesture.service import GestureService

        from ground.gesture.camera import resolve_camera

        cam = resolve_camera(args.gestures)
        app.gestures = GestureService(station, cam, pilot_facing=args.pilot_facing).start()
        app.components["gestures"] = f"camera {cam}"
    if not args.no_gamepad:
        _gamepad(app, mic=args.mic)
    if args.mcp_port:
        try:
            print(f"MCP: {app.start_mcp(args.mcp_host, args.mcp_port)}")
        except ImportError:
            app.components["mcp"] = "off (uv sync --extra mcp)"

    app.start_telemetry_log()
    token = None if args.no_token else load_token()
    server = DashboardServer(app, args.host, args.http_port, token)
    threading.Thread(target=server.serve_forever, daemon=True, name="wavelock-web").start()
    print("\nDashboard:")
    for host in _hosts(args.host):
        print(f"  http://{host}:{args.http_port}/" + (f"?token={token}" if token else ""))
    print("\nPS controller: L1+R1 KILL · hold X take off · O land · [] hold · /\\ manual · Options follow"
          + (" · hold Create talk" if args.mic else ""))
    print("Ctrl+C quits (the drone's GCS failsafe lands it if this program stops while flying).\n")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nshutting down ...")
    finally:
        server.shutdown()
        app.close()
        link.close()


# ---------------------------------------------------------------------- pieces
def _gallery(args):
    if args.no_faces:
        if args.goto:
            raise SystemExit("--goto needs faces (drop --no-faces)")
        return None
    from ground.faces import Gallery

    gallery = Gallery()
    if args.goto and args.goto.lower() not in gallery.people():
        enrolled = ", ".join(gallery.people()) or "nobody yet (python -m ground.faces enroll ...)"
        raise SystemExit(f"--goto {args.goto}: not enrolled. Enrolled: {enrolled}")
    return gallery


def _voice(args, station, gallery):
    from ground.voice.controller import VoiceController
    from ground.voice.llm import OllamaClient
    from ground.voice.service import VoiceService

    llm = OllamaClient(args.ollama, args.llm_model) if args.ollama else None
    if llm is not None:
        def warm():                                   # load the model now, and say if it won't fit
            llm.interpret("hold")
            if (warn := llm.gpu_warning()):
                log.warning(warn)
        threading.Thread(target=warm, daemon=True, name="wavelock-llm-warmup").start()
    factory = None
    if args.whisper != "none":
        names = list(gallery.people()) if gallery is not None else []

        def factory():
            from ground.voice.stt import Transcriber

            return Transcriber(args.whisper, device=args.whisper_device, names=names)

    names = gallery.people if gallery is not None else None        # re-read: enrolment can change
    return VoiceService(station, VoiceController(llm=llm, names=names), factory).load(background=True)


def _camera(args, app, gallery) -> None:
    if args.no_video:
        return
    try:
        from ground.follow import BehaviorRunner
        from ground.follow.camera import CameraPerception
        from ground.follow.controller import FollowController
        from ground.follow.detector import PersonDetector
        from ground.follow.types import CameraModel
        from ground.video import VideoSource

        matcher = None
        if gallery is not None and len(gallery):
            from ground.faces import FaceMatcher
            from ground.faces.engine import FaceEngine

            matcher = FaceMatcher(FaceEngine(), gallery)
        pose = None
        if not args.no_wave:
            try:
                from ground.follow.pose import PoseChecker

                pose = PoseChecker()
            except Exception as e:  # noqa: BLE001 - lock-on is optional
                log.warning("raise-a-hand lock-on off: %s", e)
        perception = CameraPerception(VideoSource(args.codec, args.video_port), PersonDetector(), matcher,
                                      pose)
    except Exception as e:  # noqa: BLE001 - fly without the camera features
        app.components["camera"] = f"off: {e}"
        log.warning("camera features off: %s", e)
        return
    cam = CameraModel(hfov_deg=args.hfov) if args.hfov else CameraModel()
    app.perception = perception
    app.station.behaviors = BehaviorRunner(app.station, perception, FollowController(cam=cam))
    app.station.behaviors.watch()           # ids while idle + raise-a-hand lock-on
    app.components["camera"] = f"waiting for RTP {args.codec} on UDP {args.video_port}"

    def open_when_ready():                     # the stream may start after us (drone powered on later)
        while not app._stop.is_set():
            try:
                perception.start()
                app.components["camera"] = f"RTP {args.codec} on UDP {args.video_port}" + (
                    f" · faces: {', '.join(gallery.people())}" if perception.matcher else "") + (
                    " · raise a hand to lock on" if perception.pose else "")
                return
            except Exception as e:  # noqa: BLE001
                app.components["camera"] = f"waiting for video ({e})"
                app._stop.wait(3)

    threading.Thread(target=open_when_ready, daemon=True, name="wavelock-video-open").start()


def _gamepad(app, mic: bool) -> None:
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    try:
        from ground.gamepad.live import Pad

        pad = Pad()
    except Exception as e:  # noqa: BLE001 - the dashboard still works without a controller
        app.components["gamepad"] = f"off: {e}"
        return
    app.attach_gamepad(pad, push_to_talk=mic)


def _hosts(bind: str) -> list[str]:
    if bind not in ("0.0.0.0", "::"):
        return [bind]
    hosts = [socket.gethostname()]
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            hosts.append(s.getsockname()[0])
    except OSError:
        pass
    return hosts + ["localhost"]


if __name__ == "__main__":
    main()
