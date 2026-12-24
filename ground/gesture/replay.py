"""Replay recorded (or synthetic) gesture sessions through the engine — optionally flying SITL.

    python -m ground.gesture.replay data/gestures/session1.jsonl                # print events
    python -m ground.gesture.replay data/gestures/session1.jsonl --url tcp:127.0.0.1:5760

    python -m ground.gesture.replay --demo --url tcp:127.0.0.1:5760             # scripted synthetic flight
"""

from __future__ import annotations

import argparse
import json
import logging
import time
from collections.abc import Callable, Iterator

from .classifier import Hand
from .engine import EngineConfig, GestureEngine
from .live import hands_from_json
from .synth import synth_hand

FPS = 30


def frames_from_file(path: str) -> Iterator[tuple[float, list[Hand]]]:
    with open(path) as f:
        for line in f:
            rec = json.loads(line)
            yield rec["t"], hands_from_json(rec["hands"])


# (description, seconds, hands-factory, seconds to wait afterwards with no hands)
DEMO_SCRIPT: list[tuple[str, float, Callable[[], list[Hand]], float]] = [
    ("open palm (2 s) -> takeoff", 2.3, lambda: [synth_hand("open_palm")], 3.0),
    ("two fingers right -> keep moving right", 2.4, lambda: [synth_hand("vsign", "right")], 2.0),
    ("two fingers left -> keep moving left", 2.4, lambda: [synth_hand("vsign", "left")], 2.0),
    ("two fingers up -> keep climbing", 2.4, lambda: [synth_hand("vsign", "up")], 2.0),
    ("two fingers down -> keep descending", 2.4, lambda: [synth_hand("vsign", "down")], 3.0),
    ("fist -> motor kill", 1.2, lambda: [synth_hand("fist")], 0.5),
]


def demo_frames(realtime: bool = True) -> Iterator[tuple[float, list[Hand], str]]:
    """Scripted gesture session at 30 fps. realtime=False uses simulated time (instant, for tests)."""
    t = time.monotonic()
    for desc, secs, factory, rest in DEMO_SCRIPT:
        for phase, dur, fac in ((desc, secs, factory), ("(hands down)", rest, list)):
            for _ in range(int(dur * FPS)):
                if realtime:
                    time.sleep(1 / FPS)
                    t = time.monotonic()
                else:
                    t += 1 / FPS
                yield t, fac(), phase


def run(frames, station=None, cfg: EngineConfig | None = None) -> list[tuple[str, str]]:
    engine = GestureEngine(cfg)
    log = []
    last_phase = None
    for item in frames:
        t, hands = item[0], item[1]
        phase = item[2] if len(item) > 2 else None
        if phase and phase != last_phase and phase != "(hands down)":
            print(f"\n> {phase}")
        last_phase = phase
        for ev in engine.update(t, hands):
            if ev.gesture == "kill":
                if station is None:
                    msg = ev.note
                else:
                    station.kill()
                    msg = "motors stopped"
            elif ev.command is None:
                msg = ev.note
            elif station is None:
                msg = f"(dry run) {ev.command.action}"
            else:
                d = station.submit(ev.command)
                msg = ("ACCEPTED " if d.accepted else "REFUSED ") + d.reason
            print(f"  [{ev.gesture}] {msg}")
            log.append((ev.gesture, msg))
    return log


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("file", nargs="?")
    ap.add_argument("--demo", action="store_true")
    ap.add_argument("--url")
    args = ap.parse_args()
    logging.basicConfig(level=logging.WARNING)
    station = None
    if args.url:
        from ground.link import MavLink
        from ground.station import Station
        link = MavLink(args.url)
        link.connect(timeout=60)
        link.wait_for(lambda s: s.rangefinder_m is not None, 60)
        link.ensure_origin(60)
        station = Station(link)
    frames = demo_frames(realtime=True) if args.demo else frames_from_file(args.file)
    run(frames, station)
    if station:
        station.link.wait_for(lambda s: not s.armed, 45)
        s = station.link.snapshot()
        print(f"\nfinal: armed={s.armed} mode={s.mode} pos=({s.x:.2f}, {s.y:.2f}) yaw={s.yaw_deg:.0f}°")


if __name__ == "__main__":
    main()
