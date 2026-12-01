"""Scripted demo against SITL (or the real drone, carefully):

    sim/run_sitl.sh &
    python -m ground.cli --url tcp:127.0.0.1:5760

Takes off to 1 m, flies a 0.5 m square, shows the arbiter refusing unsafe requests, lands.
Every decision is written to logs/decisions.jsonl.
"""

from __future__ import annotations

import argparse
import logging
import time

from ground.arbiter import Command
from ground.link import MavLink
from ground.station import Station


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    link = MavLink(args.url)
    link.connect(timeout=60)
    link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    if not link.ensure_origin(60):
        raise SystemExit(f"EKF origin not accepted: {link.statustext[-5:]}")
    st = Station(link)

    def say(cmd: Command, wait: float = 2.6):
        d = st.submit(cmd)
        mark = "ACCEPTED" if d.accepted else "REFUSED "
        print(f"  [{mark}] {cmd.source:>8} {cmd.action:<12} -> {d.reason}")
        time.sleep(wait)
        return d

    print("\n== takeoff ==")
    for _ in range(30):
        if say(Command(source="pilot_ui", action="arm_takeoff", confirmed=True), 3).accepted \
                and link.wait_for(lambda s: s.armed, 3):
            break
    link.wait_for(lambda s: abs(s.alt - 1.0) < 0.2, 30)
    print("\n== square ==")
    for dx, dy in [(0.5, 0), (0, 0.5), (-0.5, 0), (0, -0.5)]:
        say(Command(source="voice", action="move", dx=dx, dy=dy))
    print("\n== the safety layer ==")
    say(Command(source="mcp", action="move", dx=5.0), 0.6)
    say(Command(source="voice", action="move", dz=-1.5), 0.6)
    say(Command(source="gesture", action="move", dx=0.5, confidence=0.4), 0.6)
    print("\n== land ==")
    say(Command(source="voice", action="land"), 0)
    link.wait_for(lambda s: not s.armed, 45)
    s = link.snapshot()
    print(f"\nlanded: armed={s.armed} mode={s.mode}")
    link.close()


if __name__ == "__main__":
    main()
