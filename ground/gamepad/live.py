"""Fly with a PS4/PS5 controller plugged into (or paired with) the ground station.

    python -m ground.gamepad.live --show                          # check the controller: sticks + buttons
    python -m ground.gamepad.live --url tcp:127.0.0.1:5760        # SITL / Gazebo
    python -m ground.gamepad.live --url udpin:0.0.0.0:14550       # real drone (wfb-ng MAVLink on Pablo)

Controls: L1+R1 = KILL · hold X = take off · O = land · [] = hold · /\\ = manual sticks on/off
Manual (LOITER): left stick = climb/descend + yaw, right stick = move. Let go = it stops and holds.
Works with no window focus and over plain SSH (pygame runs headless).
"""

from __future__ import annotations

import argparse
import logging
import os
import time

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

from ground.gamepad.controller import Frame, GamepadController  # noqa: E402

BUTTONS = ("a", "b", "x", "y", "leftshoulder", "rightshoulder", "back", "start", "guide")
PS_NAMES = {"a": "X", "b": "O", "x": "[]", "y": "/\\", "leftshoulder": "L1", "rightshoulder": "R1",
            "back": "Create/Share", "start": "Options", "guide": "PS"}
HZ = 50


class Pad:
    """SDL GameController: standard button/axis names, so PS4 and PS5 map identically."""

    def __init__(self):
        import pygame
        from pygame._sdl2 import controller

        self.pg, self.ctl = pygame, controller
        pygame.display.init()      # event pump needs the (dummy) video subsystem
        controller.init()
        self.pad = None

    def poll(self, t: float) -> Frame:
        pg, ctl = self.pg, self.ctl
        pg.event.pump()
        if self.pad is not None and not self.pad.attached():
            self.pad = None
        if self.pad is None:
            for i in range(ctl.get_count()):
                if ctl.is_controller(i):
                    self.pad = ctl.Controller(i)
                    print(f"controller connected: {ctl.name_forindex(i)}")
                    break
        if self.pad is None:
            return Frame(t=t, connected=False)

        def ax(a):
            return max(-1.0, min(1.0, self.pad.get_axis(a) / 32767.0))

        buttons = frozenset(b for b in BUTTONS
                            if self.pad.get_button(getattr(pg, f"CONTROLLER_BUTTON_{b.upper()}")))
        return Frame(t=t, lx=ax(pg.CONTROLLER_AXIS_LEFTX), ly=ax(pg.CONTROLLER_AXIS_LEFTY),
                     rx=ax(pg.CONTROLLER_AXIS_RIGHTX), ry=ax(pg.CONTROLLER_AXIS_RIGHTY), buttons=buttons)


def show(pad: Pad) -> None:
    print("Move sticks / press buttons. Ctrl+C quits.")
    while True:
        f = pad.poll(time.monotonic())
        if not f.connected:
            print("\rwaiting for controller (USB cable or Bluetooth pairing)...", end="", flush=True)
        else:
            names = " ".join(PS_NAMES[b] for b in sorted(f.buttons)) or "-"
            print(f"\rL ({f.lx:+.2f},{f.ly:+.2f})  R ({f.rx:+.2f},{f.ry:+.2f})  buttons: {names:<30}",
                  end="", flush=True)
        time.sleep(0.05)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", help="MAVLink connection")
    ap.add_argument("--show", action="store_true", help="just print sticks/buttons (no drone)")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", datefmt="%H:%M:%S")

    pad = Pad()
    if args.show or not args.url:
        if not args.url and not args.show:
            print("no --url given: showing controller input only")
        show(pad)
        return

    from ground.link import MavLink
    from ground.station import Station

    link = MavLink(args.url)
    link.connect(timeout=60)
    link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    link.ensure_origin(60)
    gc = GamepadController(Station(link))
    print(__doc__.split("Controls:")[1].split("Works")[0].strip())
    shown = 0
    try:
        while True:
            now = time.monotonic()
            f = pad.poll(now)
            gc.update(f)
            for msg in gc.events[shown:]:
                print(f"  {msg}")
            shown = len(gc.events)
            time.sleep(1 / HZ)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == "__main__":
    main()
