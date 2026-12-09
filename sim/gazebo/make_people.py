"""Distinct-looking people + test scenarios for the Gazebo room. Run once on Pablo (needs internet):

    python3 sim/gazebo/make_people.py
    WORLD=scenario_crossing.sdf  bash sim/gazebo/run_gazebo_sitl.sh   # Sam walks between you and Andy
    WORLD=scenario_bookshelf.sdf bash sim/gazebo/run_gazebo_sitl.sh   # Andy goes behind a bookshelf, back
    WORLD=scenario_crowd.sdf     bash sim/gazebo/run_gazebo_sitl.sh   # 4 people: go-to / checking faces

Why: the stock room's three people share ONE mesh and ONE texture, so the tracker's clothing-based
re-identification has nothing to tell them apart by. This downloads Gazebo's actor mesh once, makes
coloured copies of its texture (clothes recoloured, skin left alone), and writes scenario worlds that use
them (models/wavelock_people, worlds/scenario_*.sdf; both git-ignored, regenerate any time).

Faces: rendered faces are too low-detail for face recognition, so names in Gazebo still don't come from
faces. These scenarios test detection, tracking and re-ID on real rendered images; the SITL virtual-camera
flights (tests/sitl/test_follow_flight.py) test the same behaviours with names.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
FUEL = "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/"
ANIMS = ("walk", "talk_b")
OUTFITS = {               # name -> clothes hue (OpenCV 0..180), saturation, brightness scale
    "red": (0, 190, 1.0), "blue": (110, 190, 1.0), "green": (60, 170, 0.9), "yellow": (25, 200, 1.1),
}
COLLADA_NS = "{http://www.collada.org/2005/11/COLLADASchema}"


# ---------------------------------------------------------------------- textures
def texture_refs(dae: bytes) -> list[str]:
    """Image files a COLLADA file points at (library_images/image/init_from)."""
    root = ET.fromstring(dae)
    refs = []
    for el in root.iter():
        if el.tag in (f"{COLLADA_NS}init_from", "init_from") and el.text and re.search(
                r"\.(png|jpe?g|tga|bmp)$", el.text.strip(), re.I):
            refs.append(el.text.strip())
    return list(dict.fromkeys(refs))


def recolour(img, hue: int, sat: int, gain: float = 1.0):
    """New clothes, same person: every pixel that isn't skin gets the outfit's hue; shading is kept."""
    import cv2
    import numpy as np

    alpha = img[..., 3:] if img.ndim == 3 and img.shape[2] == 4 else None
    bgr = img[..., :3]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    skin = (((h <= 25) | (h >= 170)) & (s >= 30) & (s <= 170) & (v >= 70))
    clothes = ~skin & (v >= 25)
    hsv[..., 0] = np.where(clothes, hue, h)
    hsv[..., 1] = np.where(clothes, np.maximum(s, sat), s)
    hsv[..., 2] = np.where(clothes, np.clip(v * gain, 0, 255), v)
    out = np.where(clothes[..., None], cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR), bgr)
    return np.concatenate([out, alpha], axis=2) if alpha is not None else out


def fetch(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=60) as r:
        return r.read()


def build_people(out: Path, get=fetch) -> bool:
    """models/wavelock_people/meshes/{walk,talk_b}_{outfit}.dae + recoloured textures. False = fell back."""
    meshes = out / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    (out / "model.config").write_text(
        '<?xml version="1.0"?><model><name>wavelock_people</name><version>1.0</version>'
        '<sdf version="1.9">model.sdf</sdf><description>Recoloured Gazebo actors (generated)</description>'
        '</model>\n')
    (out / "model.sdf").write_text('<?xml version="1.0"?><sdf version="1.9"><model name="wavelock_people">'
                                   '<static>true</static><link name="l"/></model></sdf>\n')
    try:
        import cv2
        import numpy as np

        for anim in ANIMS:
            url = FUEL + f"{anim}.dae"
            dae = get(url)
            (meshes / f"{anim}.dae").write_bytes(dae)
            text = dae.decode("utf-8")
            for ref in texture_refs(dae):
                tex_url = urllib.parse.urljoin(url, ref)
                local = Path(urllib.parse.urlparse(tex_url).path).name
                raw = np.frombuffer(get(tex_url), np.uint8)
                img = cv2.imdecode(raw, cv2.IMREAD_UNCHANGED)
                if img is None:
                    raise RuntimeError(f"can't decode texture {tex_url}")
                for outfit, (hue, sat, gain) in OUTFITS.items():
                    name = f"{Path(local).stem}_{outfit}.png"
                    cv2.imwrite(str(meshes / name), recolour(img, hue, sat, gain))
                text = text.replace(f">{ref}<", f">@{local}@<")
            for outfit in OUTFITS:
                variant = re.sub(r"@([^@<]+)@", lambda m, o=outfit: f"{Path(m.group(1)).stem}_{o}.png", text)
                (meshes / f"{anim}_{outfit}.dae").write_text(variant)
        return True
    except Exception as e:  # noqa: BLE001 - worlds still work, the people just look alike
        print(f"WARNING: couldn't make recoloured people ({e}); scenarios will use the stock look")
        return False


# ---------------------------------------------------------------------- worlds
def skin(anim: str, outfit: str, local: bool) -> str:
    return f"model://wavelock_people/meshes/{anim}_{outfit}.dae" if local else FUEL + f"{anim}.dae"


def actor_walking(name: str, outfit: str, points: list[tuple[float, float, float]], local: bool,
                  delay: float = 0.0) -> str:
    """points: (x, y, seconds to stay there). Walks 1 m/s between them, turning in place, and loops."""
    wps, t = [], 0.0
    pts = points + [points[0]]
    yaw = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    for i, (x, y, stay) in enumerate(pts[:-1]):
        nx, ny, _ = pts[i + 1]
        new_yaw = math.atan2(ny - y, nx - x)
        wps.append((t, x, y, yaw))
        if stay > 0:
            t += stay
            wps.append((t, x, y, yaw))
        t += 0.5
        wps.append((t, x, y, new_yaw))
        yaw = new_yaw
        t += math.hypot(nx - x, ny - y) / 1.0
    wps.append((t, pts[-1][0], pts[-1][1], yaw))
    s = skin("walk", outfit, local)
    body = "".join(f"<waypoint><time>{tt:.2f}</time><pose>{x:.2f} {y:.2f} 1.0 0 0 {yw:.3f}</pose></waypoint>"
                   for tt, x, y, yw in wps)
    return (f'    <actor name="{name}">\n      <skin><filename>{s}</filename><scale>1.0</scale></skin>\n'
            f'      <animation name="walk"><filename>{s}</filename>'
            f'<interpolate_x>true</interpolate_x></animation>\n'
            f'      <script><loop>true</loop><delay_start>{delay}</delay_start>'
            f'<auto_start>true</auto_start>\n'
            f'        <trajectory id="0" type="walk" tension="0.6">{body}</trajectory></script>\n'
            f'    </actor>\n')


def actor_standing(name: str, outfit: str, x: float, y: float, yaw: float, local: bool) -> str:
    s = skin("talk_b", outfit, local)
    return (f'    <actor name="{name}">\n      <skin><filename>{s}</filename><scale>1.0</scale></skin>\n'
            f'      <animation name="talk_b"><filename>{s}</filename><scale>0.055</scale>'
            f'<interpolate_x>true</interpolate_x></animation>\n'
            f'      <script><loop>true</loop><auto_start>true</auto_start><trajectory id="0" type="talk_b">'
            f'<waypoint><time>0</time><pose>{x} {y} 1.0 0 0 {yaw:.3f}</pose></waypoint>'
            f'<waypoint><time>60</time><pose>{x} {y} 1.0 0 0 {yaw:.3f}</pose></waypoint>'
            f'</trajectory></script>\n    </actor>\n')


BOOKSHELF = '''    <model name="bookshelf"><static>true</static><pose>0.8 3.0 1.0 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>1.4 0.35 2.0</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>1.4 0.35 2.0</size></box></geometry>
          <material><ambient>0.40 0.26 0.14 1</ambient><diffuse>0.40 0.26 0.14 1</diffuse></material></visual>
      </link></model>
'''
FACING_DRONE = -math.pi / 2           # drone at the origin, people up the +Y axis looking back at it

# The drone starts at the origin facing +Y. x = right, y = forward (as seen from the drone).
SCENARIOS = {
    "crossing": lambda L: (
        actor_standing("andy", "red", 0.0, 2.6, FACING_DRONE, L)
        + actor_walking("sam", "blue", [(-3.0, 1.3, 3.0), (3.0, 1.3, 3.0)], L)),
    "bookshelf": lambda L: (
        BOOKSHELF
        + actor_walking("andy", "red", [(-0.3, 2.6, 4.0), (0.8, 3.7, 2.0), (2.1, 3.0, 4.0)], L)
        + actor_standing("sam", "blue", -1.9, 2.2, FACING_DRONE, L)),
    "crowd": lambda L: (
        actor_standing("sam", "blue", -0.4, 3.3, FACING_DRONE, L)
        + actor_standing("matt", "yellow", -2.6, 1.0, 0.0, L)
        + actor_walking("andy", "red", [(2.6, 1.6, 5.0), (2.6, 3.2, 5.0)], L)
        + actor_walking("jo", "green", [(-3.0, -1.5, 2.0), (-3.0, 2.5, 2.0)], L, delay=3.0)),
}


def make_world(template: str, scenario: str, local: bool) -> str:
    """The stock room with its people swapped for the scenario's (world name = file name)."""
    world = re.sub(r"\s*<actor name=.*?</actor>\n?", "\n", template, flags=re.S)
    world = world.replace('<world name="wavelock_room">', f'<world name="scenario_{scenario}">', 1)
    people = SCENARIOS[scenario](local)
    i = world.index("    <include>")
    note = f"    <!-- scenario: {scenario} (generated by make_people.py) -->\n"
    return world[:i] + note + people + "\n" + world[i:]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-download", action="store_true", help="worlds only, stock-looking people")
    args = ap.parse_args(argv)
    local = False if args.no_download else build_people(HERE / "models" / "wavelock_people")
    template = (HERE / "worlds" / "wavelock_room.sdf").read_text()
    for name in SCENARIOS:
        out = HERE / "worlds" / f"scenario_{name}.sdf"
        out.write_text(make_world(template, name, local))
        ET.fromstring(out.read_text().split("?>", 1)[-1])          # well-formed, or fail loudly here
        print(f"wrote {out.relative_to(HERE.parent.parent)}")
    print("\nRun one:  WORLD=scenario_crossing.sdf bash sim/gazebo/run_gazebo_sitl.sh")
    print("Watch:    uv run python -m ground.follow.live --detect-only   (ids should stay put)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
