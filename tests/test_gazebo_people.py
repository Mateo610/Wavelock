"""Gazebo people/scenario generator (sim/gazebo/make_people.py), offline: a fake Fuel."""

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("make_people", ROOT / "sim/gazebo/make_people.py")
mp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mp)

DAE = b"""<?xml version="1.0"?><COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<library_images><image id="t"><init_from>../materials/textures/body.png</init_from></image></library_images>
<library_geometries/></COLLADA>"""


def texture():
    img = np.zeros((40, 40, 3), np.uint8)
    img[:20] = (140, 170, 220)         # skin (BGR)
    img[20:] = (90, 90, 90)            # grey clothes
    return img


def test_recolour_changes_clothes_not_skin():
    out = mp.recolour(texture(), hue=110, sat=190)        # blue outfit
    hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
    assert np.array_equal(out[:20], texture()[:20])        # skin untouched
    assert abs(int(hsv[30, 30, 0]) - 110) <= 2 and hsv[30, 30, 1] >= 180


def test_texture_refs_found():
    assert mp.texture_refs(DAE) == ["../materials/textures/body.png"]


def test_build_people_with_a_fake_fuel(tmp_path):
    png = cv2.imencode(".png", texture())[1].tobytes()
    asked = []

    def fake(url):
        asked.append(url)
        return png if url.endswith(".png") else DAE

    assert mp.build_people(tmp_path, get=fake)
    assert mp.FUEL.replace("meshes/", "materials/textures/body.png") in asked
    for anim in mp.ANIMS:
        for outfit in mp.OUTFITS:
            dae = (tmp_path / "meshes" / f"{anim}_{outfit}.dae").read_text()
            assert f">body_{outfit}.png<" in dae
            assert (tmp_path / "meshes" / f"body_{outfit}.png").exists()


def test_build_people_falls_back_without_internet(tmp_path):
    def offline(url):
        raise OSError("no network")

    assert mp.build_people(tmp_path, get=offline) is False


@pytest.mark.parametrize("scenario,actors", [("crossing", 2), ("bookshelf", 2), ("crowd", 4)])
@pytest.mark.parametrize("local", [True, False])
def test_scenario_worlds_are_valid(scenario, actors, local):
    template = (ROOT / "sim/gazebo/worlds/wavelock_room.sdf").read_text()
    world = ET.fromstring(mp.make_world(template, scenario, local).split("?>", 1)[-1]).find("world")
    assert world.get("name") == f"scenario_{scenario}"             # = file name (camera topic needs it)
    found = world.findall("actor")
    assert len(found) == actors
    skins = {a.find("skin/filename").text for a in found}
    assert all(s.startswith("model://wavelock_people/") for s in skins) == local
    assert len(skins) == (actors if local and scenario != "crowd" else len(skins))
    assert world.find("include/uri").text == "model://wavelock_iris"
    for a in found:                                                 # waypoint times only go forward
        times = [float(w.find("time").text) for w in a.iter("waypoint")]
        assert times == sorted(times)
