"""SITL in Gazebo (JSON) mode gets its rangefinder from the physics side (rng_1).

Regression test for the ArduPilot 4.7.3 SITL JSON bug (rng_1 silently dropped -> 'Rangefinder 1: No
Data'), patched by sim/gazebo/patch_ardupilot.sh. Uses a fake JSON physics process, so no Gazebo/GPU.
Starts its own SITL on the default ports: don't run it while another SITL is up.

    WAVELOCK_ARDUPILOT=~/ardupilot pytest -m sitl tests/sitl/test_gazebo_json.py
"""

import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

AP = os.environ.get("WAVELOCK_ARDUPILOT")
pytestmark = [pytest.mark.sitl,
              pytest.mark.skipif(not AP, reason="set WAVELOCK_ARDUPILOT=<ardupilot checkout> to run")]
ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def gazebo_mode_sitl(tmp_path):
    ap = Path(AP).expanduser()
    fake = subprocess.Popen([sys.executable, str(ROOT / "sim/gazebo/fake_json_physics.py"),
                             "--range", "0.10"])
    defaults = ",".join([str(ap / "Tools/autotest/default_params/copter.parm"),
                         str(ROOT / "sim/sitl_indoor.parm"), str(ROOT / "sim/gazebo/gazebo.parm")])
    sitl = subprocess.Popen([str(ap / "build/sitl/bin/arducopter"), "--model", "JSON", "-I0",
                             "--home", "40.0,-75.0,0,0", "--defaults", defaults],
                            cwd=tmp_path, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(4)
    yield
    for p in (sitl, fake):
        p.kill()
        p.wait(10)


def test_rangefinder_from_physics_reaches_ardupilot(gazebo_mode_sitl):
    from pymavlink import mavutil

    m = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
    assert m.wait_heartbeat(timeout=30)
    m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 4, 1)
    rng, texts, end = None, [], time.time() + 45
    while time.time() < end and rng is None:
        x = m.recv_match(blocking=True, timeout=1)
        if x is None:
            continue
        if x.get_type() == "DISTANCE_SENSOR":
            rng = x.current_distance / 100.0          # cm -> m
        elif x.get_type() == "RANGEFINDER":
            rng = x.distance
        elif x.get_type() == "STATUSTEXT":
            texts.append(x.text)
    m.close()
    assert rng is not None, f"no rangefinder data (unpatched ArduPilot?): {texts[-5:]}"
    assert abs(rng - 0.10) < 0.02
    assert not any("Rangefinder 1: No Data" in t for t in texts[-10:])
