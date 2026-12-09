"""The real drone and the simulator must fly with the same rules.

Everything that decides *behaviour* (failsafes, fence, speed limits, EKF sources, no-receiver handling)
must be identical in firmware/params/wavelock_real.parm and sim/sitl_indoor.parm; otherwise the SITL
flight tests prove nothing about the real drone. Sensor *drivers* legitimately differ (SITL vs MAVLink).
"""

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
REAL = ROOT / "firmware/params/wavelock_real.parm"
SIM = ROOT / "sim/sitl_indoor.parm"

spec = importlib.util.spec_from_file_location("check_params", ROOT / "firmware/params/check_params.py")
check_params = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check_params)

MUST_MATCH = [
    "COMPASS_ENABLE", "EK3_SRC1_YAW", "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_POSZ", "EK3_SRC1_VELZ",
    "RNGFND1_ORIENT", "RNGFND1_MAX",
    "FS_THR_ENABLE", "FS_GCS_ENABLE", "FS_GCS_TIMEOUT", "FS_OPTIONS", "FS_EKF_ACTION", "BATT_FS_LOW_ACT",
    "RC_OVERRIDE_TIME", "LAND_REPOSITION",
    "FENCE_ENABLE", "FENCE_TYPE", "FENCE_ALT_MAX", "FENCE_MARGIN", "FENCE_ACTION",
    "LOIT_SPEED_MS", "WP_SPD", "WP_YAW_BEHAVIOR", "PILOT_SPD_UP", "ATC_ANGLE_MAX",
]


def values(path):
    return {name: value for _, name, value, _ in check_params.parse_parm(path)}


@pytest.mark.parametrize("name", MUST_MATCH)
def test_sim_flies_with_the_real_drones_rules(name):
    real, sim = values(REAL), values(SIM)
    assert name in real, f"{name} missing from the real param file"
    assert name in sim, f"{name} missing from the SITL param file"
    assert real[name] == sim[name], f"{name}: real {real[name]} != sim {sim[name]}"


def test_real_drone_uses_real_sensor_drivers():
    real = values(REAL)
    assert real["FLOW_TYPE"] == 5 and real["RNGFND1_TYPE"] == 10       # MAVLink (MTF-01), not SITL
    assert not any(n.startswith("SIM_") for n in real)


def test_no_parameter_set_twice():
    for path in (REAL, SIM):
        names = [n for _, n, _, _ in check_params.parse_parm(path)]
        assert len(names) == len(set(names)), path


PDEF = Path.home() / "ardupilot" / "apm.pdef.json"


@pytest.mark.skipif(not PDEF.exists(), reason="generate ~/ardupilot/apm.pdef.json (see check_params.py)")
def test_every_name_exists_in_ardupilot_4_7_3():
    meta = check_params.load_meta(PDEF)
    problems = [p for f in (REAL, SIM, ROOT / "sim/gazebo/gazebo.parm") for p in check_params.check(f, meta)]
    assert not problems, "\n".join(problems)
