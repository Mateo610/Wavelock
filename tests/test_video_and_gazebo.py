import socket
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from ground.video import rtp_payload_type, sdp_for, sniff_payload_type

ROOT = Path(__file__).resolve().parents[1]
GZ = ROOT / "sim" / "gazebo"


def test_sdp_h264_default():
    s = sdp_for()
    assert "m=video 5600 RTP/AVP 96" in s
    assert "a=rtpmap:96 H264/90000" in s


def test_sdp_h265_real_drone():
    assert "a=rtpmap:97 H265/90000" in sdp_for("h265", payload=97)


@pytest.mark.parametrize("kw", [{"codec": "vp8"}, {"port": 0}, {"payload": 12}])
def test_sdp_rejects_bad_input(kw):
    with pytest.raises(ValueError):
        sdp_for(**kw)


def rtp(pt: int, seq: int = 1) -> bytes:
    return bytes([0x80, pt & 0x7F]) + seq.to_bytes(2, "big") + b"\x00" * 8 + b"payload"


def test_rtp_payload_type_parsing():
    assert rtp_payload_type(rtp(97)) == 97
    assert rtp_payload_type(rtp(96)) == 96
    assert rtp_payload_type(b"\x00" * 20) is None          # not RTP v2
    assert rtp_payload_type(b"\x80\x60") is None          # too short


def test_sniff_reads_the_senders_payload_type():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    stop = threading.Event()

    def send():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            n = 0
            while not stop.is_set():
                tx.sendto(rtp(97, n), ("127.0.0.1", port))
                n += 1
                time.sleep(0.02)

    t = threading.Thread(target=send, daemon=True)
    t.start()
    try:
        assert sniff_payload_type(port, timeout=2.0) == 97
    finally:
        stop.set()
        t.join(1)


def test_sniff_gives_up_quietly_without_a_stream():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    assert sniff_payload_type(port, timeout=0.5) is None


def test_world_parses_and_has_drone_and_people():
    world = ET.parse(GZ / "worlds" / "wavelock_room.sdf").getroot().find("world")
    assert world.get("name") == "wavelock_room"
    assert [i.findtext("uri") for i in world.findall("include")] == ["model://wavelock_iris"]
    assert len(world.findall("actor")) == 3
    names = {m.get("name") for m in world.findall("model")}
    assert {"floor", "wall_n", "wall_s", "wall_e", "wall_w", "couch"} <= names
    run = (GZ / "run_gazebo_sitl.sh").read_text()
    assert "wavelock_iris" in run and "FOLLOW" in run and "/gui/track" in run
    gazebo_parm = (GZ / "gazebo.parm").read_text()
    assert "WP_SPD 2.5" in gazebo_parm and "WP_ACC 5.0" in gazebo_parm and "WP_JERK 10" in gazebo_parm


def test_actors_stand_inside_the_room():
    world = ET.parse(GZ / "worlds" / "wavelock_room.sdf").getroot().find("world")
    for actor in world.findall("actor"):
        for pose in actor.iter("pose"):
            x, y = map(float, pose.text.split()[:2])
            assert abs(x) < 11.9 and abs(y) < 11.9, (actor.get("name"), x, y)


APG = Path.home() / "ardupilot_gazebo"


@pytest.mark.skipif(not (APG / "models" / "iris_with_gimbal" / "model.sdf").exists(),
                    reason="needs a clone of ArduPilot/ardupilot_gazebo in ~")
def test_make_model_removes_gimbal_and_adds_camera():
    import importlib.util

    spec = importlib.util.spec_from_file_location("make_model", GZ / "make_model.py")
    mm = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mm)
    tree = mm.build(APG / "models" / "iris_with_gimbal" / "model.sdf", udp_host="100.64.0.2")
    xml = ET.tostring(tree.getroot(), encoding="unicode")
    assert "gimbal" not in xml
    model = tree.getroot().find("model")
    ap = next(p for p in model.findall("plugin") if p.get("name") == "ArduPilotPlugin")
    assert sorted(c.get("channel") for c in ap.findall("control")) == ["0", "1", "2", "3"]
    cam = model.find("link[@name='fpv_camera_link']")
    assert cam.find("sensor").get("type") == "camera"
    assert cam.findtext(".//udp_host") == "100.64.0.2"
    assert cam.findtext(".//udp_port") == "5600"
    # SITL in Gazebo (JSON) mode only gets a rangefinder if the plugin forwards a lidar as rng_1
    rf = model.find("link[@name='rangefinder_link']/sensor")
    assert rf.get("type") == "gpu_lidar"
    topic = rf.findtext("topic")
    fwd = ap.find("sensor")
    assert fwd.findtext("type") == "range" and fwd.findtext("index") == "1" and fwd.findtext("topic") == topic
