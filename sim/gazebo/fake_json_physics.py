"""Stand-in for the ArduPilot Gazebo plugin: a drone resting on the floor, speaking SITL's JSON protocol.

Lets you check the SITL <-> "Gazebo" path (e.g. that rng_1 reaches ArduPilot) on a machine with no GPU:
    python3 sim/gazebo/fake_json_physics.py &
    ~/ardupilot/build/sitl/bin/arducopter --model JSON \
        --defaults <copter.parm>,sim/sitl_indoor.parm,sim/gazebo/gazebo.parm
Used by tests/sitl/test_gazebo_json.py.
"""

from __future__ import annotations

import argparse
import json
import socket
import struct

MAGICS = (18458, 29569)   # 16- and 32-channel servo packets


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--range", type=float, default=0.10, help="rng_1 value in metres (omit with --no-range)")
    ap.add_argument("--no-range", action="store_true")
    ap.add_argument("--port", type=int, default=9002)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", args.port))
    t = 0.0
    while True:
        data, addr = sock.recvfrom(256)
        if len(data) < 8:
            continue
        magic, rate, _count = struct.unpack("<HHI", data[:8])
        if magic not in MAGICS:
            continue
        t += 1.0 / max(rate, 1)
        msg = {"timestamp": t, "imu": {"gyro": [0, 0, 0], "accel_body": [0, 0, -9.80665]},
               "position": [0, 0, 0], "quaternion": [1, 0, 0, 0], "velocity": [0, 0, 0]}
        if not args.no_range:
            msg["rng_1"] = args.range
        sock.sendto((json.dumps(msg) + "\n").encode(), addr)


if __name__ == "__main__":
    main()
