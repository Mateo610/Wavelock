"""Open the drone's RTP/UDP video with plain pip OpenCV (its FFmpeg backend), no GStreamer build needed.

FFmpeg can't guess codec details from raw RTP, so we hand it a tiny SDP file describing the stream.
Both sources use port 5600. The dynamic payload type is read from the stream (sniff_payload_type):
  - Gazebo sim:   H.264 (GstCameraPlugin, rtph264pay)
  - Real drone:   H.265 (OpenIPC majestic -> wfb-ng -> RTL8812AU on the laptop/Pablo)
"""

from __future__ import annotations

import os
import socket
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

CODECS = {"h264": "H264", "h265": "H265"}


def sdp_for(codec: str = "h264", port: int = 5600, payload: int = 96, host: str = "127.0.0.1") -> str:
    codec = codec.lower()
    if codec not in CODECS:
        raise ValueError(f"codec must be one of {sorted(CODECS)}, got {codec!r}")
    if not 1 <= port <= 65535:
        raise ValueError(f"bad port {port}")
    if not 96 <= payload <= 127:
        raise ValueError(f"RTP dynamic payload type must be 96-127, got {payload}")
    return (
        "v=0\r\n"
        f"o=- 0 0 IN IP4 {host}\r\n"
        "s=wavelock\r\n"
        f"c=IN IP4 {host}\r\n"
        "t=0 0\r\n"
        f"m=video {port} RTP/AVP {payload}\r\n"
        f"a=rtpmap:{payload} {CODECS[codec]}/90000\r\n"
    )


def rtp_payload_type(packet: bytes) -> int | None:
    """RTP payload type from a raw packet (RFC 3550: version 2, PT = low 7 bits of byte 1)."""
    if len(packet) < 12 or packet[0] >> 6 != 2:
        return None
    return packet[1] & 0x7F


def sniff_payload_type(port: int, timeout: float = 3.0) -> int | None:
    """Listen briefly on the video port and read the payload type the sender actually uses.

    OpenIPC (real drone) and GstCameraPlugin (Gazebo) don't promise a fixed dynamic payload type, and
    FFmpeg ignores RTP whose type doesn't match the SDP: the viewer just hangs with no error (tested).
    Must run before FFmpeg binds the port.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("0.0.0.0", port))
        sock.settimeout(0.25)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                pt = rtp_payload_type(sock.recv(2048))
            except TimeoutError:
                continue
            if pt is not None and 96 <= pt <= 127:
                return pt
        return None
    finally:
        sock.close()


@dataclass
class VideoSource:
    codec: str = "h264"
    port: int = 5600
    payload: int | None = None      # None = read it from the stream (falls back to 96)

    def __post_init__(self) -> None:
        self._cap = None
        self._sdp_path: Path | None = None

    def open(self):
        import cv2  # optional extra: pip install -e .[vision]

        if self.payload is None:
            self.payload = sniff_payload_type(self.port) or 96
        fd, path = tempfile.mkstemp(prefix="wavelock-", suffix=".sdp")
        with os.fdopen(fd, "w") as f:
            f.write(sdp_for(self.codec, self.port, self.payload))
        self._sdp_path = Path(path)
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "protocol_whitelist;file,udp,rtp")
        self._cap = cv2.VideoCapture(str(self._sdp_path), cv2.CAP_FFMPEG)
        if not self._cap.isOpened():
            self.close()
            raise RuntimeError(f"could not open RTP {self.codec} on UDP {self.port} (is the stream running?)")
        return self

    def read(self):
        """Return (ok, frame_bgr)."""
        if self._cap is None:
            raise RuntimeError("call open() first")
        return self._cap.read()

    def frames(self, max_frames: int | None = None):
        n = 0
        while max_frames is None or n < max_frames:
            ok, frame = self.read()
            if not ok:
                time.sleep(0.01)
                continue
            n += 1
            yield frame

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        if self._sdp_path is not None:
            self._sdp_path.unlink(missing_ok=True)
            self._sdp_path = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *exc) -> None:
        self.close()
