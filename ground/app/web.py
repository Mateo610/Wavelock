"""Dashboard web server (standard library only): the page, a JSON API, and MJPEG video.

Anyone who can reach this port could fly the drone, so every request needs the dashboard token: open the
URL the app prints once (…/?token=…), the page stores it in a SameSite=Strict cookie and drops it from the
address bar. POSTs also need an `X-Wavelock: 1` header, which a cross-site form can't send.
"""

from __future__ import annotations

import hmac
import json
import logging
import os
import secrets
import time
from http import cookies
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from .core import BadRequest

log = logging.getLogger("wavelock.web")

PAGE = Path(__file__).with_name("dashboard.html")
TOKEN_FILE = Path.home() / ".config" / "wavelock" / "dashboard_token"
COOKIE = "wl_token"
MAX_JSON = 64 * 1024
MAX_AUDIO = 16000 * 4 * 16           # 16 s of float32 mono 16 kHz
MJPEG_FPS = 12


def load_token(path: Path = TOKEN_FILE) -> str:
    """A random token kept between runs (so a bookmarked dashboard URL keeps working)."""
    try:
        tok = path.read_text().strip()
        if len(tok) >= 16:
            return tok
    except OSError:
        pass
    tok = secrets.token_urlsafe(18)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(tok + "\n")
    os.chmod(path, 0o600)
    return tok


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, app, host: str = "0.0.0.0", port: int = 8080, token: str | None = None):
        self.app = app
        self.token = token
        super().__init__((host, port), Handler)


class Handler(BaseHTTPRequestHandler):
    server: DashboardServer
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):  # noqa: D102 - keep the terminal for flight messages
        log.debug("%s " + fmt, self.address_string(), *args)

    # ------------------------------------------------------------------ auth
    def _token_ok(self, query: dict) -> bool:
        want = self.server.token
        if want is None:
            return True
        offered = []
        if "token" in query:
            offered.append(query["token"][0])
        if self.headers.get("X-Wavelock-Token"):
            offered.append(self.headers["X-Wavelock-Token"])
        jar = cookies.SimpleCookie(self.headers.get("Cookie", ""))
        if COOKIE in jar:
            offered.append(jar[COOKIE].value)
        return any(hmac.compare_digest(o.encode(), want.encode()) for o in offered)

    # ------------------------------------------------------------------ responses
    def _send(self, code: int, body: bytes, ctype: str, extra: dict | None = None) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def _json(self, code: int, obj) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json")

    # ------------------------------------------------------------------ GET
    def do_GET(self):  # noqa: N802
        url = urlparse(self.path)
        query = parse_qs(url.query)
        if not self._token_ok(query):
            if url.path == "/":
                msg = b"<h1>Wavelock</h1><p>Open the URL the app printed (it ends in ?token=...).</p>"
                return self._send(401, msg, "text/html; charset=utf-8")
            return self._json(401, {"error": "token required"})
        if url.path == "/" and "token" in query and self.server.token:
            # remember the token in a cookie, then drop it from the address bar
            c = f"{COOKIE}={self.server.token}; Path=/; HttpOnly; SameSite=Strict; Max-Age=31536000"
            return self._send(303, b"", "text/plain", {"Location": "/", "Set-Cookie": c})
        if url.path == "/":
            return self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        if url.path == "/logs":
            return self._send(200, self.server.app.log_report().encode(), "text/html; charset=utf-8")
        if url.path == "/api/state":
            return self._json(200, self.server.app.state())
        if url.path == "/video.mjpg":
            return self._mjpeg(self.server.app.video_frame)
        if url.path == "/gesture.mjpg":
            return self._mjpeg(self.server.app.gesture_frame)
        if url.path == "/question.jpg":
            img = self.server.app.question_image()
            if img is None:
                return self._json(404, {"error": "no question open"})
            import cv2

            return self._send(200, cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes(),
                              "image/jpeg")
        self._json(404, {"error": "not found"})

    def _mjpeg(self, get_frame) -> None:
        try:
            import cv2
        except ImportError:
            return self._json(404, {"error": "video needs opencv (uv sync --extra vision)"})
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        placeholder = _placeholder()
        try:
            while True:
                t = time.monotonic()
                frame = get_frame()
                if frame is None:
                    jpg = placeholder
                else:
                    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    jpg = buf.tobytes() if ok else placeholder
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                self.wfile.flush()
                time.sleep(max(0.0, (1.0 if frame is None else 1.0 / MJPEG_FPS) - (time.monotonic() - t)))
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            return

    # ------------------------------------------------------------------ POST
    def do_POST(self):  # noqa: N802
        url = urlparse(self.path)
        if not self._token_ok(parse_qs(url.query)):
            return self._json(401, {"error": "token required"})
        if self.headers.get("X-Wavelock") != "1":
            return self._json(403, {"error": "missing X-Wavelock header"})
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            return self._json(400, {"error": "bad Content-Length"})
        limit = MAX_AUDIO if url.path == "/api/audio" else MAX_JSON
        if length < 0 or length > limit:
            return self._json(413, {"error": "too large"})
        raw = self.rfile.read(length) if length else b""
        app = self.server.app
        try:
            if url.path == "/api/audio":
                return self._json(200, self._audio(raw))
            body = json.loads(raw or b"{}")
            if not isinstance(body, dict):
                raise BadRequest("expected a JSON object")
            if url.path == "/api/command":
                return self._json(200, app.command(body))
            if url.path == "/api/answer":
                return self._json(200, app.answer(body))
            if url.path == "/api/kill":
                return self._json(200, app.kill())
            if url.path == "/api/say":
                if app.voice is None:
                    return self._json(409, {"error": "voice is off"})
                text = str(body.get("text", "")).strip()[:200]
                if not text:
                    raise BadRequest("empty text")
                return self._json(200, app.voice.say(text, via="typed"))
        except (BadRequest, json.JSONDecodeError) as e:
            return self._json(400, {"error": str(e)})
        self._json(404, {"error": "not found"})

    def _audio(self, raw: bytes) -> dict:
        import numpy as np

        app = self.server.app
        if app.voice is None:
            raise BadRequest("voice is off")
        if len(raw) % 4:
            raise BadRequest("audio must be float32 samples")
        try:
            rate = int(self.headers.get("X-Sample-Rate", "16000"))
        except ValueError:
            raise BadRequest("bad X-Sample-Rate") from None
        if not 8000 <= rate <= 96000:
            raise BadRequest("bad X-Sample-Rate")
        audio = np.frombuffer(raw, dtype="<f4").astype(np.float32)
        if rate != 16000 and len(audio):
            n = int(len(audio) * 16000 / rate)
            x = np.linspace(0, len(audio) - 1, n)
            audio = np.interp(x, np.arange(len(audio)), audio).astype(np.float32)
        audio = np.nan_to_num(np.clip(audio, -1, 1))
        return app.voice.hear(audio, via="laptop mic")


def _placeholder() -> bytes:
    import cv2
    import numpy as np

    img = np.full((360, 640, 3), 24, np.uint8)
    cv2.putText(img, "no video", (250, 190), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (140, 140, 140), 2)
    return cv2.imencode(".jpg", img)[1].tobytes()
