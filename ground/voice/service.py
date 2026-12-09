"""Voice inside the single ground process: typed text, laptop-mic clips (from the dashboard) and an
optional mic on Pablo (push-to-talk = hold Create on the PS controller) all go through one VoiceController
and into the shared Station.

Whisper loads in the background, so the app starts at once and typed commands work immediately.
"""

from __future__ import annotations

import logging
import threading
import time
from collections import deque

from ground.voice.controller import VoiceController

log = logging.getLogger("wavelock.voice")
RATE = 16000
MAX_CLIP_S = 15.0


class VoiceService:
    def __init__(self, station, controller: VoiceController | None = None, transcriber_factory=None):
        self.station = station
        self.vc = controller or VoiceController()
        self._factory = transcriber_factory      # () -> object with .transcribe(float32 16 kHz audio)
        self.stt = None
        self.stt_status = "off" if transcriber_factory is None else "loading"
        self.history: deque[dict] = deque(maxlen=20)
        self._lock = threading.Lock()            # one utterance at a time (confirm windows are stateful)
        self._mic = None
        self._mic_chunks: list = []
        self.listening = False

    # ------------------------------------------------------------------ setup
    def load(self, background: bool = True) -> VoiceService:
        if self._factory is None:
            return self

        def go():
            try:
                self.stt = self._factory()
                self.stt_status = "ready"
            except Exception as e:  # noqa: BLE001 - voice is optional; typed commands still work
                self.stt_status = f"error: {e}"
                log.warning("speech-to-text unavailable: %s", e)

        if background:
            threading.Thread(target=go, daemon=True, name="wavelock-whisper").start()
        else:
            go()
        return self

    # ------------------------------------------------------------------ inputs
    def say(self, text: str, t_input: float | None = None, via: str = "text",
            stt_s: float | None = None) -> dict:
        """Handle one utterance (already text). Returns what happened, also kept in .history."""
        t_input = t_input if t_input is not None else time.monotonic()
        answered = self._answer_question(text, via)
        if answered is not None:
            return answered
        with self._lock:
            res = self.vc.handle(text, t_input=t_input)
            results = []
            for cmd in res.commands:
                d = self.station.submit(cmd, wait=False)   # never block: "abort" must get through next
                results.append({"action": cmd.action, "accepted": d.accepted, "reason": d.reason})
        rec = {"t": time.time(), "via": via, "heard": text, "tier": res.tier, "reply": res.reply,
               "results": results, "stt_ms": None if stt_s is None else round(stt_s * 1000),
               "total_ms": round((time.monotonic() - t_input) * 1000)}
        self.history.append(rec)
        log.info("voice (%s): %r -> %s %s", via, text, res.reply, results)
        return rec

    def _answer_question(self, text: str, via: str) -> dict | None:
        """While the drone asks "Is this Andy?", a spoken yes/no answers it."""
        runner = getattr(self.station, "behaviors", None)
        q = runner.status.question if runner is not None else None
        if q is None:
            return None
        from ground.voice.grammar import parse

        p = parse(text)
        if p is None or not (p.is_confirm or p.is_cancel) or not runner.answer(p.is_confirm, q["track_id"]):
            return None
        reply = f"Okay, going to {q['name'].title()}." if p.is_confirm else "Okay, I'll keep looking."
        rec = {"t": time.time(), "via": via, "heard": text, "tier": "grammar", "reply": reply,
               "results": [{"action": "answer", "accepted": True, "reason": "yes" if p.is_confirm else "no"}]}
        self.history.append(rec)
        return rec

    def hear(self, audio, t_release: float | None = None, via: str = "mic") -> dict:
        """A recorded clip (float32 mono 16 kHz) -> transcribe -> say."""
        t_release = t_release if t_release is not None else time.monotonic()
        if self.stt is None:
            rec = {"t": time.time(), "via": via, "heard": "", "tier": "none",
                   "reply": f"speech-to-text not available ({self.stt_status})", "results": []}
            self.history.append(rec)
            return rec
        audio = audio[: int(MAX_CLIP_S * RATE)]
        t0 = time.monotonic()
        text = self.stt.transcribe(audio)
        stt_s = time.monotonic() - t0
        if not text:
            rec = {"t": time.time(), "via": via, "heard": "", "tier": "none",
                   "reply": "I didn't hear anything.", "results": [], "stt_ms": round(stt_s * 1000)}
            self.history.append(rec)
            return rec
        return self.say(text, t_input=t_release, via=via, stt_s=stt_s)

    # ------------------------------------------------------------------ mic on this machine (Pablo)
    def mic_down(self) -> None:
        if self.listening or self.stt is None:
            return
        try:
            import sounddevice as sd

            self._mic_chunks = []
            self._mic = sd.InputStream(samplerate=RATE, channels=1, dtype="float32",
                                       callback=lambda d, *_: self._mic_chunks.append(d.copy()))
            self._mic.start()
            self.listening = True
        except Exception as e:  # noqa: BLE001 - no mic: say so in the dashboard, keep flying
            self.history.append({"t": time.time(), "via": "mic", "heard": "", "tier": "none",
                                 "reply": f"mic error: {e}", "results": []})

    def mic_up(self) -> None:
        if not self.listening:
            return
        t_release = time.monotonic()
        self.listening = False
        self._mic.stop()
        self._mic.close()
        import numpy as np

        chunks, self._mic_chunks = self._mic_chunks, []
        audio = np.concatenate(chunks)[:, 0] if chunks else np.zeros(0, dtype="float32")
        threading.Thread(target=self.hear, args=(audio, t_release, "pad mic"), daemon=True).start()

    def talk(self, down: bool) -> None:
        """Gamepad push-to-talk hook."""
        (self.mic_down if down else self.mic_up)()
