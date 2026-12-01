"""Speech-to-text with faster-whisper.

Pablo (RTX 3090):   Transcriber("large-v3-turbo", device="cuda", compute_type="float16")
Laptop CPU:         Transcriber("small.en", device="cpu", compute_type="int8")
"""

from __future__ import annotations

VOCAB = ("take off, land, hold, stop, abort, confirm, cancel, left, right, forward, back, up, down, "
         "climb, descend, turn, rotate, degrees, meters, follow me, follow, go to")


class Transcriber:
    def __init__(self, model: str = "large-v3-turbo", device: str = "auto", compute_type: str = "default",
                 names: list[str] | None = None):
        from faster_whisper import WhisperModel  # lazy: heavy import, optional dependency

        self.model = WhisperModel(model, device=device, compute_type=compute_type)
        self.hotwords = VOCAB + (", " + ", ".join(names) if names else "")

    def transcribe(self, audio_16k_f32) -> str:
        segments, _info = self.model.transcribe(
            audio_16k_f32,
            language="en",
            beam_size=1,                     # short commands: greedy is fastest and accurate enough
            vad_filter=True,                 # trims silence around push-to-talk clips
            condition_on_previous_text=False,
            without_timestamps=True,
            hotwords=self.hotwords,          # biases toward our command words + enrolled names
        )
        return " ".join(s.text for s in segments).strip()
