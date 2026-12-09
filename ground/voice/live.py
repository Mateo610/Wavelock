"""Push-to-talk voice control.

    # speak (Enter = start talking, Enter = stop); dry run
    python -m ground.voice.live

    # fly SITL, LLM on Pablo for free-form phrasing
    python -m ground.voice.live --url tcp:127.0.0.1:5760 --ollama http://pablo:11434

    # no microphone: type commands instead
    python -m ground.voice.live --text --url tcp:127.0.0.1:5760

Needs: pip install -e ".[voice]"  (faster-whisper + sounddevice). Linux: apt install libportaudio2.
"""

from __future__ import annotations

import argparse
import logging
import queue
import time

from .controller import VoiceController
from .llm import OllamaClient

RATE = 16000


def record_until_enter():
    """Record from the default mic until Enter is pressed; returns (float32 audio, release time)."""
    import numpy as np
    import sounddevice as sd

    q: queue.Queue = queue.Queue()
    with sd.InputStream(samplerate=RATE, channels=1, dtype="float32", callback=lambda d, *_: q.put(d.copy())):
        input("  ● recording… press Enter to stop ")
    t_release = time.monotonic()
    chunks = []
    while not q.empty():
        chunks.append(q.get())
    audio = np.concatenate(chunks)[:, 0] if chunks else np.zeros(0, dtype="float32")
    return audio, t_release


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", help="MAVLink connection (omit for dry run)")
    ap.add_argument("--ollama", help="Ollama host for free-form phrasing, e.g. http://pablo:11434")
    ap.add_argument("--llm-model", default="qwen2.5:7b-instruct")
    ap.add_argument("--whisper", default="large-v3-turbo", help="faster-whisper model (small.en on CPU)")
    ap.add_argument("--device", default="auto")
    ap.add_argument("--text", action="store_true", help="type commands instead of speaking")
    args = ap.parse_args()
    logging.basicConfig(level=logging.WARNING)

    station = None
    if args.url:
        from ground.link import MavLink
        from ground.station import Station
        link = MavLink(args.url)
        link.connect(timeout=60)
        link.wait_for(lambda s: s.rangefinder_m is not None, 60)
        link.ensure_origin(60)
        station = Station(link)

    llm = OllamaClient(args.ollama, args.llm_model) if args.ollama else None
    names = None
    try:                                     # "go to Andy" is checked against the face gallery
        from ground.faces import Gallery

        gallery = Gallery()
        if len(gallery):
            names = gallery.people
            print(f"enrolled: {', '.join(gallery.people())}")
    except Exception:  # noqa: BLE001 - numpy missing etc.: names just aren't checked
        pass
    vc = VoiceController(llm=llm, names=names)
    stt = None
    if not args.text:
        from .stt import Transcriber
        print(f"loading whisper {args.whisper}…")
        stt = Transcriber(args.whisper, device=args.device)

    print("Ready. " + ("Type a command (empty line quits)." if args.text else "Press Enter to talk."))
    while True:
        if args.text:
            text = input("> ").strip()
            if not text:
                break
            t_release = time.monotonic()
            t_stt = 0.0
        else:
            if input("") == "q":
                break
            audio, t_release = record_until_enter()
            t0 = time.monotonic()
            text = stt.transcribe(audio)
            t_stt = time.monotonic() - t0
            print(f'  heard: "{text}"  ({t_stt * 1000:.0f} ms)')
        res = vc.handle(text, t_input=t_release)
        if res.reply:
            print(f"  drone: {res.reply}")
        for cmd in res.commands:
            if station is None:
                fields = cmd.model_dump(include={"dx", "dy", "dz", "yaw_deg", "target"})
                print(f"  (dry run) {cmd.action} {fields}")
                continue
            d = station.submit(cmd)
            total = time.monotonic() - t_release
            print(f"  [{'ACCEPTED' if d.accepted else 'REFUSED'}] {d.reason}   "
                  f"(tier={res.tier}, stt={t_stt * 1000:.0f} ms, speech-end→sent {total * 1000:.0f} ms)")


if __name__ == "__main__":
    main()
