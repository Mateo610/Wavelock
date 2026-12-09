"""Session report from the decision log: what each input asked, what the arbiter did, and how the drone
flew. One self-contained HTML file (no internet needed to open it).

    python -m ground.logview                       # logs/decisions.jsonl -> logs/report.html
    python -m ground.logview my.jsonl -o run3.html
The dashboard serves the same report for the running app at /logs.

Sessions are split where the log goes quiet for 5 minutes. The 10 Hz follow velocity stream is
collapsed into "follow active" stretches, so a session reads as a story, not 3 000 lines.
"""

from __future__ import annotations

import argparse
import json
import statistics
from pathlib import Path

SESSION_GAP_S = 300.0
SOURCES = ["abort", "pilot_ui", "voice", "gesture", "mcp", "follow"]      # lanes, highest priority first


def load(path: Path) -> list[dict]:
    out = []
    with Path(path).open() as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                continue                                  # a half-written last line after a crash
    out.sort(key=lambda r: r.get("t", 0))
    return out


def split_sessions(recs: list[dict], gap_s: float = SESSION_GAP_S) -> list[list[dict]]:
    sessions, cur = [], []
    for r in recs:
        if cur and r["t"] - cur[-1]["t"] > gap_s:
            sessions.append(cur)
            cur = []
        cur.append(r)
    if cur:
        sessions.append(cur)
    return sessions


def _pct(vals: list[float], q: float) -> float | None:
    if not vals:
        return None
    vals = sorted(vals)
    return vals[min(len(vals) - 1, round(q * (len(vals) - 1)))]


def summarize(sess: list[dict]) -> dict:
    """Everything the report shows for one session, JSON-ready and small."""
    t0 = sess[0]["t"]
    tel = [r for r in sess if r.get("kind") == "telemetry"]
    dec = [r for r in sess if r.get("kind") is None and "action" in r]
    stream = [r for r in dec if r["action"] == "velocity" and r["source"] == "follow"]
    events = [r for r in dec if not (r["action"] == "velocity" and r["source"] == "follow")]

    segments, start, last, n = [], None, None, 0       # follow velocity stream -> active stretches
    for r in stream:
        if start is not None and r["t"] - last > 1.0:
            segments.append([round(start - t0, 2), round(last - t0, 2), n])
            start, n = None, 0
        if start is None:
            start = r["t"]
        last, n = r["t"], n + 1
    if start is not None:
        segments.append([round(start - t0, 2), round(last - t0, 2), n])

    lat: dict[str, list[float]] = {}
    for r in dec:
        if r.get("accepted") and r.get("latency_input_to_sent_s") is not None:
            lat.setdefault(r["source"], []).append(r["latency_input_to_sent_s"] * 1000)
    latency = [{"source": s, "n": len(v), "p50": round(statistics.median(v), 1),
                "p95": round(_pct(v, 0.95), 1)} for s, v in sorted(lat.items())]

    refusals: dict[str, int] = {}
    for r in events:
        if not r.get("accepted"):
            key = r.get("reason", "").split(" (")[0]
            refusals[key] = refusals.get(key, 0) + 1

    alts = [r["alt"] for r in tel if r.get("alt") is not None]
    batt = [r["battery_v"] for r in tel if r.get("battery_v")]
    return {
        "start": t0,
        "duration_s": round(sess[-1]["t"] - t0, 1),
        "telemetry": [[round(r["t"] - t0, 2), round(r.get("alt") or 0.0, 2), r.get("mode"),
                       bool(r.get("armed"))] for r in tel],
        "events": [{"t": round(r["t"] - t0, 2), "source": r["source"], "action": r["action"],
                    "ok": bool(r.get("accepted")), "reason": r.get("reason", ""),
                    "params": _params(r.get("command") or {}),
                    "ms": None if r.get("latency_input_to_sent_s") is None
                    else round(r["latency_input_to_sent_s"] * 1000, 1)} for r in events],
        "follow": segments,
        "latency": latency,
        "refusals": sorted(([k, v] for k, v in refusals.items()), key=lambda x: -x[1])[:8],
        "stats": {"commands": len(events), "accepted": sum(e.get("accepted", False) for e in events),
                  "max_alt": max(alts) if alts else None,
                  "battery": [batt[0], batt[-1]] if batt else None,
                  "airborne_s": _airborne(tel)},
    }


def _params(c: dict) -> str:
    parts = []
    axes = (("dx", "forward", "back", 1), ("dy", "right", "left", 1), ("dz", "up", "down", -1))   # dz is DOWN
    for k, pos, neg, sign in axes:
        v = sign * (c.get(k) or 0.0)
        if v:
            parts.append(f"{pos if v > 0 else neg} {abs(v):.2f} m")
    if c.get("yaw_deg"):
        parts.append(f"turn {'right' if c['yaw_deg'] > 0 else 'left'} {abs(c['yaw_deg']):.0f}°")
    if c.get("target"):
        parts.append(str(c["target"]))
    return ", ".join(parts)


def _airborne(tel: list[dict]) -> float:
    total = 0.0
    for a, b in zip(tel, tel[1:], strict=False):
        if a.get("armed") and (a.get("alt") or 0) > 0.2:
            total += min(b["t"] - a["t"], 2.0)
    return round(total, 1)


def report_html(recs: list[dict], title: str = "Wavelock session log") -> str:
    sessions = [summarize(s) for s in split_sessions(recs)][::-1]          # newest first
    data = json.dumps({"title": title, "sessions": sessions, "lanes": SOURCES}, separators=(",", ":"))
    data = data.replace("<", "\\u003c")                 # log text can't open/close tags inside the <script>
    return TEMPLATE.replace("/*DATA*/null", data)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", default="logs/decisions.jsonl")
    ap.add_argument("-o", "--out", help="output HTML (default: next to the log, report.html)")
    args = ap.parse_args(argv)
    log = Path(args.log)
    if not log.exists():
        print(f"no log at {log}")
        return 1
    out = Path(args.out) if args.out else log.with_name("report.html")
    recs = load(log)
    out.write_text(report_html(recs, f"Wavelock — {log.name}"))
    print(f"{len(split_sessions(recs))} session(s), {len(recs)} records -> {out}")
    return 0


TEMPLATE = (Path(__file__).with_name("logview.html")).read_text() if (
    Path(__file__).with_name("logview.html").exists()) else "<html><body>/*DATA*/null</body></html>"

if __name__ == "__main__":
    raise SystemExit(main())
