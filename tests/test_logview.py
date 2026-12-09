"""Session report (ground.logview) from the decision + telemetry log."""

import json

from ground.logview import load, report_html, split_sessions, summarize


def rec(t, source="voice", action="move", ok=True, reason="move: ok", lat=0.2, **cmd):
    return {"t": t, "source": source, "action": action, "accepted": ok, "reason": reason, "clamped": False,
            "sent": None, "latency_input_to_sent_s": lat if ok else None,
            "command": {"source": source, "action": action, **cmd}}


def tel(t, alt, mode="GUIDED", armed=True, batt=7.9):
    return {"t": t, "kind": "telemetry", "mode": mode, "armed": armed, "alt": alt, "battery_v": batt}


def test_load_survives_a_half_written_last_line(tmp_path):
    p = tmp_path / "d.jsonl"
    p.write_text(json.dumps(rec(2.0)) + "\n" + json.dumps(rec(1.0)) + "\n" + '{"t": 3, "sou')
    assert [r["t"] for r in load(p)] == [1.0, 2.0]


def test_sessions_split_on_a_long_quiet_gap():
    recs = [rec(0), rec(10), rec(400), rec(401)]
    assert [len(s) for s in split_sessions(recs)] == [2, 2]


def test_summary_collapses_the_follow_stream_and_measures_latency():
    t0 = 1000.0
    recs = [tel(t0, 0.0, "LOITER", False, 8.1), rec(t0 + 1, "pilot_ui", "arm_takeoff", lat=12.0),
            tel(t0 + 2, 1.0), rec(t0 + 3, dx=0.5, lat=0.2),
            rec(t0 + 4, dz=-3.0, ok=False, reason="ceiling: no"), rec(t0 + 5, "voice", "follow", lat=0.25)]
    recs += [rec(t0 + 5.1 + 0.1 * i, "follow", "velocity", lat=0.001) for i in range(30)]       # 3 s stream
    recs += [rec(t0 + 12 + 0.1 * i, "follow", "velocity", lat=0.001) for i in range(10)]        # another
    recs += [tel(t0 + 15, 1.1, batt=7.6), rec(t0 + 16, "abort", "abort", lat=0.05)]
    s = summarize(recs)
    assert s["follow"] == [[5.1, 8.0, 30], [12.0, 12.9, 10]]
    assert [e["action"] for e in s["events"]] == ["arm_takeoff", "move", "move", "follow", "abort"]
    assert s["events"][1]["params"] == "forward 0.50 m" and s["events"][2]["params"] == "up 3.00 m"
    assert s["events"][2]["ok"] is False
    assert s["refusals"] == [["ceiling: no", 1]]
    voice = next(r for r in s["latency"] if r["source"] == "voice")
    assert voice["n"] == 2 and voice["p50"] == 225.0
    assert s["stats"]["commands"] == 5 and s["stats"]["accepted"] == 4
    assert s["stats"]["max_alt"] == 1.1 and s["stats"]["battery"] == [8.1, 7.6]
    assert s["telemetry"][0] == [0.0, 0.0, "LOITER", False]


def test_report_is_self_contained_and_reasons_cannot_break_out_of_the_page():
    evil = "</script><script>alert(1)</script>"
    html = report_html([rec(0, reason=evil, ok=False), tel(1, 1.0)])
    assert html.startswith("<!DOCTYPE html>") and "/*DATA*/null" not in html
    assert "<script>alert(1)" not in html and "\\u003c/script>" in html
    assert "http://" not in html.split("<script>", 1)[1].replace("http://www.w3.org/2000/svg", "")


def test_cli_writes_the_report(tmp_path):
    from ground.logview import main

    p = tmp_path / "decisions.jsonl"
    p.write_text("\n".join(json.dumps(r) for r in [rec(0), tel(1, 1.0)]))
    assert main([str(p)]) == 0
    assert (tmp_path / "report.html").read_text().count("const DATA") == 1
