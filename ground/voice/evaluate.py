"""Score the voice pipeline on the labelled phrase set (ground/voice/eval_set.py).

    python -m ground.voice.evaluate                                   # grammar only (instant, no models)
    python -m ground.voice.evaluate --ollama http://localhost:11434   # grammar + LLM, as it flies
    python -m ground.voice.evaluate --ollama ... --llm-only           # how good is the LLM on its own?
    python -m ground.voice.evaluate --ollama ... --model qwen2.5:14b-instruct --failures

WRONG (a command that isn't what was said) is the number that matters: it must be 0.
MISSED (no command) is annoying but safe: the pilot says it again.
"""

from __future__ import annotations

import argparse
import statistics
import time
from dataclasses import dataclass, field

from .controller import VoiceController
from .eval_set import CASES, ENROLLED

TOL_ABS = {"fwd": 0.03, "right": 0.03, "up": 0.03, "yaw": 3.0}


@dataclass
class Outcome:
    text: str
    expected: dict
    tier: str
    got: dict
    handled_by: str
    verdict: str                     # ok | wrong | missed
    llm_s: float | None = None


@dataclass
class Report:
    outcomes: list[Outcome] = field(default_factory=list)

    def count(self, verdict: str, tier: str | None = None) -> int:
        return sum(o.verdict == verdict and (tier is None or o.tier == tier) for o in self.outcomes)

    def total(self, tier: str | None = None) -> int:
        return sum(tier is None or o.tier == tier for o in self.outcomes)


def outcome_of(vc: VoiceController, text: str) -> tuple[dict, str, float | None]:
    """Run one utterance; describe what came out as {action, fwd, right, up, yaw, target}."""
    res = vc.handle(text)
    llm_s = res.timings.get("llm_s")
    if not res.commands:
        pending = getattr(vc, "_pending_takeoff_until", None)
        return {"action": "takeoff" if pending else "none", "reply": res.reply}, res.tier, llm_s
    c = res.commands[0]
    if c.action == "abort":
        return {"action": "abort"}, res.tier, llm_s
    if c.action == "arm_takeoff":
        return {"action": "takeoff_confirmed" if c.confirmed else "takeoff"}, res.tier, llm_s
    out = {"action": c.action, "fwd": c.dx, "right": c.dy, "up": -c.dz, "yaw": c.yaw_deg, "target": c.target}
    return out, res.tier, llm_s


def matches(expected: dict, got: dict) -> bool:
    want = expected["action"]
    if got["action"] not in (want if isinstance(want, list) else [want]):
        return False
    for k, tol in TOL_ABS.items():
        want = expected.get(k, 0.0)
        have = got.get(k, 0.0) or 0.0
        if isinstance(want, list):
            if not want[0] - 1e-9 <= have <= want[1] + 1e-9:
                return False
        elif abs(have - want) > max(tol, abs(want) * 0.10):
            return False
    if "target" in expected and (got.get("target") or "").lower() != expected["target"]:
        return False
    return True


def evaluate(make_controller, cases=CASES) -> Report:
    rep = Report()
    for case in cases:
        text, expected, tier = case[:3]
        context = case[3] if len(case) > 3 else []
        vc = make_controller()
        for c in context:
            vc.handle(c)
        got, handled_by, llm_s = outcome_of(vc, text)
        if matches(expected, got):
            verdict = "ok"
        elif got["action"] == "none" or (got["action"] == "takeoff" and expected["action"] != "takeoff"):
            verdict = "missed"           # a pending takeoff does nothing until confirmed: no harm
        else:
            verdict = "wrong"
        rep.outcomes.append(Outcome(text, expected, tier, got, handled_by, verdict, llm_s))
    return rep


def print_report(rep: Report, title: str, failures: bool) -> None:
    print(f"\n{title}")
    print(f"  {'':10}{'cases':>7}{'ok':>7}{'missed':>8}{'WRONG':>7}")
    for tier in ("grammar", "llm", None):
        n = rep.total(tier)
        if not n:
            continue
        ok = rep.count("ok", tier)
        print(f"  {tier or 'all':10}{n:>7}{ok:>7}{rep.count('missed', tier):>8}{rep.count('wrong', tier):>7}"
              f"   {100 * ok / n:5.1f} %")
    lat = [o.llm_s for o in rep.outcomes if o.llm_s is not None]
    if lat:
        lat.sort()
        p95 = lat[min(len(lat) - 1, int(0.95 * len(lat)))]
        print(f"  LLM calls: {len(lat)}, latency p50 {statistics.median(lat) * 1000:.0f} ms, "
              f"p95 {p95 * 1000:.0f} ms")
    bad = [o for o in rep.outcomes if o.verdict != "ok" and (failures or o.verdict == "wrong")]
    for o in bad:
        got = {k: v for k, v in o.got.items() if v not in (0.0, None, "")}
        print(f"  {o.verdict.upper():6} [{o.tier}] {o.text!r}\n         want {o.expected}\n"
              f"         got  {got}  (via {o.handled_by})")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ollama", help="Ollama URL; omit to score the grammar alone")
    ap.add_argument("--model", default="qwen2.5:7b-instruct")
    ap.add_argument("--llm-only", action="store_true", help="skip the grammar (except abort): score the LLM")
    ap.add_argument("--failures", action="store_true", help="list missed cases too, not just wrong ones")
    args = ap.parse_args(argv)

    llm = None
    if args.ollama:
        from .llm import OllamaClient

        llm = OllamaClient(args.ollama, args.model, timeout_s=30)
        t0 = time.monotonic()
        llm.interpret("hold")                                  # load the model before timing anything
        print(f"warm-up: {time.monotonic() - t0:.1f} s")
        if (warn := llm.gpu_warning()):
            print("WARNING: " + warn)

    def make():
        return VoiceController(llm=llm, names=lambda: ENROLLED, grammar=not args.llm_only)

    rep = evaluate(make)
    title = "LLM only" if args.llm_only else ("grammar + LLM " + args.model if llm else "grammar only")
    print_report(rep, title, args.failures)
    return 1 if rep.count("wrong") else 0


if __name__ == "__main__":
    raise SystemExit(main())
