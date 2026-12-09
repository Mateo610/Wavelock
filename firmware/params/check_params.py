"""Check Wavelock .parm files against ArduPilot's parameter metadata for the pinned version.

Catches names that don't exist (ArduPilot silently IGNORES unknown names in a defaults file: that is how
WPNAV_SPD went unnoticed in SITL) and values outside the documented range / allowed values.

    python3 ~/ardupilot/Tools/autotest/param_metadata/param_parse.py --vehicle ArduCopter --format json
    python3 firmware/params/check_params.py --pdef ~/ardupilot/apm.pdef.json \
        firmware/params/wavelock_real.parm sim/sitl_indoor.parm sim/gazebo/gazebo.parm
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def load_meta(pdef: Path) -> dict[str, dict]:
    data = json.loads(pdef.read_text())
    return {name: meta for group in data.values() for name, meta in group.items()}


def parse_parm(path: Path) -> list[tuple[int, str, float, str]]:
    """(line, name, value, comment). A comment containing 'range-ok:' + a reason waives the range check
    for that line (for values ArduPilot documents for outdoor use but accepts, e.g. a 2.5 m fence)."""
    out = []
    for i, line in enumerate(path.read_text().splitlines(), 1):
        body, _, comment = line.partition("#")
        body = body.strip()
        if not body:
            continue
        parts = body.replace(",", " ").split()
        out.append((i, parts[0], float(parts[1]), comment))
    return out


def check(path: Path, meta: dict[str, dict]) -> list[str]:
    problems = []
    seen = set()
    for line, name, value, comment in parse_parm(path):
        where = f"{path}:{line} {name}"
        if name in seen:
            problems.append(f"{where}: set twice")
        seen.add(name)
        if name.startswith("SIM_"):
            continue                        # SITL-only params aren't in the vehicle metadata
        m = meta.get(name)
        if m is None:
            problems.append(f"{where}: NOT a 4.7.3 parameter (ArduPilot would silently ignore it)")
            continue
        rng = m.get("Range")
        if rng and not float(rng["low"]) <= value <= float(rng["high"]) and "range-ok:" not in comment:
            problems.append(f"{where}={value}: outside documented range {rng['low']}..{rng['high']}")
        vals = m.get("Values")
        if vals and str(int(value)) not in vals and value == int(value):
            problems.append(f"{where}={value}: not one of {sorted(vals)}")
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pdef", type=Path, default=Path.home() / "ardupilot" / "apm.pdef.json")
    ap.add_argument("files", nargs="+", type=Path)
    args = ap.parse_args()
    meta = load_meta(args.pdef)
    problems = [p for f in args.files for p in check(f, meta)]
    for p in problems:
        print(p)
    n = sum(len(parse_parm(f)) for f in args.files)
    print(f"{n} parameters checked, {len(problems)} problem(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
