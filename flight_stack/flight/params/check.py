"""Compare live flight-controller parameters with a golden file and the safety list.

Pure functions: nothing here talks to hardware or writes a parameter. Also
parses Mission Planner (.param / .parm, "NAME,VALUE") and QGroundControl
("sysid compid NAME VALUE type", tab separated) parameter files.

    python -m flight.params.check golden.parm live.parm     # print the differences
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from .safety import SafetyParam, load_safety_list

TOLERANCE = 1e-4  # parameters are floats on the wire


def parse_param_text(text: str) -> Dict[str, float]:
    """Parse a Mission Planner or QGroundControl parameter file into {name: value}."""
    out: Dict[str, float] = {}
    for n, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if "\t" in line:  # QGC: sysid compid name value type
            parts = line.split("\t")
            if len(parts) < 4:
                raise ValueError(f"line {n}: QGroundControl rows need 'sysid compid name value type': {raw!r}")
            name, value = parts[2], parts[3]
        else:  # Mission Planner: NAME,VALUE (or NAME VALUE)
            parts = line.replace(",", " ").split()
            if len(parts) < 2:
                raise ValueError(f"line {n}: expected 'NAME,VALUE': {raw!r}")
            name, value = parts[0], parts[1]
        try:
            out[name.strip()] = float(value)
        except ValueError:
            raise ValueError(f"line {n}: value {value!r} for {name} is not a number") from None
    return out


def parse_param_file(path: Path) -> Dict[str, float]:
    return parse_param_text(Path(path).read_text())


def _lookup(params: Dict[str, float], p: SafetyParam) -> Tuple[Optional[str], Optional[float]]:
    for name in p.names():
        if name in params:
            return name, params[name]
    return None, None


def _same(a: float, b: float) -> bool:
    return abs(a - b) <= TOLERANCE * max(1.0, abs(a), abs(b))


def compare(live: Dict[str, float], golden: Dict[str, float], safety: Sequence[SafetyParam],
            require_all: bool = True) -> Optional[List[str]]:
    """Safety-critical differences between live and golden params.

    Returns None if nothing has been read yet (so the supervisor says "not
    checked"), [] if every safety parameter matches, else one line per problem.
    """
    if not live:
        return None
    problems = []
    for p in safety:
        lname, lval = _lookup(live, p)
        gname, gval = _lookup(golden, p)
        if lname is None:
            if require_all and not p.optional:
                problems.append(f"{p.name}: not reported by the flight controller")
            continue
        if gname is None:
            problems.append(f"{lname}: not in the golden file")
            continue
        if lname != gname:
            problems.append(f"{lname}: golden file has it as {gname} (firmware version changed?)")
            continue
        if not _same(lval, gval):
            problems.append(f"{lname}: live {lval:g} (golden {gval:g})")
    return problems


def diff_all(live: Dict[str, float], golden: Dict[str, float]) -> List[str]:
    """Every difference, safety-critical or not (for the student to read)."""
    out = []
    for name in sorted(set(live) | set(golden)):
        if name not in live:
            out.append(f"{name}: only in the golden file ({golden[name]:g})")
        elif name not in golden:
            out.append(f"{name}: only on the flight controller ({live[name]:g})")
        elif not _same(live[name], golden[name]):
            out.append(f"{name}: live {live[name]:g} (golden {golden[name]:g})")
    return out


def golden_vs_proposed(golden: Dict[str, float], safety: Sequence[SafetyParam]) -> List[str]:
    """Where the golden file differs from the proposals in safety_params.yaml (review, not an error)."""
    out = []
    for p in safety:
        name, val = _lookup(golden, p)
        if name is None:
            if not p.optional:
                out.append(f"{p.name}: missing from the golden file (proposed {p.value:g})")
            continue
        want = p.alt_value if (name == p.alt_name and p.alt_value is not None) else p.value
        if not _same(val, want):
            out.append(f"{name}: golden {val:g}, proposed {want:g} ({p.reason})")
    return out


def main(argv: Sequence[str]) -> int:
    if len(argv) != 2:
        print(__doc__)
        return 2
    golden, live = parse_param_file(Path(argv[0])), parse_param_file(Path(argv[1]))
    safety = load_safety_list()
    problems = compare(live, golden, safety) or []
    print(f"safety-critical differences: {len(problems)}")
    for line in problems:
        print("  " + line)
    review = golden_vs_proposed(golden, safety)
    print(f"golden file vs proposals: {len(review)}")
    for line in review:
        print("  " + line)
    others = [d for d in diff_all(live, golden) if d.split(":")[0] not in {n for p in safety for n in p.names()}]
    print(f"other differences: {len(others)}")
    for line in others[:50]:
        print("  " + line)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
