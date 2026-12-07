"""Write proposed.parm: the safety-list values that differ from a live dump, in that firmware's names.

    python -m flight.params.propose params/live_lab1.parm params/proposed.parm

Output is Mission Planner style "NAME,VALUE" with a "#" comment line above each
change (live value and reason). The student loads it in the ground station;
nothing here talks to a flight controller.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from .check import parse_param_file
from .safety import SafetyParam, load_safety_list


def _same(a: float, b: float) -> bool:
    return abs(a - b) <= 1e-6 * max(1.0, abs(a), abs(b))


def proposals(live: Dict[str, float], safety: Sequence[SafetyParam]) -> Tuple[List[Tuple[str, float, float, SafetyParam]], List[str]]:
    """([(name, live, proposed, entry)] that differ, [notes for entries the firmware doesn't have])."""
    changes, notes = [], []
    for p in safety:
        if p.name in live:
            name, want = p.name, p.value
        elif p.alt_name and p.alt_name in live:
            name, want = p.alt_name, (p.alt_value if p.alt_value is not None else p.value)
        else:
            notes.append(f"{p.name}{'/' + p.alt_name if p.alt_name else ''}: not on this firmware"
                         + (" (optional, fine)" if p.optional else " (CHECK)"))
            continue
        if not _same(live[name], want):
            changes.append((name, live[name], want, p))
    return changes, notes


def render(changes, notes, source: str, live: Optional[Dict[str, float]] = None) -> str:
    out = [f"# proposed.parm: safety-list values that differ from {source}.",
           "# PROPOSALS for the student: review each, load in the ground station, then export golden.parm.",
           "# Lines marked CHANNEL LAYOUT NOT SETTLED wait for the transmitter's switch layout.", ""]
    for name, lv, want, p in changes:
        flag = " [CHANNEL LAYOUT NOT SETTLED]" if "CHANNEL LAYOUT NOT SETTLED" in p.verify else ""
        out.append(f"# {name}: live {lv:g} -> {want:g}{flag}. {p.reason}")
        out.append(f"{name},{want:g}")
    if notes:
        out += ["", "# Not on this firmware:"] + [f"#   {n}" for n in notes]
    if live is not None:
        from .channels import after, layout_problems
        before, later = layout_problems(live), layout_problems(after(live, changes))
        out += ["", "# Channel layout (flight.params.channels): on the board now:"]
        out += [f"#   {p}" for p in before] or ["#   no problems"]
        out += ["# after these changes:"] + ([f"#   {p}" for p in later] or ["#   no problems"])
    return "\n".join(out) + "\n"


def main(argv: Sequence[str]) -> int:
    if len(argv) != 2:
        print(__doc__)
        return 2
    live = parse_param_file(Path(argv[0]))
    changes, notes = proposals(live, load_safety_list())
    Path(argv[1]).write_text(render(changes, notes, Path(argv[0]).name, live))
    print(f"{len(changes)} changes written to {argv[1]}; {len(notes)} entries not on this firmware")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
