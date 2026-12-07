"""The transmitter's switch layout, kept the same in three places: ArduPilot's parameters
(FLTMODE_CH and the RCn_OPTION entries in safety_params.yaml), the supervisor's config.py
(mode_channel, kill_channel, authority_channel), and the parameter file being checked.

    python -m flight.params.channels params/live_lab1.parm          # problems with that file + the proposal
    python -m flight.params.channels --set mode=6 kill=8 authority=7  # show the edits (dry run)
    python -m flight.params.channels --set mode=6 kill=8 authority=7 --write

Run --set after mapping the switches with flight.hw.rc_listen, then regenerate proposed.parm
(flight.params.propose) and run the tests. It edits only files in this repo.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from ..config import DEFAULT, FlightConfig

HERE = Path(__file__).resolve().parent
YAML = HERE / "safety_params.yaml"
CONFIG = HERE.parent / "config.py"

AUTHORITY = 46  # RC Override Enable
KILL = (31, 165)  # Motor Emergency Stop, Arm/Emergency Stop
AUX_NAMES = {0: "nothing", 3: "Save Trim", 7: "Save WP", 9: "Camera Trigger", 18: "Land", 31: "Motor Emergency Stop",
             41: "Arm/Disarm (old)", 46: "RC Override Enable", 81: "Disarm", 153: "Arm/Disarm",
             154: "Arm/Disarm (AirMode)", 165: "Arm/Emergency Stop"}
# options that can arm, disarm or stop the motors: the team should know where each one is
POWER_OPTIONS = {31, 41, 81, 153, 154, 165}


def aux_name(v: float) -> str:
    return AUX_NAMES.get(int(v), f"option {int(v)}")


def layout_problems(params: Dict[str, float], cfg: FlightConfig = DEFAULT) -> List[str]:
    """What disagrees between a parameter set and config.py's channels, or would stop ArduPilot arming."""
    out: List[str] = []
    opt = {n: params.get(f"RC{n}_OPTION", 0.0) for n in range(1, 17)}
    mode_ch = int(params.get("FLTMODE_CH", 5))
    if mode_ch != cfg.mode_channel:
        out.append(f"FLTMODE_CH is {mode_ch} but config.py mode_channel is {cfg.mode_channel}")
    if opt.get(mode_ch):
        out.append(f"RC{mode_ch}_OPTION is {int(opt[mode_ch])} ({aux_name(opt[mode_ch])}) on the mode channel: "
                   f"ArduPilot refuses to arm (\"Mode channel and RC{mode_ch}_OPTION conflict\")")
    if opt.get(cfg.kill_channel) not in KILL:
        out.append(f"config.py kill_channel {cfg.kill_channel} has RC{cfg.kill_channel}_OPTION "
                   f"{int(opt.get(cfg.kill_channel) or 0)} ({aux_name(opt.get(cfg.kill_channel) or 0)}), not 31 or 165")
    if opt.get(cfg.authority_channel) != AUTHORITY:
        out.append(f"config.py authority_channel {cfg.authority_channel} has RC{cfg.authority_channel}_OPTION "
                   f"{int(opt.get(cfg.authority_channel) or 0)} ({aux_name(opt.get(cfg.authority_channel) or 0)}), not 46")
    for n, v in opt.items():
        if not v:
            continue
        if n in (cfg.throttle_channel, cfg.yaw_channel, 1, 2):
            out.append(f"RC{n}_OPTION {int(v)} ({aux_name(v)}) is on a stick channel")
        if v == AUTHORITY and n != cfg.authority_channel:
            out.append(f"RC{n}_OPTION is also 46 (RC Override Enable): a second authority switch")
        if v in POWER_OPTIONS and n != cfg.kill_channel:
            out.append(f"RC{n}_OPTION {int(v)} ({aux_name(v)}) can arm, disarm or stop the motors from ch{n}: "
                       "keep it only if the team wants that switch (the supervisor doesn't watch it)")
    return out


def after(live: Dict[str, float], changes: Sequence[Tuple[str, float, float, object]]) -> Dict[str, float]:
    out = dict(live)
    out.update({name: want for name, _old, want, _p in changes})
    return out


# ------------------------------------------------------------------ remapping the repo's files
def _entry_spans(text: str) -> List[Tuple[int, int, str]]:
    """(start, end, block) of each '- name:' entry."""
    starts = [m.start() for m in re.finditer(r"^- name: ", text, re.M)] + [len(text)]
    return [(a, b, text[a:b]) for a, b in zip(starts, starts[1:])]


def remap_yaml(text: str, mode: int, kill: int, authority: int) -> str:
    out, last = [], 0
    for a, b, block in _entry_spans(text):
        m = re.match(r"- name: RC(\d+)_OPTION\n\s+value: (\d+)", block)
        new = block
        if m:
            value = int(m.group(2))
            ch = authority if value == AUTHORITY else kill if value in KILL else mode if value == 0 else None
            if ch is not None:
                new = re.sub(r"RC\d+_OPTION", f"RC{ch}_OPTION", block)
                new = re.sub(r"Channel \d+ is a proposal", f"Channel {ch} is a proposal", new)
        elif block.startswith("- name: FLTMODE_CH\n"):
            new = re.sub(r"(\n\s+value: )\d+", rf"\g<1>{mode}", block, count=1)
        out.append(text[last:a] + new)
        last = b
    return "".join(out) + text[last:]


def remap_config(text: str, mode: int, kill: int, authority: int) -> str:
    for field_name, ch, opt in (("mode_channel", mode, None), ("kill_channel", kill, 31), ("authority_channel", authority, 46)):
        pat = rf"(    {field_name}: int = )\d+(  # PROPOSAL: )(.*)"
        if not re.search(pat, text):
            raise ValueError(f"config.py: no '{field_name}: int = N  # PROPOSAL: ...' line")
        note = (f"FLTMODE_CH {ch} (read-only for the supervisor)" if opt is None else
                f"RC{ch}_OPTION = {opt} {'Motor Emergency Stop' if opt == 31 else 'RC Override Enable'} (read-only)")
        text = re.sub(pat, rf"\g<1>{ch}\g<2>{note}", text, count=1)
    return text


def _parse_set(items: Sequence[str]) -> Dict[str, int]:
    got = {}
    for it in items:
        k, _, v = it.partition("=")
        if k not in ("mode", "kill", "authority") or not v.isdigit():
            raise SystemExit(f"--set takes mode=N kill=N authority=N, not {it!r}")
        got[k] = int(v)
    if set(got) != {"mode", "kill", "authority"}:
        raise SystemExit("--set needs all three: mode=N kill=N authority=N")
    if len(set(got.values())) != 3 or not all(5 <= v <= 16 for v in got.values()):
        raise SystemExit("the three channels must differ and be 5..16 (1-4 are the sticks)")
    return got


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("parm", nargs="?", help="a parameter file to check (live dump, golden.parm)")
    ap.add_argument("--set", nargs=3, metavar="ROLE=CH", help="mode=N kill=N authority=N")
    ap.add_argument("--write", action="store_true", help="with --set: write safety_params.yaml and config.py")
    a = ap.parse_args(argv)
    if a.set:
        ch = _parse_set(a.set)
        y0, c0 = YAML.read_text(), CONFIG.read_text()
        y1, c1 = remap_yaml(y0, **ch), remap_config(c0, **ch)
        import difflib
        diff = list(difflib.unified_diff(y0.splitlines(), y1.splitlines(), "safety_params.yaml", "new", lineterm="", n=0))
        diff += list(difflib.unified_diff(c0.splitlines(), c1.splitlines(), "config.py", "new", lineterm="", n=0))
        print("\n".join(diff) or "no changes")
        if a.write:
            YAML.write_text(y1)
            CONFIG.write_text(c1)
            print("written. Next: python -m flight.params.propose params/live_lab1.parm params/proposed.parm, "
                  "then the tests, then SITL.")
        return 0
    if not a.parm:
        ap.print_help()
        return 2
    from .check import parse_param_file
    from .propose import proposals
    from .safety import load_safety_list
    live = parse_param_file(Path(a.parm))
    changes, _ = proposals(live, load_safety_list())
    rc = 0
    for title, params in (("as the file is", live), ("after proposed.parm", after(live, changes))):
        probs = layout_problems(params)
        print(f"{title}: " + ("no channel problems" if not probs else f"{len(probs)} channel problem(s)"))
        for p in probs:
            print(f"  - {p}")
        rc = rc or (1 if probs and title != "as the file is" else 0)
    return rc


if __name__ == "__main__":
    sys.exit(main())
