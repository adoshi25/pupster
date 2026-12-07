"""Read an ArduPilot dataflash log (.bin) from a tethered hover or a hop, and report the numbers the
supervisor's limits were guessed from. Offline only: it reads a file and touches no hardware.

    .venv/bin/python -m flight.tools.flight_log 00000012.BIN            # report to the terminal
    .venv/bin/python -m flight.tools.flight_log 00000012.BIN --md out.md

What it reports, and which guess each number checks:
- hover throttle (CTUN.ThO while level and still, and ArduPilot's learned CTUN.ThH): the SITL model's
  hoverThrOut, and whether climb_step_pwm still means a gentle climb;
- hover current (BAT.Curr) and the minutes from a full pack to the 70% land mark: D-bat-6..9 (4.9-5.5 min);
- loaded voltage sag per cell: battery_sag_v_per_cell (3.5 V) has room;
- the altitude-vs-climb gap (|integral of CTUN.CRt - change in CTUN.Alt| over 1 s), the same number the
  D-baro-1 check lands on (alt_consistency_max_m, 0.25 m): it must stay well under the limit in a good flight;
- barometer vs EKF altitude (CTUN.BAlt vs CTUN.Alt);
- vibration (VIBE) and clipping: ArduPilot's guidance is under 30 m/s/s, never clipping;
- attitude wobble (ATT roll/pitch spread): the heavy, low pack may need tuning;
- ArduPilot's messages (MSG) and mode changes (MODE).

The analysis works on plain records ({"type": "CTUN", "t": seconds, fields...}) so the tests don't need a
.bin file; `read_bin` makes those records from a real log with pymavlink.
"""

from __future__ import annotations

import argparse
import math
import statistics
import sys
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence

from ..config import DEFAULT, FlightConfig

TYPES = ("CTUN", "BAT", "VIBE", "ATT", "MSG", "MODE", "PARM", "ARM", "EV")
AIRBORNE_ALT_M = 0.15  # above this EKF height (and armed, throttle up) counts as flying
STILL_CRT_MPS = 0.10  # |climb rate| under this counts as hovering
VIBE_GOOD = 30.0  # m/s/s (ArduPilot measuring-vibration page: below 30 is acceptable)
VIBE_BAD = 60.0


@dataclass
class Report:
    lines: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    numbers: Dict[str, Optional[float]] = field(default_factory=dict)

    def add(self, text: str) -> None:
        self.lines.append(text)

    def warn(self, text: str) -> None:
        self.warnings.append(text)

    def text(self) -> str:
        out = list(self.lines)
        out.append("")
        out += [f"WARNING: {w}" for w in self.warnings] or ["No warnings."]
        return "\n".join(out)


def read_bin(path: str, types: Sequence[str] = TYPES) -> List[dict]:
    """Records from a dataflash log, with "t" in seconds since boot."""
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(path)
    out = []
    while True:
        msg = m.recv_match(type=list(types), blocking=False)
        if msg is None:
            break
        d = msg.to_dict()
        d["type"] = d.pop("mavpackettype")
        d["t"] = d.get("TimeUS", 0) / 1e6
        out.append(d)
    return out


def _of(records: Iterable[dict], kind: str) -> List[dict]:
    return [r for r in records if r["type"] == kind]


def _median(xs: Sequence[float]) -> Optional[float]:
    return statistics.median(xs) if xs else None


def armed_spans(records: Sequence[dict]) -> List[tuple]:
    """(start, end) of each armed period, from ARM records (ArmState 1/0) or EV ids 10/11. With the default
    LOG_DISARMED 0 the log itself starts at arming, so a disarm with no arm before it opens at the first record."""
    spans, start = [], None
    first_t = min((r["t"] for r in records), default=0.0)
    for r in records:
        if r["type"] == "ARM":
            on = bool(r.get("ArmState"))
        elif r["type"] == "EV" and r.get("Id") in (10, 11):
            on = r["Id"] == 10
        else:
            continue
        if on and start is None:
            start = r["t"]
        elif not on:
            if start is None and not spans:
                start = first_t
            if start is not None:
                spans.append((start, r["t"]))
            start = None
    if start is not None:
        last = max((r["t"] for r in records), default=start)
        spans.append((start, last))
    return spans


def _inside(t: float, spans: Sequence[tuple]) -> bool:
    return any(a <= t <= b for a, b in spans)


def altitude_gap(ctun: Sequence[dict], window_s: float) -> Optional[float]:
    """Largest |integral of CRt - change in Alt| over any window_s of consecutive airborne CTUN records."""
    worst, j = None, 0
    for i in range(1, len(ctun)):
        while ctun[i]["t"] - ctun[j]["t"] > window_s:
            j += 1
        if ctun[i]["t"] - ctun[j]["t"] < 0.9 * window_s:
            continue
        seg = ctun[j:i + 1]
        if any(b["t"] - a["t"] > 0.5 for a, b in zip(seg, seg[1:])):
            continue  # a gap in the log (landed in between): don't integrate across it
        integral = sum((b["t"] - a["t"]) * (a["CRt"] + b["CRt"]) / 2.0 for a, b in zip(seg, seg[1:]))
        gap = abs(integral - (seg[-1]["Alt"] - seg[0]["Alt"]))
        worst = gap if worst is None else max(worst, gap)
    return worst


def analyse(records: Sequence[dict], cfg: FlightConfig = DEFAULT) -> Report:
    rep = Report()
    params = {r["Name"]: r["Value"] for r in _of(records, "PARM")}
    spans = armed_spans(records)
    armed_s = sum(b - a for a, b in spans)
    ctun = [r for r in _of(records, "CTUN") if _inside(r["t"], spans)]
    flying = [r for r in ctun if r["Alt"] > AIRBORNE_ALT_M and r.get("ThO", 0) > 0.05]
    still = [r for r in flying if abs(r["CRt"]) < STILL_CRT_MPS]
    air_t = [r["t"] for r in flying]
    t_air = (lambda t: bool(air_t) and air_t[0] <= t <= air_t[-1])
    rep.add(f"Armed {len(spans)} time(s), {armed_s:.1f} s in all; airborne records {len(flying)}, "
            f"hovering records {len(still)}.")
    rep.numbers["armed_s"] = round(armed_s, 1)
    if flying:
        rep.numbers["max_alt_m"] = round(max(r["Alt"] for r in flying), 2)
        rep.add(f"Highest EKF altitude {rep.numbers['max_alt_m']} m.")

    # hover throttle
    tho = _median([r["ThO"] for r in still])
    thh = still[-1].get("ThH") if still else None
    rep.numbers.update(hover_throttle=None if tho is None else round(tho, 3),
                       learned_hover_throttle=None if thh is None else round(thh, 3))
    if tho is not None:
        rep.add(f"Hover throttle: median ThO {tho:.3f} while still; ArduPilot's learned MOT_THST_HOVER "
                f"{thh if thh is None else round(thh, 3)}. SITL model hoverThrOut is 0.45 (flying_pupper_6s.json).")
        if tho > 0.6:
            rep.warn(f"hover throttle {tho:.2f} is high: little thrust margin for a 5 kg vehicle")

    # battery
    bat = [r for r in _of(records, "BAT") if r.get("Inst", 0) == 0]
    hover_amps = _median([r["Curr"] for r in bat if t_air(r["t"]) and r.get("Curr", 0) > 1.0])
    cells = cfg.battery_cells
    capacity = params.get("BATT_CAPACITY", cfg.battery_capacity_mah)
    rep.numbers["hover_current_a"] = None if hover_amps is None else round(hover_amps, 1)
    if hover_amps:
        minutes = capacity * cfg.battery_land_used_fraction / (hover_amps * 1000.0 / 60.0)
        rep.numbers["minutes_to_land_mark"] = round(minutes, 1)
        rep.add(f"Hover current {hover_amps:.1f} A: about {minutes:.1f} min of hover from a full {capacity:.0f} mAh "
                f"pack to the {cfg.battery_land_used_fraction:.0%} land mark (estimate was 4.9-5.5 min at ~45 A).")
        if hover_amps > 55:
            rep.warn(f"hover current {hover_amps:.0f} A is above the ~45 A estimate: re-derive the battery limits")
    loaded = [r["Volt"] / cells for r in bat if t_air(r["t"]) and r.get("Volt")]
    if loaded:
        rep.numbers["min_loaded_v_per_cell"] = round(min(loaded), 3)
        rep.add(f"Lowest loaded voltage {min(loaded):.2f} V/cell (supervisor lands under "
                f"{cfg.battery_sag_v_per_cell:g} V/cell for {cfg.battery_sag_hold_s:g} s).")
        if min(loaded) < cfg.battery_sag_v_per_cell + 0.1:
            rep.warn("loaded voltage came within 0.1 V/cell of the sag limit")
    used = [r.get("CurrTot") for r in bat if r.get("CurrTot") is not None]
    if used:
        rep.numbers["mah_used"] = round(max(used))
        rep.add(f"Used {max(used):.0f} mAh in this log.")

    # altitude consistency (D-baro-1)
    gap = altitude_gap(flying, cfg.alt_consistency_window_s)
    rep.numbers["max_alt_vs_climb_gap_m"] = None if gap is None else round(gap, 3)
    if gap is not None:
        rep.add(f"Altitude vs climb rate: worst gap {gap:.3f} m over {cfg.alt_consistency_window_s:g} s "
                f"(the supervisor lands at {cfg.alt_consistency_max_m:g} m; SITL's healthy hops: up to 0.10 m).")
        if gap > 0.5 * cfg.alt_consistency_max_m:
            rep.warn(f"altitude-vs-climb gap {gap:.2f} m is over half the {cfg.alt_consistency_max_m:g} m limit: "
                     "the D-baro-1 check may trip in a healthy hop; look at the baro (prop wash?) before raising it")
    baro_diff = [abs(r["BAlt"] - r["Alt"]) for r in flying if r.get("BAlt") is not None]
    if baro_diff:
        rep.numbers["max_baro_vs_ekf_m"] = round(max(baro_diff), 2)
        rep.add(f"Barometer vs EKF altitude: up to {max(baro_diff):.2f} m apart while flying.")

    # vibration
    vibe = [r for r in _of(records, "VIBE") if t_air(r["t"])]
    if vibe:
        worst = max(max(r["VibeX"], r["VibeY"], r["VibeZ"]) for r in vibe)
        clips = max(r.get("Clip", 0) for r in vibe) - min(r.get("Clip", 0) for r in vibe)
        rep.numbers.update(max_vibration=round(worst, 1), new_clips=clips)
        rep.add(f"Vibration: worst axis {worst:.1f} m/s/s (good under {VIBE_GOOD:g}), {clips} new clipping events.")
        if worst > VIBE_GOOD or clips:
            rep.warn(f"vibration {worst:.0f} m/s/s / {clips} clips: "
                     f"{'bad' if worst > VIBE_BAD else 'marginal'}; check prop balance and FC mounting")

    # attitude wobble
    att = [r for r in _of(records, "ATT") if t_air(r["t"])]
    if len(att) > 10:
        sd = max(statistics.pstdev([r["Roll"] for r in att]), statistics.pstdev([r["Pitch"] for r in att]))
        peak = max(max(abs(r["Roll"]), abs(r["Pitch"])) for r in att)
        rep.numbers.update(attitude_sd_deg=round(sd, 2), attitude_peak_deg=round(peak, 1))
        rep.add(f"Attitude while flying: roll/pitch spread {sd:.2f} deg (1 sigma), largest {peak:.1f} deg.")
        if sd > 3.0 or peak > 15.0:
            rep.warn("roll/pitch wobble is large: look for oscillation before any supervised hop (tuning?)")

    # events
    modes = [f"{r['t']:.1f} s mode {r.get('Mode')} (reason {r.get('Rsn')})" for r in _of(records, "MODE")]
    msgs = [f"{r['t']:.1f} s {r.get('Message', '')}" for r in _of(records, "MSG")]
    if modes:
        rep.add("Mode changes: " + "; ".join(modes[:12]))
    alarming = [m for m in msgs if any(k in m.lower() for k in ("failsafe", "error", "crash", "thrust loss",
                                                                 "ekf", "fence", "vibration", "baro"))]
    if alarming:
        rep.add("Messages worth reading: " + "; ".join(alarming[:12]))
        if any("thrust loss" in m.lower() or "crash" in m.lower() for m in alarming):
            rep.warn("ArduPilot reported thrust loss or a crash")
    return rep


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("log", help="dataflash .bin file (download it in QGroundControl: Analyze Tools, Log Download)")
    ap.add_argument("--md", help="also write the report to this Markdown file")
    a = ap.parse_args(argv)
    rep = analyse(read_bin(a.log))
    text = rep.text()
    print(text)
    if a.md:
        with open(a.md, "w") as f:
            f.write(f"# Flight log report: {a.log}\n\n" + "\n".join(f"- {l}" if l else "" for l in text.splitlines()) + "\n")
    return 1 if rep.warnings else 0


if __name__ == "__main__":
    sys.exit(main())
