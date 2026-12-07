"""Probes of single ArduPilot behaviours the supervisor relies on (ASSUMPTIONS.md), against SITL.

    PYTHONPATH=. python -m flight.sitl.probes            # every probe, writes PROBES_SITL.md
    PYTHONPATH=. python -m flight.sitl.probes a23 a24    # some of them

No supervisor runs here. The scripted safety pilot flies through SITL's simulated receiver and the
probe sends single MAVLink commands itself (never a forced arm, never a parameter write outside our
own SITL). Each probe prints what ArduPilot did, so the ASSUMPTIONS table can quote it.
"""

from __future__ import annotations

import sys
import traceback
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from ..config import MODE_ALT_HOLD, MODE_LAND, MODE_STABILIZE
from ..fake_vehicle import ScriptedPilot
from .harness import SitlRun


@dataclass
class Probe:
    key: str
    question: str
    answer: str = ""
    facts: Dict[str, object] = field(default_factory=dict)
    timeline: List[str] = field(default_factory=list)


def _pilot(**kw) -> ScriptedPilot:
    p = ScriptedPilot(authority=False, correct_drift=True, lower_throttle_on_touchdown=False)
    p.throttle = 1000
    for k, v in kw.items():
        setattr(p, k, v)
    return p


def arm_when_ready(r: SitlRun, limit: float = 150.0) -> float:
    """Normal (never forced) arm requests every 2 s until ArduPilot's own checks let it arm."""
    end = r.clock() + limit
    last = -1e9
    while r.clock() < end:
        if r.vehicle.armed:
            return r.clock()
        if r.clock() - last >= 2.0:
            r.link.arm()
            last = r.clock()
        r.step()
    raise RuntimeError("never armed: " + "; ".join(t for _, t in r.vehicle.texts[-5:]))


def climb_to(r: SitlRun, height: float, throttle: int = 1700, hover: int = 1500, limit: float = 20.0) -> None:
    r.pilot.throttle = throttle
    if not r.run(limit, until=lambda s: s.vehicle.z >= height):
        raise RuntimeError(f"never reached {height} m (at {r.vehicle.z:.2f} m)")
    r.pilot.throttle = hover
    r.run(1.0)


def finish(r: SitlRun, p: Probe) -> Probe:
    """Bring it down whatever the probe did, and keep the timeline."""
    r.pilot.kill = False
    if r.vehicle.armed:
        r.pilot.mode = MODE_LAND
        r.pilot.lower_throttle_on_touchdown = True
        r.run(60, until=lambda s: not s.vehicle.armed)
    p.timeline = r.timeline()
    p.facts.setdefault("max_true_height_m", round(r.vehicle.max_z, 2))
    return p


# ============================================================ probes
def a12(inst: int) -> Probe:
    """LAND with the throttle stick centred and no override: does it disarm on touchdown?"""
    p = Probe("a12", "LAND with the pilot's throttle stick centred (1500) and no MAVLink override: "
                     "does ArduPilot disarm after touchdown?")
    with SitlRun(False, instance=inst, pilot=_pilot(), with_supervisor=False) as r:
        arm_when_ready(r)
        climb_to(r, 0.8)
        t0 = r.clock()
        r.pilot.mode = MODE_LAND  # throttle stays at 1500
        touch = r.run(30, until=lambda s: s.vehicle.landed)
        t_touch = r.clock()
        disarmed = r.run(15, until=lambda s: not s.vehicle.armed)
        p.facts.update(touchdown_after_s=round(t_touch - t0, 2) if touch else None,
                       disarmed=disarmed, disarm_after_touchdown_s=round(r.clock() - t_touch, 2) if disarmed else None)
        p.answer = (f"Disarmed {r.clock() - t_touch:.1f} s after touchdown with the stick centred: the stick does "
                    "not need to be at minimum (source wins over the docs)." if disarmed else
                    "Still armed 15 s after touchdown with the stick centred: the stick must go to minimum "
                    "(the docs win).")
        return finish(r, p)


def a23(inst: int) -> Probe:
    """A plain (not forced) MAVLink disarm in flight."""
    p = Probe("a23", "A normal MAVLink disarm (param2 = 0) while flying at 0.8 m: refused?")
    with SitlRun(False, instance=inst, pilot=_pilot(), with_supervisor=False) as r:
        arm_when_ready(r)
        climb_to(r, 0.8)
        t0 = r.clock()
        for _ in range(3):
            r.link.disarm()
            r.run(0.7)
        still = r.vehicle.armed
        texts = [t for at, t in r.vehicle.texts if at >= t0]
        acks = [m for at, m in r.sniffer.sent if at >= t0 and m.get_type() == "COMMAND_LONG"]
        p.facts.update(still_armed=still, disarm_requests=len(acks), texts=texts[:5], height_m=round(r.vehicle.z, 2))
        p.answer = ("Refused: still armed and flying after three disarm requests." if still else
                    "NOT refused: ArduPilot disarmed in flight on a plain MAVLink disarm.")
        return finish(r, p)


def a24(inst: int) -> Probe:
    """Motor Emergency Stop (RC option 31) while hovering."""
    p = Probe("a24", "Kill switch (RC6 option 31, Motor Emergency Stop) at 0.8 m: do the motors stop, and does it "
                     "disarm afterwards?")
    with SitlRun(False, instance=inst, pilot=_pilot(), with_supervisor=False) as r:
        arm_when_ready(r)
        climb_to(r, 0.8)
        t0 = r.clock()
        r.pilot.kill = True
        r.run(0.5)
        servo_after = list(r.vehicle.servo)
        hit = r.run(5, until=lambda s: s.vehicle.z <= 0.15)
        t_ground = r.clock()
        disarmed = r.run(15, until=lambda s: not s.vehicle.armed)
        p.facts.update(motor_pwm_0p5s_after=servo_after, ground_after_s=round(t_ground - t0, 2) if hit else None,
                       disarmed=disarmed, disarm_after_ground_s=round(r.clock() - t_ground, 2) if disarmed else None,
                       texts=[t for at, t in r.vehicle.texts if at >= t0][:6])
        p.answer = (f"Motors to {servo_after} PWM within 0.5 s; on the ground after {t_ground - t0:.1f} s; "
                    + (f"disarmed {r.clock() - t_ground:.1f} s later." if disarmed else "still armed 15 s later."))
        return finish(r, p)


def _a20(gps: bool, inst: int) -> Probe:
    p = Probe(f"a20_gps_{'on' if gps else 'off'}",
              f"Altitude fence (FENCE_ALT_MAX 2 m, FENCE_ACTION Land) with GPS {'on' if gps else 'off'}: "
              "climbing past it in STABILIZE (no avoidance), does ArduPilot switch to LAND?")
    with SitlRun(gps, instance=inst, pilot=_pilot(mode=MODE_STABILIZE), with_supervisor=False) as r:
        arm_when_ready(r)
        t0 = r.clock()
        r.pilot.throttle = 1650
        breached = r.run(25, until=lambda s: s.vehicle.mode == MODE_LAND or s.vehicle.z > 3.5)
        z_at = r.vehicle.z
        r.pilot.throttle = 1450
        r.run(1.0)
        texts = [t for at, t in r.vehicle.texts if at >= t0]
        p.facts.update(land_at_true_height_m=round(z_at, 2) if r.vehicle.mode == MODE_LAND else None,
                       mode_after=r.vehicle.mode, texts=texts[:6])
        p.answer = (f"Yes: LAND at a true {z_at:.2f} m." if r.vehicle.mode == MODE_LAND else
                    f"No fence action by {z_at:.2f} m true height (probe stopped there).")
        return finish(r, p)


def a20_gps_off(inst: int) -> Probe:
    return _a20(False, inst)


def a20_gps_on(inst: int) -> Probe:
    return _a20(True, inst)


def a3(inst: int) -> Probe:
    """RC override from a sysid other than MAV_GCS_SYSID (255)."""
    p = Probe("a3", "With the authority switch on, is an RC_CHANNELS_OVERRIDE from sysid 200 ignored, and one from "
                    "sysid 255 (MAV_GCS_SYSID) honoured?")
    with SitlRun(False, instance=inst, pilot=_pilot(authority=True, throttle=1000), with_supervisor=False) as r:
        r.run(15)

        class W:
            def write(self, b):
                r.sup_t.write(b)
        results = {}
        for sysid, pwm in ((200, 1300), (255, 1200)):
            mav = mavlink.MAVLink(W(), srcSystem=sysid, srcComponent=190)
            chans = [65535] * 8
            chans[2] = pwm
            seen = []
            end = r.clock() + 2.0
            while r.clock() < end:
                mav.rc_channels_override_send(1, 1, *chans)
                r.run(0.1)
                if r.vehicle.rc:
                    seen.append(r.vehicle.rc[2])
            results[sysid] = seen[-1] if seen else None
            mav.rc_channels_override_send(1, 1, *([0] * 8))  # release
            r.run(1.5)
        p.facts.update(rc3_with_sysid_200=results[200], rc3_with_sysid_255=results[255], pilot_rc3=1000)
        p.answer = (f"sysid 200 -> ch3 {results[200]} (pilot's 1000 = ignored), sysid 255 -> ch3 {results[255]} "
                    f"({'honoured' if results[255] == 1200 else 'NOT honoured'}).")
        return finish(r, p)


PROBES: List[Callable[[int], Probe]] = [a3, a12, a20_gps_off, a20_gps_on, a23, a24]


def run(names: Optional[List[str]] = None) -> List[Probe]:
    import multiprocessing as mp
    todo = [f for f in PROBES if not names or f.__name__ in names]
    with mp.Pool(min(4, len(todo))) as pool:
        return pool.starmap(_one, [(f.__name__, i % 4) for i, f in enumerate(todo)])


def _one(name: str, inst: int) -> Probe:
    fn = next(f for f in PROBES if f.__name__ == name)
    try:
        return fn(inst)
    except Exception as e:  # report, don't hide
        return Probe(name, fn.__doc__ or name, f"ERROR: {type(e).__name__}: {e}",
                     timeline=traceback.format_exc().splitlines()[-8:])


def write(probes: List[Probe], path: Path) -> None:
    lines = ["# ArduPilot behaviour probes against SITL (Copter-4.7.3)", "",
             "Generated by `PYTHONPATH=. python -m flight.sitl.probes`. No supervisor: the scripted pilot flies, the",
             "probe sends single plain MAVLink commands. Settles assumptions in `ASSUMPTIONS.md`.", ""]
    for p in probes:
        lines += [f"## {p.key.upper()}", "", f"Question: {p.question}", "", f"Answer: {p.answer}", ""]
        if p.facts:
            lines += ["Facts: " + ", ".join(f"{k}={v}" for k, v in p.facts.items()), ""]
        lines += ["```", *p.timeline[-30:], "```", ""]
    path.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    names = sys.argv[1:] or None
    out = run(names)
    for p in out:
        print(f"{p.key}: {p.answer}\n  {p.facts}")
    if not names:
        write(out, Path(__file__).resolve().parents[2] / "PROBES_SITL.md")
