"""End-to-end scenarios: supervisor + real link + fake vehicle, on simulated time.

Each scenario covers one row of DESIGN.md §9 (or the normal hop) and returns a
`Outcome` with pass/fail and what happened. The tests run every scenario with
GPS off and with GPS on; `python -m flight.scenarios` writes RESULTS.md.

These run against the FAKE vehicle: they show that the supervisor does what it
should *if* ArduPilot behaves as ASSUMPTIONS.md says. They must be repeated in
ArduPilot SITL and on the bench.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional

from .config import DEFAULT, MODE_LAND, MODE_LOITER, MODE_STABILIZE, FlightConfig
from .fake_vehicle import ScriptedPilot
from .params.check import compare
from .params.safety import load_safety_list, request_names
from .sim import Sim
from .supervisor import State, Supervisor

HOP_HEIGHT, HOP_HOLD = 0.5, 3.0
TIME_LIMIT_S = 90.0


@dataclass
class Outcome:
    name: str
    gps: bool
    passed: bool
    summary: str
    checks: Dict[str, bool] = field(default_factory=dict)
    timeline: List[str] = field(default_factory=list)
    sim: Optional[Sim] = None


VEHICLE_DEFAULTS: Dict[str, object] = {}  # e.g. {"honor_heartbeat_interval": False}: every scenario at 1 Hz heartbeats


def build(gps: bool, cfg: FlightConfig = DEFAULT, *, pupper_reports: bool = True, udp: bool = False,
          pilot: Optional[ScriptedPilot] = None, params_update: Optional[Dict[str, float]] = None, **vehicle_kw) -> Sim:
    """A Sim with a supervisor wired in, connected and READY, authority off at hand-off.

    params_update: board settings changed before the golden copy is taken (as if re-exported after the change)."""
    vehicle_kw = {**VEHICLE_DEFAULTS, **vehicle_kw}
    sim = Sim(cfg, gps=gps, udp=udp, pilot=pilot or ScriptedPilot(authority=False), **vehicle_kw)
    sim.vehicle.params.update(params_update or {})
    safety = load_safety_list()
    golden = {k: v for k, v in sim.vehicle.params.items()}  # the fake's params are the golden file here
    sup = Supervisor(sim.link, cfg, sim.clock, param_names=request_names(safety),
                     param_check=lambda live: compare(live, golden, safety, require_all=True))
    sim.supervisor = sup
    sim.pupper_reports = pupper_reports
    sim.observers.append(lambda s: s.supervisor.report_pupper(True, "flight pose, upright, queue empty, ears off")
                         if getattr(s, "pupper_reports", True) else None)
    sim.run(4.0)
    assert sup.state == State.READY, sup.status()
    return sim


def request_hop_and_hand_over(sim: Sim, height: float = HOP_HEIGHT, hold: float = HOP_HOLD, after_s: float = 2.0):
    """Ask for a hop; the safety pilot switches authority on `after_s` later."""
    reply = sim.supervisor.request_hop(height, hold)
    assert reply.ok, reply.message
    sim.pilot.at(sim.clock() + after_s, "authority ON", lambda p: setattr(p, "authority", True))
    return reply


def run_to_state(sim: Sim, state: State, limit: float = 30.0) -> bool:
    return sim.run(limit, until=lambda s: s.supervisor.state == state)


def settle(sim: Sim, limit: float = TIME_LIMIT_S) -> None:
    """Run until the drone is disarmed on the ground and the supervisor has stopped flying."""
    sim.run(limit, until=lambda s: (not s.vehicle.armed and s.vehicle.landed
                                    and s.supervisor.state in (State.LANDED, State.READY, State.FAULT)))


def timeline(sim: Sim) -> List[str]:
    t0 = None
    items = [(t, f"supervisor {state}: {text}") for t, state, text in sim.supervisor.events]
    items += [(t, f"vehicle: {text}") for t, text in sim.vehicle.events]
    items.sort(key=lambda i: i[0])
    out = []
    for t, text in items:
        t0 = t if t0 is None else t0
        out.append(f"{t - t0:7.2f} s  {text}")
    return out


def common_checks(sim: Sim) -> Dict[str, bool]:
    v = sim.vehicle
    return {
        "never overrode a channel other than 3": not v.overrides_on_other_channels(),
        "never wrote a parameter": not v.param_set_attempts,
        "never forced arming": v.forced_arm_requests == 0,
        "ended disarmed on the ground": (not v.armed) and v.landed,
        "never above the test ceiling": v.max_z <= sim.cfg.test_ceiling_m,
    }


def finish(name: str, sim: Sim, checks: Dict[str, bool], summary: str) -> Outcome:
    checks = {**checks, **common_checks(sim)}
    return Outcome(name, sim.vehicle.gps_enabled, all(checks.values()), summary, checks, timeline(sim), sim)


def _in_hold(sim: Sim, seconds: float = 1.0) -> None:
    assert run_to_state(sim, State.HOLD), sim.supervisor.status()
    sim.run(seconds)


# ============================================================ scenarios
def full_hop(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    run_to_state(sim, State.HOLD)
    hold_start = sim.clock()
    run_to_state(sim, State.LANDING)
    held = sim.clock() - hold_start
    settle(sim)
    s = sim.supervisor
    return finish("Full hop: 0.5 m, hold 3 s, land, disarm", sim, {
        "reached 0.5 m": sim.vehicle.max_z >= 0.45,
        "held about 3 s": 2.9 <= held <= 3.3,
        "supervisor LANDED": s.state == State.LANDED and "landed and disarmed" in s.last_outcome,
    }, f"max {sim.vehicle.max_z:.2f} m, held {held:.1f} s, {s.last_outcome}")


def supervisor_killed(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    killed = sim.clock()
    sim.kill_supervisor()
    released_at = None
    landed_mode_at = None
    for _ in range(int(TIME_LIMIT_S / sim.dt)):
        sim.step()
        if released_at is None and not sim.vehicle.override_active(3):
            released_at = sim.clock() - killed
        if landed_mode_at is None and sim.vehicle.mode == MODE_LAND:
            landed_mode_at = sim.clock() - killed
        if not sim.vehicle.armed and sim.vehicle.landed:
            break
    v = sim.vehicle
    return finish("Supervisor killed mid-hold", sim, {
        "throttle back to the pilot's stick within RC_OVERRIDE_TIME": released_at is not None and released_at <= 1.1,
        "GCS failsafe switched to LAND": v.gcs_failsafe and landed_mode_at is not None,
        "GCS failsafe within FS_GCS_TIMEOUT": landed_mode_at is not None and landed_mode_at <= 2.2,
    }, f"override released after {released_at:.2f} s, GCS failsafe LAND after {landed_mode_at:.2f} s, "
       f"disarmed on the ground")


def telemetry_freeze(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    frozen = sim.clock()
    sim.vehicle.telemetry_enabled = False
    run_to_state(sim, State.LANDING, 2.0)
    reacted = sim.clock() - frozen
    reason = sim.supervisor.land_reason
    sim.run(8.0)  # the vehicle lands blind (as far as the supervisor knows)
    sim.vehicle.telemetry_enabled = True
    settle(sim)
    return finish("Telemetry freeze", sim, {
        "LANDING within 0.4 s": sim.supervisor.state != State.HOLD and reacted <= 0.4,
        "reason names the 0.3 s limit": "0.3 s" in reason,
        "vehicle went to LAND": any(m == MODE_LAND and src == "mavlink" for _, m, src in sim.vehicle.mode_changes),
    }, f"LANDING after {reacted:.2f} s: {reason}")


def authority_off(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    t_off = sim.clock()
    sim.pilot.authority = False
    run_to_state(sim, State.PASSIVE, 1.0)
    n_after = len(sim.vehicle.received)
    sim.pilot.at(sim.clock() + 2.0, "mode switch to LAND", lambda p: setattr(p, "mode", MODE_LAND))
    settle(sim)
    after = [m.get_type() for t, m in sim.vehicle.received[n_after:] if t > t_off + 0.2]
    return finish("Authority switched off mid-hold", sim, {
        "PASSIVE": sim.supervisor.passive_reason is not None and "authority off" in sim.supervisor.passive_reason,
        "only heartbeats after PASSIVE": set(after) <= {"HEARTBEAT"},
        "pilot's throttle at once": sim.vehicle.effective(3) == sim.pilot.throttle,
    }, f"PASSIVE ({sim.supervisor.passive_reason}); afterwards the supervisor sent only {sorted(set(after))}")


def mode_changed(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    sim.pilot.mode = MODE_STABILIZE
    run_to_state(sim, State.PASSIVE, 1.0)
    reason = sim.supervisor.passive_reason or ""
    sim.pilot.at(sim.clock() + 2.0, "mode switch to LAND", lambda p: setattr(p, "mode", MODE_LAND))
    settle(sim)
    return finish("Mode changed by the pilot", sim, {
        "PASSIVE": "STABILIZE" in reason or "moved the mode switch" in reason,
        "supervisor never changed mode afterwards": [src for _, m, src in sim.vehicle.mode_changes][-1] != "mavlink",
    }, f"PASSIVE: {reason}")


def low_battery(gps: bool) -> Outcome:
    sim = build(gps)
    sim.vehicle.r_internal = 0.12  # a tired pack: ~0.8 V/cell of sag at hover current (healthy: 0.06)
    request_hop_and_hand_over(sim)
    run_to_state(sim, State.LANDING, 30.0)
    reason = sim.supervisor.land_reason
    settle(sim)
    return finish("Low battery", sim, {"LANDED because of the battery": "V/cell" in reason},
                  f"LANDING: {reason}")


def climb_timeout(gps: bool) -> Outcome:
    sim = build(gps, params={"PILOT_SPEED_UP": 20})  # far too weak a climb
    request_hop_and_hand_over(sim)
    run_to_state(sim, State.LANDING, 30.0)
    reason = sim.supervisor.land_reason
    settle(sim)
    return finish("Climb timeout", sim, {"climb timeout after 10 s": "climb timeout" in reason and "10 s" in reason},
                  f"LANDING: {reason}")


def altitude_ceiling(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim, 0.5)
    # A 0.6 m/s updraft for 1.5 s lifts it past target + margin. (An updraft stronger than the LAND
    # descent speed, 0.35 m/s, would keep lifting it while landing: no software can beat that; the tether caps it.)
    sim.vehicle.updraft_mps = 0.6
    gust_end = sim.clock() + 1.5
    sim.run(1.5, until=lambda s: s.supervisor.state == State.LANDING)
    reason = sim.supervisor.land_reason
    sim.run(max(0.0, gust_end - sim.clock()))
    sim.vehicle.updraft_mps = 0.0
    settle(sim)
    return finish("Altitude above target + margin", sim, {
        "LANDING on the altitude limit": "above target" in reason or "ceiling" in reason,
    }, f"LANDING: {reason} (max {sim.vehicle.max_z:.2f} m)")


def radio_loss(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    # D-radio-1: spaced overrides let ArduPilot's own radio failsafe see the dead receiver and LAND;
    # the supervisor recognises it, releases the throttle and stays out of the way.
    t0 = sim.clock()
    sim.pilot.radio_ok = False
    sim.run(2.0, until=lambda s: s.supervisor.state in (State.PASSIVE, State.LANDING))
    s = sim.supervisor
    reason = s.passive_reason if s.state == State.PASSIVE else s.land_reason
    fs = [t for t, e in sim.vehicle.events if e == "Radio Failsafe" and t >= t0]
    latency = fs[0] - t0 if fs else None
    state = s.state.value
    settle(sim)
    return finish("Safety pilot's radio lost", sim, {
        "ArduPilot radio failsafe fired within 1 s": latency is not None and latency <= 1.0,
        "supervisor named the radio failsafe and stopped overriding": "radio" in (reason or "").lower(),
    }, f"{state}: {reason}; ArduPilot radio failsafe after {'-' if latency is None else f'{latency:.2f} s'}")


def baro_bad(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    t0 = sim.clock()
    sim.vehicle.baro_ok = False
    run_to_state(sim, State.LANDING, 2.0)
    reacted = sim.clock() - t0
    reason = sim.supervisor.land_reason
    settle(sim)
    return finish("Barometer dies", sim, {
        "LANDING on barometer health within 1 s": "barometer" in reason and reacted <= 1.0,
    }, f"LANDING after {reacted:.2f} s: {reason}")


def baro_frozen(gps: bool) -> Outcome:
    """D-baro-1: readings stuck but still 'healthy'. SITL: the estimate stayed at 0 and the drone climbed past 7 m."""
    sim = build(gps)
    request_hop_and_hand_over(sim)
    run_to_state(sim, State.CLIMB, 30)
    sim.vehicle.baro_frozen = True
    run_to_state(sim, State.LANDING, 10.0)
    reason = sim.supervisor.land_reason
    settle(sim)
    return finish("Barometer freezes during the climb", sim, {
        "LANDING on altitude vs vertical speed": "disagrees with the vertical speed" in reason,
        "true height stayed under 1.0 m": sim.vehicle.max_z < 1.0,
    }, f"LANDING: {reason} (true peak {sim.vehicle.max_z:.2f} m)")


def motor_weak(gps: bool) -> Outcome:
    """D-motor-1: motor 1 at 40% thrust in the hold runs at full output; SITL showed ArduPilot says nothing."""
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    t0 = sim.clock()
    sim.vehicle.motor_mul[0] = 0.4
    run_to_state(sim, State.LANDING, 3.0)
    reacted = sim.clock() - t0
    reason = sim.supervisor.land_reason
    settle(sim)
    return finish("One motor weak in the hold", sim, {
        "LANDING on motor saturation within 1.5 s": "motor 1 at full output" in reason and reacted <= 1.5,
    }, f"LANDING after {reacted:.2f} s: {reason}")


def robot_server_crash(gps: bool) -> Outcome:
    sim = build(gps)
    request_hop_and_hand_over(sim)
    _in_hold(sim, 0.2)
    sim.pupper_reports = False  # robot/server.py (and Gemini) went away
    settle(sim)
    return finish("Robot server / Gemini goes away mid-hop", sim, {
        "hop finished normally": "hold of 3 s done" in sim.supervisor.last_outcome,
    }, sim.supervisor.last_outcome)


def wind_pilot_corrects(gps: bool) -> Outcome:
    sim = build(gps, wind_mps=(1.0, 0.5), pilot=ScriptedPilot(authority=False, correct_drift=True))
    request_hop_and_hand_over(sim)
    max_d = 0.0
    for _ in range(int(TIME_LIMIT_S / sim.dt)):
        sim.step()
        max_d = max(max_d, sim.vehicle.distance_from_takeoff())
        if not sim.vehicle.armed and sim.supervisor.state == State.LANDED:
            break
    return finish("Wind drift, the pilot corrects", sim, {
        "hop finished normally": "hold of 3 s done" in sim.supervisor.last_outcome,
        "stayed within 3 m": max_d < 3.0,
    }, f"max {max_d:.2f} m from takeoff; {sim.supervisor.last_outcome}")


def wind_drift_uncorrected(gps: bool) -> Outcome:
    sim = build(gps, wind_mps=(2.5, 0.0), pilot=ScriptedPilot(authority=False, correct_drift=False))
    request_hop_and_hand_over(sim)
    sim.run(30.0, until=lambda s: s.supervisor.state in (State.LANDING, State.LANDED))
    reason = sim.supervisor.land_reason
    settle(sim)
    if gps:
        checks = {"LANDING on drift past the 3 m radius": "drifted" in reason}
        summary = f"LANDING: {reason}"
    else:
        # No GPS: the supervisor has no way to see drift. Nothing lands it early; the pilot and tether must.
        checks = {"no GPS: no drift check (expected), hop ends normally": "hold of 3 s done" in reason}
        summary = (f"no drift check without GPS; drifted {sim.vehicle.distance_from_takeoff():.1f} m "
                   f"(the pilot and the tether are the only protection)")
    return finish("Wind drift, the pilot doesn't correct", sim, checks, summary)


def loiter_hover(gps: bool) -> Outcome:
    """D-mode-1: the pilot selects LOITER. With GPS it holds its spot in wind nobody corrects; without, no hop."""
    sim = build(gps, wind_mps=(2.5, 0.0), pilot=ScriptedPilot(authority=False, correct_drift=False, mode=MODE_LOITER))
    if not gps:
        reply = sim.supervisor.request_hop(HOP_HEIGHT, HOP_HOLD)
        return finish("Hover in LOITER, 2.5 m/s wind, the pilot doesn't correct", sim, {
            "refused before anything moved": not reply.ok and "LOITER needs a healthy GPS" in reply.message,
            "never armed": not any(src == "armed" for src in getattr(sim.vehicle, "events", [])) and not sim.vehicle.armed,
        }, f"refused: {reply.message}")
    request_hop_and_hand_over(sim)
    settle(sim)
    s = sim.supervisor
    drift = sim.vehicle.distance_from_takeoff()
    return finish("Hover in LOITER, 2.5 m/s wind, the pilot doesn't correct", sim, {
        "reached 0.5 m": sim.vehicle.max_z >= 0.45,
        "stayed in LOITER until LAND": all(m in (MODE_LOITER, MODE_LAND) for _, m, _ in sim.vehicle.mode_changes[1:]),
        "held its spot (under 0.5 m)": drift < 0.5,
        "landed and disarmed": s.state == State.LANDED and "landed and disarmed" in s.last_outcome,
    }, f"max {sim.vehicle.max_z:.2f} m, {drift:.2f} m from takeoff, {s.last_outcome}")


def loiter_gps_lost(gps: bool) -> Outcome:
    """GPS lost while hovering in LOITER: ArduPilot's EKF failsafe lands (FS_EKF_ACTION 1); the supervisor lets it."""
    sim = build(True, pilot=ScriptedPilot(authority=False, mode=MODE_LOITER))
    request_hop_and_hand_over(sim)
    _in_hold(sim)
    sim.vehicle.gps_enabled = False
    settle(sim)
    s = sim.supervisor
    return finish("GPS lost while hovering in LOITER", sim, {
        "ArduPilot switched to LAND (EKF failsafe)": any(m == MODE_LAND and "EKF" in src for _, m, src in sim.vehicle.mode_changes),
        "supervisor stopped commanding (PASSIVE) or landed": s.state in (State.PASSIVE, State.LANDED),
    }, f"{s.state.value}: {s.last_outcome or s.status().get('passive_reason', '')}")


loiter_gps_lost.gps_settings = (True,)


# ============================================================ the cross (D-cross-1)
CROSS_CFG = DEFAULT.with_(cross_enabled=True)
CROSS_DISTANCE, CROSS_HEIGHT = 9.0, 1.0
CROSS_PARAMS = {"FENCE_ALT_MAX": 2.5}  # a 1.0 m cross needs the fence's climb stop (ALT_MAX - MARGIN) at 1.3 m or more


def build_cross(gps: bool = True, **kw) -> Sim:
    kw.setdefault("pilot", ScriptedPilot(authority=False, correct_drift=False, mode=MODE_LOITER))
    kw.setdefault("params_update", CROSS_PARAMS)
    return build(gps, CROSS_CFG, **kw)


def request_cross_and_hand_over(sim: Sim, distance: float = CROSS_DISTANCE, height: float = CROSS_HEIGHT,
                                after_s: float = 2.0):
    reply = sim.supervisor.request_cross(distance, height)
    assert reply.ok, reply.message
    sim.pilot.at(sim.clock() + after_s, "authority ON", lambda p: setattr(p, "authority", True))
    return reply


def cruise_window(sim: Sim) -> List[tuple]:
    """(start, end) supervisor times of each CRUISE."""
    out, start = [], None
    for t, state, text in sim.supervisor.events:
        if "-> CRUISE" in text:
            start = t
        elif start is not None and text.startswith("CRUISE ->"):
            out.append((start, t))
            start = None
    if start is not None:
        out.append((start, float("inf")))
    return out


def cross_checks(sim: Sim) -> Dict[str, bool]:
    """The cross's own channel rule instead of 'only channel 3': pitch (2) only, only during CRUISE, and only on the
    forward side of trim by the configured step; never any other channel."""
    v, cfg = sim.vehicle, sim.cfg
    other = v.overrides_on_other_channels()
    windows = cruise_window(sim)
    pitch = [(t, pwm) for t, ch, pwm in other if ch == cfg.pitch_channel]
    forward = 1500 + cfg.cross_pitch_step_pwm  # the fake board's RC2_TRIM 1500, RC2_REVERSED 1
    return {
        "never overrode a channel other than 3 and pitch": all(ch in (3, cfg.pitch_channel) for _, ch, _ in other),
        "pitch overridden only during CRUISE (+0.4 s for the message in flight)":
            all(any(a - 0.05 <= t <= b + 0.4 for a, b in windows) for t, _ in pitch),
        "pitch only ever the forward step": all(pwm == forward for _, pwm in pitch),
    }


def finish_cross(name: str, sim: Sim, checks: Dict[str, bool], summary: str) -> Outcome:
    common = common_checks(sim)
    common.pop("never overrode a channel other than 3")
    checks = {**checks, **cross_checks(sim), **common}
    return Outcome(name, sim.vehicle.gps_enabled, all(checks.values()), summary, checks, timeline(sim), sim)


def _along(sim: Sim) -> float:
    """True distance flown along the vehicle's heading from takeoff (the fake's position, not GPS)."""
    c, s_ = math.cos(sim.vehicle.yaw_rad), math.sin(sim.vehicle.yaw_rad)
    return sim.vehicle.x * c + sim.vehicle.y * s_


def _off_line(sim: Sim) -> float:
    c, s_ = math.cos(sim.vehicle.yaw_rad), math.sin(sim.vehicle.yaw_rad)
    return -sim.vehicle.x * s_ + sim.vehicle.y * c


def cross_fountain(gps: bool) -> Outcome:
    """Walk up, 'fly over the fountain': 9 m forward at 1.0 m in LOITER, settle, land. Without GPS: refused."""
    name = f"Cross {CROSS_DISTANCE:g} m at {CROSS_HEIGHT:g} m (LOITER)"
    sim = build_cross(gps)
    if not gps:
        reply = sim.supervisor.request_cross(CROSS_DISTANCE, CROSS_HEIGHT)
        return finish_cross(name, sim, {"refused before anything moved": not reply.ok and "GPS" in reply.message,
                                        "never armed": not sim.vehicle.armed},
                            f"refused: {reply.message}")
    request_cross_and_hand_over(sim)
    settle(sim)
    s, along = sim.supervisor, _along(sim)
    return finish_cross(name, sim, {
        "reached about 1.0 m": sim.vehicle.max_z >= 0.85,
        "cruised": bool(cruise_window(sim)),
        "landed on the far side (within 1 m of 9 m)": abs(along - CROSS_DISTANCE) <= 1.0,
        "stayed near the line (under 0.5 m)": abs(_off_line(sim)) < 0.5,
        "stayed in LOITER until LAND": all(m in (MODE_LOITER, MODE_LAND) for _, m, _ in sim.vehicle.mode_changes[1:]),
        "landed and disarmed": s.state == State.LANDED and "landed and disarmed" in s.last_outcome,
    }, f"max {sim.vehicle.max_z:.2f} m, landed {along:.1f} m along, {_off_line(sim):+.2f} m off the line; {s.last_outcome}")


def cross_heading_east(gps: bool) -> Outcome:
    """Pupper faces east (heading 90 deg): the cross goes east, not north."""
    sim = build_cross(True)
    sim.vehicle.yaw_rad = math.radians(90.0)
    sim.run(0.5)
    request_cross_and_hand_over(sim, distance=5.0)
    settle(sim)
    s = sim.supervisor
    return finish_cross("Cross 5 m facing east", sim, {
        "flew east about 5 m": abs(sim.vehicle.y - 5.0) <= 1.0 and abs(sim.vehicle.x) < 0.5,
        "landed and disarmed": s.state == State.LANDED and "landed and disarmed" in s.last_outcome,
    }, f"landed at north {sim.vehicle.x:+.2f} m, east {sim.vehicle.y:+.2f} m; {s.last_outcome}")


def cross_authority_off(gps: bool) -> Outcome:
    """The safety pilot switches authority off mid-cruise: overrides stop at once, LOITER brakes, the pilot has it."""
    sim = build_cross(True)
    request_cross_and_hand_over(sim)
    assert run_to_state(sim, State.CRUISE), sim.supervisor.status()
    sim.run(3.0)
    at = _along(sim)
    sim.pilot.authority = False
    sim.run(3.0)
    s = sim.supervisor
    stopped = _along(sim) - at
    return _land_after(sim, "Cross: authority off mid-cruise", stopped)


def _land_after(sim: Sim, name: str, stopped: float) -> Outcome:
    s = sim.supervisor
    passive_at = s.state_since if s.state == State.PASSIVE else None
    checks = {
        "went PASSIVE": s.state == State.PASSIVE and "authority off" in (s.passive_reason or ""),
        "stopped within 1.5 m": stopped <= 1.5,
        "no pitch override after PASSIVE": passive_at is not None and not any(
            t > passive_at + 0.05 for t, ch, pwm in sim.vehicle.overrides_on_other_channels()),
    }
    # the pilot lands by hand: LAND on the mode switch, then the vehicle disarms
    sim.pilot.mode = MODE_LAND
    settle(sim)
    return finish_cross(name, sim, checks, f"{stopped:.2f} m after authority off; the pilot landed it ({s.state.value})")


def cross_compass_off(gps: bool) -> Outcome:
    """The compass reads 30 deg off (e.g. Pupper's motors under it): the drone flies its true heading while the
    supervisor measures along the heading it was told, so it drifts off the line -> LAND before the far side."""
    sim = build_cross(True)
    sim.vehicle.compass_error_rad = math.radians(30.0)
    sim.run(0.5)
    request_cross_and_hand_over(sim)
    settle(sim)
    s = sim.supervisor
    reason = s.land_reason
    return finish_cross("Cross: compass 30 deg off", sim, {
        "landed on the line check": "of the cross line" in reason,
        "landed and disarmed": s.state == State.LANDED,
        "stopped well short of the far side": _along(sim) < CROSS_DISTANCE - 2.0,
    }, f"LAND after {_along(sim):.1f} m: {reason}")


def cross_fence_too_low(gps: bool) -> Outcome:
    """The board's FENCE_ALT_MAX 2 / FENCE_MARGIN 1 stops climbs at 1.0 m: a 1.0 m cross is refused up front."""
    sim = build_cross(True, params_update={})
    reply = sim.supervisor.request_cross(CROSS_DISTANCE, CROSS_HEIGHT)
    return finish_cross("Cross refused: the fence stops climbs at 1.0 m", sim, {
        "refused, naming FENCE_ALT_MAX": not reply.ok and "raise FENCE_ALT_MAX" in reply.message,
        "never armed": not sim.vehicle.armed,
    }, f"refused: {reply.message}")


def cross_not_loiter(gps: bool) -> Outcome:
    """The pilot left the knob on ALT_HOLD: a cross is refused (only LOITER holds position on GPS)."""
    sim = build_cross(True, pilot=ScriptedPilot(authority=False, correct_drift=False))
    reply = sim.supervisor.request_cross(CROSS_DISTANCE, CROSS_HEIGHT)
    return finish_cross("Cross refused in ALT_HOLD", sim, {
        "refused, asking for LOITER": not reply.ok and "LOITER" in reply.message,
        "never armed": not sim.vehicle.armed,
    }, f"refused: {reply.message}")


def cross_gps_lost(gps: bool) -> Outcome:
    """GPS lost mid-cruise: the supervisor lands (and ArduPilot's EKF failsafe would too)."""
    sim = build_cross(True)
    request_cross_and_hand_over(sim)
    assert run_to_state(sim, State.CRUISE), sim.supervisor.status()
    sim.run(3.0)
    sim.vehicle.gps_enabled = False
    settle(sim)
    s = sim.supervisor
    return finish_cross("Cross: GPS lost mid-cruise", sim, {
        "landed (supervisor or ArduPilot)": s.state in (State.LANDED, State.PASSIVE),
        "the cruise stopped": bool(cruise_window(sim)) and cruise_window(sim)[-1][1] != float("inf"),
    }, f"{s.state.value}: {s.land_reason or s.passive_reason}")


for _sc in (cross_heading_east, cross_authority_off, cross_compass_off, cross_fence_too_low, cross_not_loiter,
            cross_gps_lost):
    _sc.gps_settings = (True,)

SCENARIOS: List[Callable[[bool], Outcome]] = [
    full_hop, supervisor_killed, telemetry_freeze, authority_off, mode_changed, low_battery, climb_timeout,
    altitude_ceiling, radio_loss, baro_bad, baro_frozen, motor_weak, robot_server_crash, wind_pilot_corrects, wind_drift_uncorrected,
    loiter_hover, loiter_gps_lost,
    cross_fountain, cross_heading_east, cross_authority_off, cross_compass_off, cross_fence_too_low, cross_not_loiter,
    cross_gps_lost,
]


def write_results(path: Path) -> List[Outcome]:
    outcomes = [sc(gps) for sc in SCENARIOS for gps in getattr(sc, "gps_settings", (False, True))]
    lines = [
        "# End-to-end results (fake vehicle, simulated time)",
        "",
        "Generated by `python -m flight.scenarios`. These are results against the **fake vehicle**, NOT ArduPilot",
        "SITL. They show the supervisor does the right thing *if* ArduPilot behaves as `ASSUMPTIONS.md` says.",
        "Every row has to be repeated in SITL and on the bench (PLAN.md steps 13 and 16).",
        "",
        "| Scenario | GPS | Result | What happened |",
        "|---|---|---|---|",
    ]
    for o in outcomes:
        mark = "PASS" if o.passed else "FAIL: " + ", ".join(k for k, v in o.checks.items() if not v)
        lines.append(f"| {o.name} | {'on' if o.gps else 'off'} | {mark} | {o.summary} |")
    lines += ["", f"{sum(o.passed for o in outcomes)} of {len(outcomes)} scenario runs passed.", "",
              "Checks on every run: never overrode a channel other than 3, never wrote a parameter, never forced",
              "arming, ended disarmed on the ground, never above the 1.5 m test ceiling. The cross rows (D-cross-1)",
              "instead check: only throttle and pitch, pitch only during CRUISE and only the configured forward step."]
    path.write_text("\n".join(lines) + "\n")
    return outcomes


if __name__ == "__main__":
    out = write_results(Path(__file__).resolve().parent.parent / "RESULTS.md")
    for o in out:
        print(("PASS " if o.passed else "FAIL ") + f"{o.name} (GPS {'on' if o.gps else 'off'}): {o.summary}")
    sys.exit(0 if all(o.passed for o in out) else 1)
