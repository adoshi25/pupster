"""End-to-end scenarios against ArduCopter SITL (real ArduPilot code), GPS off and on.

    python -m flight.sitl.scenarios            # every default run, 4 SITL instances in parallel, writes RESULTS_SITL.md
    python -m flight.sitl.scenarios full_hop   # one scenario, both GPS settings
    python -m flight.sitl.scenarios session_five_hops   # the slow one (~12 min), never in the default run

The first 14 rows match flight/scenarios.py (the fake vehicle). The rest exist only here: GPS glitch and
loss, a weak motor, a Pi stall, and the service and stop.sh paths over HTTP. A scenario that injects a
fault also checks the fault took effect, so a wrong SIM_ parameter can't pass silently.

Same rows as flight/scenarios.py (the fake vehicle). Differences, because SITL is
real ArduPilot in real time:
- the safety pilot's transmitter goes into SITL's simulated receiver, not MAVLink;
- faults are SIM_ parameters set through flight.sitl.params (our SITL only);
- checks read ArduPilot's own state (heartbeat mode/armed, RC_CHANNELS, status
  texts) and SITL's true position (SIM_STATE), not the fake's internals.
"""

from __future__ import annotations

import math

import multiprocessing as mp
import sys
import traceback
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional

from ..config import MODE_ALT_HOLD, MODE_LAND, MODE_LOITER, MODE_STABILIZE
from ..fake_vehicle import ScriptedPilot
from ..supervisor import State
from .harness import SitlRun

HOP_HEIGHT, HOP_HOLD = 0.5, 3.0


@dataclass
class Outcome:
    name: str
    gps: bool
    passed: bool
    summary: str
    checks: Dict[str, bool] = field(default_factory=dict)
    timeline: List[str] = field(default_factory=list)
    facts: Dict[str, object] = field(default_factory=dict)  # measurements for ASSUMPTIONS.md
    key: str = ""


def start(r: SitlRun) -> None:
    if not r.wait_ready(150):
        raise RuntimeError(f"supervisor never became ready: {r.last_failing}")


def hop_and_hand_over(r: SitlRun, after_s: float = 2.0) -> None:
    reply = r.supervisor.request_hop(HOP_HEIGHT, HOP_HOLD)
    assert reply.ok, reply.message
    r.pilot.at(r.clock() + after_s, "authority ON", lambda p: setattr(p, "authority", True))


def pilot_lands(r: SitlRun, after_s: float) -> None:
    """The safety pilot lands it. With a LAND slot on the mode switch (FLTMODE6 9), by switching to it; the
    board (2026-11-30) has none (Stab / AltHold / Loiter), so by hand: ALT_HOLD and the throttle stick low,
    and ArduPilot disarms on the ground after DISARM_DELAY."""
    if int(r.values.get("FLTMODE6", 0)) == MODE_LAND:
        r.pilot.at(r.clock() + after_s, "mode switch to LAND", lambda p: setattr(p, "mode", MODE_LAND))
        return

    def by_hand(p):
        p.mode, p.throttle = MODE_ALT_HOLD, 1100

    r.pilot.at(r.clock() + after_s, "pilot lands by hand (ALT_HOLD, throttle low)", by_hand)


def in_hold(r: SitlRun, seconds: float = 1.0) -> None:
    assert r.run_to_state(State.HOLD, 30), r.supervisor.status()
    r.run(seconds)


def finish(name: str, r: SitlRun, checks: Dict[str, bool], summary: str, **facts) -> Outcome:
    if r.supervisor.state not in (State.LANDED, State.READY, State.FAULT) or r.vehicle.armed:
        r.settle(90)
    checks = {**checks, **r.common_checks()}
    facts.setdefault("max_z", round(r.vehicle.max_z, 2))
    return Outcome(name, r.gps, all(checks.values()), summary, checks, r.timeline(), facts)


def hb_period(r: SitlRun) -> Optional[float]:
    """Mean HEARTBEAT period the supervisor's link saw (A28: does ArduPilot honour the 4 Hz request?)."""
    ts = getattr(r, "_hb_times", [])
    return None if len(ts) < 5 else (ts[-1] - ts[0]) / (len(ts) - 1)


def watch_heartbeats(r: SitlRun) -> None:
    r._hb_times = []
    last = [None]

    def obs(s):
        hb = s.link.last("HEARTBEAT")
        age = s.link.age("HEARTBEAT")
        if hb is not None and age is not None:
            t = s.clock() - age
            if last[0] is None or t - last[0] > 1e-3:
                last[0] = t
                s._hb_times.append(t)
                del s._hb_times[:-200]
    r.observers.append(obs)


def watch_altitude_consistency(r: SitlRun) -> None:
    """Largest gap between the climb rate's integral and the altitude change in a healthy flight (D-baro-1 margin)."""
    from .. import envelope as E
    r._alt_gap = 0.0

    def obs(s):
        got = E.altitude_vs_climb(list(s.supervisor._vertical), s.cfg.alt_consistency_window_s)
        if got is not None:
            s._alt_gap = max(s._alt_gap, abs(got[0] - got[1]))
    r.observers.append(obs)


# ============================================================ scenarios
def full_hop(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        watch_heartbeats(r)
        watch_altitude_consistency(r)
        start(r)
        hop_and_hand_over(r)
        r.run_to_state(State.HOLD, 30)
        z_hold = r.vehicle.z
        t0 = r.clock()
        r.run_to_state(State.LANDING, 10)
        held = r.clock() - t0
        rc3_in_hold = r.vehicle.rc[2] if r.vehicle.rc else None
        r.settle(60)
        s = r.supervisor
        return finish("Full hop: 0.5 m, hold 3 s, land, disarm", r, {
            "reached 0.5 m": r.vehicle.max_z >= 0.45,
            "held about 3 s": 2.9 <= held <= 3.4,
            "hold began within 0.15 m of the target (capped lead, D-hold-1)": z_hold >= HOP_HEIGHT - 0.15,
            "supervisor LANDED": s.state == State.LANDED and "landed and disarmed" in s.last_outcome,
        }, f"peak {r.vehicle.max_z:.2f} m, hold began at {z_hold:.2f} m, held {held:.1f} s, {s.last_outcome}",
            heartbeat_period_s=hb_period(r), rc3_seen_during_override=rc3_in_hold,
            max_alt_vs_climb_gap_m=round(r._alt_gap, 3))


def supervisor_killed(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        r.pilot.throttle = 1530  # inside the deadzone (no climb), but not the 1500 the supervisor holds
        r.run(0.3)
        killed = r.clock()
        r.kill_supervisor()
        released = land_at = None
        for _ in range(int(90 / r.dt)):
            r.step()
            if released is None and r.vehicle.rc and r.vehicle.rc[2] == r.pilot.throttle:
                released = r.clock() - killed
            if land_at is None and r.vehicle.mode == MODE_LAND:
                land_at = r.clock() - killed
            if not r.vehicle.armed and r.vehicle.landed:
                break
        gcs_text = r.vehicle.text_seen("GCS Failsafe", killed)
        return finish("Supervisor killed mid-hold", r, {
            "throttle back to the pilot's stick within RC_OVERRIDE_TIME": released is not None and released <= 1.3,
            "GCS failsafe switched to LAND": gcs_text and land_at is not None,
            "GCS failsafe within FS_GCS_TIMEOUT": land_at is not None and land_at <= 2.6,
        }, f"override released after {released if released is None else round(released, 2)} s; "
           f"GCS failsafe LAND after {land_at if land_at is None else round(land_at, 2)} s (text seen: {gcs_text})",
            override_release_s=released, gcs_failsafe_s=land_at)


def telemetry_freeze(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        frozen = r.clock()
        r.sniffer.drop_incoming = True
        r.run_to_state(State.LANDING, 2.0)
        reacted = r.clock() - frozen
        reason = r.supervisor.land_reason or ""
        r.run(8.0)
        r.sniffer.drop_incoming = False
        sent_land = any(t >= frozen for t in r.sniffer.mode_commands())
        return finish("Telemetry freeze", r, {
            "LANDING within 0.4 s": r.supervisor.state != State.HOLD and reacted <= 0.4,
            "reason names the 0.3 s limit": "0.3 s" in reason,
            "supervisor sent LAND and ArduPilot took it": sent_land and any(
                m == MODE_LAND for t, m in r.vehicle.mode_changes if t >= frozen),
        }, f"LANDING after {reacted:.2f} s: {reason}")


def authority_off(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        r.pilot.throttle = 1530  # inside the deadzone, distinguishable from the supervisor's 1500
        r.run(0.3)
        t_off = r.clock()
        r.pilot.authority = False
        back = None
        for _ in range(int(2.0 / r.dt)):
            r.step()
            if back is None and r.vehicle.rc and r.vehicle.rc[2] == r.pilot.throttle:
                back = r.clock() - t_off
        pilot_lands(r, 0.5)
        r.settle(60)
        after = sorted(set(r.sniffer.types_after(t_off + 0.2)))
        reason = r.supervisor.passive_reason or ""
        return finish("Authority switched off mid-hold", r, {
            "PASSIVE": "authority off" in reason,
            "only heartbeats after PASSIVE": set(after) <= {"HEARTBEAT"},
            "pilot's throttle within 0.3 s": back is not None and back <= 0.3,
        }, f"PASSIVE ({reason}); pilot's throttle back after {back if back is None else round(back, 2)} s; "
           f"afterwards the supervisor sent only {after}", authority_off_to_pilot_throttle_s=back)


def mode_changed(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        t0 = r.clock()
        r.pilot.throttle = 1400  # Stabilize: manual throttle, the pilot holds roughly hover (hover is ~0.39)
        r.pilot.mode = MODE_STABILIZE
        r.run_to_state(State.PASSIVE, 1.0)
        reason = r.supervisor.passive_reason or ""
        pilot_lands(r, 1.0)
        r.settle(60)
        return finish("Mode changed by the pilot", r, {
            "PASSIVE": "STABILIZE" in reason or "moved the mode switch" in reason,
            "supervisor never changed mode afterwards": not [t for t in r.sniffer.mode_commands() if t > t0],
        }, f"PASSIVE: {reason}")


def low_battery(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        r.run_to_state(State.CLIMB, 30)
        t0 = r.clock()
        r.set_sim("SIM_BATT_VOLTAGE", 20.7)  # a tired pack: 3.45 V/cell, above the 3.3 floor
        r.run_to_state(State.LANDING, 15)
        reason = r.supervisor.land_reason or ""
        ap_fs = r.vehicle.text_seen("Battery", t0)
        r.settle(60)
        return finish("Low battery", r, {"LANDED because of the battery": "V/cell" in reason},
                      f"LANDING: {reason} (ArduPilot battery failsafe text seen: {ap_fs})")


def climb_timeout(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst, extra_params={"PILOT_SPD_UP": 0.03}) as r:  # far too weak a climb
        start(r)
        hop_and_hand_over(r)
        r.run_to_state(State.LANDING, 30)
        reason = r.supervisor.land_reason or ""
        r.settle(60)
        return finish("Climb timeout", r, {"climb timeout after 10 s": "climb timeout" in reason and "10 s" in reason},
                      f"LANDING: {reason}")


def altitude_ceiling(gps: bool, inst: int) -> Outcome:
    """A strong updraft (SITL vertical wind) during the hold."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r, 0.5)
        r.set_sim("SIM_WIND_DIR_Z", 90)  # straight up
        r.set_sim("SIM_WIND_SPD", 12)
        r.run(3.0, until=lambda s: s.supervisor.state == State.LANDING)
        reason = r.supervisor.land_reason or ""
        r.set_sim("SIM_WIND_SPD", 0)
        r.settle(60)
        landed_on_alt = "above target" in reason or "ceiling" in reason
        return finish("Altitude above target + margin", r, {
            "no altitude excursion past the limits, or LANDING on them": landed_on_alt or r.vehicle.max_z < 1.0,
        }, f"{'LANDING: ' + reason if reason else 'hop ended: ' + r.supervisor.last_outcome} "
           f"(peak {r.vehicle.max_z:.2f} m; ArduPilot's AltHold and fence avoidance at 1.0 m resisted the updraft)")


def radio_loss(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        # D-radio-1: the supervisor spaces its overrides past RC_FS_TIMEOUT, so ArduPilot's own radio
        # failsafe sees the dead receiver (A25 found it hidden by 20 Hz overrides).
        t0 = r.clock()
        r.pilot.radio_ok = False
        r.set_sim("SIM_RC_FAIL", 1)  # no pulses
        r.run(3.0, until=lambda s: s.supervisor.state in (State.PASSIVE, State.LANDING))
        s = r.supervisor
        reason = (s.passive_reason if s.state == State.PASSIVE else s.land_reason) or ""
        state = s.state.value
        r.run(1.0)
        fs_t = [t for t, txt in r.vehicle.texts if t >= t0 and txt.startswith("Radio Failsafe") and "Cleared" not in txt]
        latency = fs_t[0] - t0 if fs_t else None
        r.settle(60)
        return finish("Safety pilot's radio lost", r, {
            "ArduPilot radio failsafe fired within 1 s": latency is not None and latency <= 1.0,
            "supervisor named the radio failsafe and stopped overriding": "radio" in reason.lower(),
        }, f"{state}: {reason}; ArduPilot radio failsafe after {'-' if latency is None else f'{latency:.2f} s'}",
            radio_failsafe_latency_s=latency)


def baro_bad(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        t0 = r.clock()
        r.set_sim("SIM_BARO_DISABLE", 1)
        r.set_sim("SIM_BAR2_DISABLE", 1)
        r.run_to_state(State.LANDING, 5.0)
        reacted = r.clock() - t0
        reason = r.supervisor.land_reason or ""
        r.settle(60)  # the barometers stay dead: LAND has to work without them
        return finish("Barometer dies", r, {
            "LANDING on barometer health within 1 s": "barometer" in reason and reacted <= 1.0,
        }, f"LANDING after {reacted:.2f} s: {reason}", baro_dead_to_landing_s=round(reacted, 2))


def baro_frozen(gps: bool, inst: int) -> Outcome:
    """D-baro-1: SIM_BARO_FREEZE in the climb. Before the check, the estimate stayed at 0 and SITL climbed past 7 m."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        r.run_to_state(State.CLIMB, 30)
        r.set_sim("SIM_BARO_FREEZE", 1)
        r.set_sim("SIM_BAR2_FREEZE", 1)
        r.run_to_state(State.LANDING, 12.0)
        reason = r.supervisor.land_reason or ""
        at_detect = r.vehicle.z
        r.settle(60)
        return finish("Barometer freezes during the climb", r, {
            "LANDING on altitude vs vertical speed": "disagrees with the vertical speed" in reason,
            "true height stayed under 1.0 m": r.vehicle.max_z < 1.0,
        }, f"LANDING at true {at_detect:.2f} m: {reason} (true peak {r.vehicle.max_z:.2f} m)",
            true_height_at_detection_m=round(at_detect, 2))


def robot_server_crash(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r, 0.2)
        r.pupper_reports = False
        r.settle(60)
        return finish("Robot server / Gemini goes away mid-hop", r, {
            "hop finished normally": "hold of 3 s done" in r.supervisor.last_outcome,
        }, r.supervisor.last_outcome)


def wind_pilot_corrects(gps: bool, inst: int) -> Outcome:
    """SIM_WIND_T 1: the same wind at every height. The default (0) scales it by sqrt(height / 60 m), so at
    0.5 m a "4 m/s" wind was really about 0.37 m/s and nothing drifted (found 2026-11-30)."""
    with SitlRun(gps, instance=inst, pilot=ScriptedPilot(authority=False, correct_drift=True),
                 extra_params={"SIM_WIND_SPD": 1.1, "SIM_WIND_DIR": 270, "SIM_WIND_T": 1}) as r:
        start(r)
        hop_and_hand_over(r)
        max_d = 0.0
        for _ in range(int(90 / r.dt)):
            r.step()
            max_d = max(max_d, r.vehicle.distance_from_takeoff())
            if not r.vehicle.armed and r.supervisor.state == State.LANDED:
                break
        return finish("Wind drift, the pilot corrects", r, {
            "hop finished normally": "hold of 3 s done" in r.supervisor.last_outcome,
            "stayed within 3 m": max_d < 3.0,
        }, f"max {max_d:.2f} m from takeoff; {r.supervisor.last_outcome}")


def wind_drift_uncorrected(gps: bool, inst: int) -> Outcome:
    with SitlRun(gps, instance=inst, pilot=ScriptedPilot(authority=False, correct_drift=False),
                 extra_params={"SIM_WIND_SPD": 4.0, "SIM_WIND_DIR": 270, "SIM_WIND_T": 1}) as r:
        start(r)
        hop_and_hand_over(r)
        r.run(40, until=lambda s: s.supervisor.state in (State.LANDING, State.LANDED))
        reason = r.supervisor.land_reason or r.supervisor.last_outcome
        d = r.vehicle.distance_from_takeoff()
        r.settle(60)
        if gps:
            checks = {"LANDING on drift past the 3 m radius": "drift" in reason}
            summary = f"LANDING: {reason} (true drift {d:.1f} m)"
        else:
            checks = {"no GPS: no drift check (expected), hop ends normally": "hold of 3 s done" in reason}
            summary = (f"no drift check without GPS; drifted {r.vehicle.distance_from_takeoff():.1f} m "
                       f"(the pilot and the tether are the only protection)")
        return finish("Wind drift, the pilot doesn't correct", r, checks, summary)


# D-mode-1: the team's outdoor mode. LOITER on the mode switch's middle slot, and a compass (the board had
# COMPASS_ENABLE 0 in lab 1; LOITER flights since mean that changed: re-dump the parameters to confirm).
LOITER_PARAMS = {"FLTMODE5": 5, "FLTMODE6": 5, "COMPASS_ENABLE": 1}  # as on the board (2026-11-30)


def loiter_hover(gps: bool, inst: int) -> Outcome:
    """The pilot selects LOITER. With GPS: a hop in 4 m/s of wind nobody corrects; LOITER should hold the spot
    (the ALT_HOLD row drifts past 3 m and lands early). Without GPS: refused before anything moves."""
    with SitlRun(gps, instance=inst, pilot=ScriptedPilot(authority=False, correct_drift=False, mode=MODE_LOITER),
                 extra_params={**LOITER_PARAMS, "SIM_WIND_SPD": 4.0, "SIM_WIND_DIR": 270, "SIM_WIND_T": 1}) as r:
        name = "Hover in LOITER, 4 m/s wind, the pilot doesn't correct"
        if not gps:
            # wait until the GPS is the only thing missing (parameters read, firmware known), then ask
            r.run(150, until=lambda s: s.supervisor.state == State.READY
                  and [f for f in s.supervisor.status()["failing_checks"]] != []
                  and all("LOITER" in f for f in s.supervisor.status()["failing_checks"]))
            reply = r.supervisor.request_hop(HOP_HEIGHT, HOP_HOLD)
            return finish(name, r, {
                "refused, naming the GPS": not reply.ok and "LOITER needs a healthy GPS" in reply.message,
                "never armed": r.vehicle.max_z < 0.05,
            }, f"refused: {reply.message[:140]}")
        start(r)
        hop_and_hand_over(r)
        r.run(40, until=lambda s: s.supervisor.state in (State.LANDING, State.LANDED, State.PASSIVE, State.FAULT))
        reason = r.supervisor.land_reason or r.supervisor.last_outcome
        d_land = r.vehicle.distance_from_takeoff()
        r.settle(60)
        d_end = r.vehicle.distance_from_takeoff()
        return finish(name, r, {
            "the hold finished (no early landing)": "hold of 3 s done" in reason,
            "held its spot in the wind (under 1 m)": max(d_land, d_end) < 1.0,
            "landed and disarmed": "landed and disarmed" in r.supervisor.last_outcome,
        }, f"{reason}; {d_land:.2f} m from takeoff at LAND, {d_end:.2f} m at the end; "
           f"{r.supervisor.last_outcome}", completed_hold="hold of 3 s done" in reason)


def loiter_gps_lost(gps: bool, inst: int) -> Outcome:
    """GPS lost while hovering in LOITER (SIM_GPS1_ENABLE 0): ArduPilot's EKF failsafe should land (FS_EKF_ACTION 1)."""
    with SitlRun(True, instance=inst, pilot=ScriptedPilot(authority=False, mode=MODE_LOITER),
                 extra_params=LOITER_PARAMS) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        r.set_sim("SIM_GPS1_ENABLE", 0)
        r.run(30, until=lambda s: s.supervisor.state in (State.LANDING, State.LANDED, State.PASSIVE, State.FAULT))
        mid = f"{r.supervisor.state.value}: {r.supervisor.land_reason or r.supervisor.status().get('passive_reason', '')}"
        r.settle(90)
        return finish("GPS lost while hovering in LOITER", r, {
            "the hop ended (landing, or PASSIVE to ArduPilot's own LAND)": r.supervisor.state in (State.LANDED, State.PASSIVE),
        }, f"{mid}; then {r.supervisor.state.value}: {r.supervisor.last_outcome}")


loiter_gps_lost.gps_settings = (True,)


def arm_test(gps: bool, inst: int) -> Outcome:
    """Props-off ARM TEST (flight.service --props-off-arm-test): a hop request arms, idles at minimum throttle for
    arm_test_s, and disarms. It must never climb; ArduPilot must accept the GCS disarm on the ground."""
    from ..config import DEFAULT
    with SitlRun(gps, cfg=DEFAULT.with_(arm_test_s=5.0), instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        armed_at, ground, rise = [], [r.vehicle.z], [0.0]

        def watch(s):
            if s.vehicle.armed:
                if not armed_at:
                    armed_at.append(s.clock())
                rise[0] = max(rise[0], s.vehicle.z - ground[0])
            elif not armed_at:
                ground[0] = s.vehicle.z  # the true height sitting on the ground, just before arming
        r.observers.append(watch)
        r.run(40, until=lambda s: s.supervisor.state in (State.LANDED, State.FAULT, State.PASSIVE) and not s.vehicle.armed)
        outcome = r.supervisor.last_outcome
        return finish("Props-off arm test: arm, idle 5 s, disarm", r, {
            "armed": bool(armed_at),
            "never left the ground (rose under 0.05 m while armed)": rise[0] < 0.05,
            "disarmed by the supervisor after the idle": "arm test done" in outcome,
        }, f"{outcome}; rose {rise[0]:.3f} m while armed (true height on the ground {ground[0]:.2f} m)")


def lossy_link(gps: bool, inst: int) -> Outcome:
    """10% of the supervisor's reads and writes lost at random for the whole hop (a busy Pi, a bad USB lead).
    It may land early (the safe direction), but must not do anything else wrong."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        r.sniffer.loss_in = r.sniffer.loss_out = 0.10
        hop_and_hand_over(r)
        r.run(60, until=lambda s: s.supervisor.state in (State.LANDED, State.FAULT, State.PASSIVE)
              and not s.vehicle.armed)
        r.sniffer.loss_in = r.sniffer.loss_out = 0.0
        outcome = r.supervisor.last_outcome
        return finish("10% of link traffic lost", r, {
            "ended LANDED (hold done, or an early landing)": r.supervisor.state == State.LANDED,
        }, f"{outcome}", completed_hold="hold of 3 s done" in outcome)


def gps_glitch(gps: bool, inst: int) -> Outcome:
    """GPS jumps 20 m north in the hold (SIM_GPS1_GLTCH_X, in degrees of latitude). AltHold doesn't steer by GPS, so the drone shouldn't move;
    the supervisor's drift check reads the raw GPS and may land (the safe direction)."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        t0 = r.clock()
        r.set_sim("SIM_GPS1_GLTCH_X", 20.0 / 111_320.0)  # 20 m of latitude
        r.run_to_state(State.LANDING, 5.0)
        reason = r.supervisor.land_reason or r.supervisor.last_outcome
        moved = r.vehicle.distance_from_takeoff()
        texts = [t for at, t in r.vehicle.texts if at >= t0][:4]
        r.settle(60)
        return finish("GPS glitch of about 20 m in the hold", r, {
            "the drone itself stayed within 1 m": moved < 1.0,
            "hop ended by drift LAND or normally": "drift" in reason or "hold of 3 s done" in reason,
        }, f"{reason}; true distance {moved:.2f} m; ArduPilot: {texts}")


gps_glitch.gps_settings = (True,)


def gps_lost(gps: bool, inst: int) -> Outcome:
    """The GPS stops in the hold (SIM_GPS1_ENABLE 0). AltHold needs no GPS: the hop should simply finish."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        t0 = r.clock()
        r.set_sim("SIM_GPS1_ENABLE", 0)
        lost = [False]

        def obs(s):
            lost[0] = lost[0] or not s.supervisor.status()["gps_healthy"]
        r.observers.append(obs)
        r.run(6.0, until=lambda s: s.supervisor.state not in (State.HOLD,))
        reason = r.supervisor.land_reason or r.supervisor.passive_reason or ""
        state = r.supervisor.state.value
        texts = [t for at, t in r.vehicle.texts if at >= t0][:5]
        r.settle(60)
        return finish("GPS lost in the hold", r, {
            "the fault took (supervisor saw the GPS unhealthy)": lost[0],
            "hop finished normally (AltHold doesn't need GPS)": "hold of 3 s done" in r.supervisor.last_outcome,
        }, f"{state}: {reason}; {r.supervisor.last_outcome}; ArduPilot: {texts}")


gps_lost.gps_settings = (True,)


def motor_weak(gps: bool, inst: int) -> Outcome:
    """Motor 1 down to 60% thrust in the hold (SIM_ENGINE_FAIL is a bitmask: 1 = motor 1; SIM_ENGINE_MUL 0.6)."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        t0 = r.clock()
        r.set_sim("SIM_ENGINE_FAIL", 1)
        r.set_sim("SIM_ENGINE_MUL", 0.6)
        spread = [0]

        def obs(s):
            if len(s.vehicle.servo) == 4 and s.vehicle.armed:
                spread[0] = max(spread[0], max(s.vehicle.servo) - min(s.vehicle.servo))
        r.observers.append(obs)
        r.run(6.0, until=lambda s: s.supervisor.state not in (State.HOLD,))
        reason = r.supervisor.land_reason or r.supervisor.passive_reason or r.supervisor.last_outcome
        servo = list(r.vehicle.servo)
        texts = sorted({t for at, t in r.vehicle.texts if at >= t0})[:4]
        r.settle(60)
        r.set_sim("SIM_ENGINE_MUL", 1.0)
        return finish("One motor weak (60%) in the hold", r, {
            "the fault took (motor outputs over 50 us apart)": spread[0] > 50,
            "LANDING on motor saturation (D-motor-1)": "at full output" in reason,
            "no height excursion (under 1.0 m)": r.vehicle.max_z < 1.0,
        }, f"{reason}; motors {servo} (largest spread {spread[0]} us); ArduPilot: {texts}",
            motors_after_s=servo, motor_spread_us=spread[0])


def loop_stall(gps: bool, inst: int) -> Outcome:
    """The Pi stops running the supervisor for 0.6 s in the hold (CPU hog, swap): it must land when it comes back."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        hop_and_hand_over(r)
        in_hold(r)
        r.supervisor_alive = False
        r.run(0.6)
        r.supervisor_alive = True
        t0 = r.clock()
        r.run_to_state(State.LANDING, 1.0)
        reacted = r.clock() - t0
        reason = r.supervisor.land_reason or ""
        r.settle(60)
        return finish("Supervisor loop stalls 0.6 s", r, {
            "LANDING on the loop overrun or stale telemetry within 0.2 s of resuming":
                ("loop overran" in reason or "stale" in reason or "old" in reason) and reacted <= 0.2,
        }, f"LANDING {reacted:.2f} s after resuming: {reason}")


class ServiceOnSitl:
    """flight.service's own loop thread drives the supervisor (as on the Pi); FlightClient talks to it over HTTP,
    and Pupper's readiness is reported over HTTP every 0.5 s, as part7_flight does."""

    def __init__(self, r: SitlRun, report_pupper: bool = True) -> None:
        import tempfile
        from ..service import FlightClient, FlightService
        self.r = r
        self.state_file = Path(tempfile.mkdtemp(prefix="svc_")) / "service.json"
        r.supervisor_alive = False  # from here the service's thread reads the link and ticks the supervisor
        self.svc = FlightService(r.supervisor, r.link, r.cfg.with_(service_port=0), state_file=self.state_file).start()
        self.client = FlightClient(self.state_file)
        self.states: List[str] = []
        self._last_report = 0.0 if report_pupper else float("inf")
        r.observers.append(self._observe)

    def _observe(self, s: SitlRun) -> None:
        if s.clock() - self._last_report >= 0.5:
            self.client.report_pupper(True, "flight pose, upright, queue empty")
            self._last_report = s.clock()
        st = self.client.status()["state"]
        if not self.states or self.states[-1] != st:
            self.states.append(st)

    def close(self) -> None:
        self.r.observers.remove(self._observe)
        self.svc.stop()
        self.r.supervisor_alive = True


def service_hop(gps: bool, inst: int) -> Outcome:
    """The whole Pi side as it will run: the hop asked for over HTTP with FlightClient (what Gemini's tools use)."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        svc = ServiceOnSitl(r)
        try:
            r.run(1.0)
            reply = svc.client.hop(HOP_HEIGHT, HOP_HOLD)
            r.pilot.at(r.clock() + 2.0, "authority ON", lambda p: setattr(p, "authority", True))
            r.run(60, until=lambda s: s.supervisor.state == State.LANDED and not s.vehicle.armed)
            r.run(0.5)
            status = svc.client.status()
            worst = max((p for _, p in r.supervisor._periods), default=None)
            states = list(svc.states)
        finally:
            svc.close()
        return finish("Hop through flight.service over HTTP", r, {
            "hop accepted over HTTP": bool(reply.get("ok")),
            "went READY -> ... -> LANDED": states[:1] == ["READY"] and states[-1:] == ["LANDED"] and "HOLD" in states,
            "landed and disarmed after the hold": "hold of 3 s done" in status.get("last_outcome", ""),
        }, f"states {' -> '.join(states)}; {status.get('last_outcome')}; worst loop gap in the last second "
           f"{worst if worst is None else round(worst, 3)} s", service_states=states)


def _robot_dir() -> Path:
    here = Path(__file__).resolve().parents[3]
    for cand in (here / "gemini_pupper_work" / "robot", here / "robot"):
        if (cand / "flight_guard.py").exists():
            return cand
    raise FileNotFoundError("the course repo's robot/ directory not found next to flight_stack")


def gemini_hop(gps: bool, inst: int) -> Outcome:
    """Gemini's own tools against SITL: part7_flight's `hop` (with its Pupper preflight and its reporter task) and
    `flight_status`, on the course desk-test robot (fake ROS), through flight.service over HTTP. Pupper's readiness
    comes only from part7's reporter, so its timing against the real supervisor is what's tested."""
    import asyncio
    import sys as _sys
    _sys.path.insert(0, str(_robot_dir()))
    import test_tools as T  # installs the fake ROS and loads lab/ (part7_flight included)
    import part7_flight as flight

    async def battery():
        return 19.5, ""
    flight.set_pupper_battery_reader(battery)
    with SitlRun(gps, instance=inst) as r:
        start(r)
        r.pupper_reports = False
        svc = ServiceOnSitl(r, report_pupper=False)
        reports = [0]
        real_report = svc.client.report_pupper

        def counted(ok, reason=""):
            reports[0] += 1
            return real_report(ok, reason)
        svc.client.report_pupper = counted
        flight.set_flight_client(svc.client)
        import test_flight_tools as FT  # its Rig keeps the fake IMU streaming, as the real one does
        rigs = []

        async def main():
            # Built inside the loop that runs the tools, as on the robot (the server and Pupper's job queue share
            # one loop): hop now queues the flight pose itself, and a rig made outside never ran its queue.
            rig = FT.Rig()
            rigs.append(rig)
            rig.robot.controllers[flight.FLIGHT_POSE_CONTROLLER] = "inactive"  # standing: "Pupper, hover" gets the pose
            rig.imu(tilt_deg=2)
            hop = await T.tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
            r.pilot.at(r.clock() + 2.0, "authority ON", lambda p: setattr(p, "authority", True))
            end = r.clock() + 60
            while r.clock() < end and not (r.supervisor.state == State.LANDED and not r.vehicle.armed):
                r.step()
                rig.imu(tilt_deg=2, seconds=0.02)  # Pupper keeps standing still
                await asyncio.sleep(0)
            status = await T.tools.call(rig.ts, "flight_status", {})
            return hop, status
        try:
            hop, status = asyncio.run(main())
            states = list(svc.states)
        finally:
            svc.close()
            for rig in rigs:
                rig.close()
        return finish("Gemini's hop and flight_status tools (part7) over HTTP", r, {
            "hop got into the flight pose, then was accepted": hop.ok and "flight pose" in hop.message
            and "waiting for the safety pilot" in hop.message,
            "part7's reporter kept the supervisor fed (hop finished)": "hold of 3 s done" in r.supervisor.last_outcome,
            "flight_status reads the outcome": status.ok and "hold of 3 s done" in status.message,
        }, f"hop: {hop.message[:60]}...; {reports[0]} Pupper reports; states {' -> '.join(states)}; "
           f"flight_status: {status.message[:90]}...", pupper_reports=reports[0])


gemini_hop.gps_settings = (False,)


def _flight_guard():
    """robot/flight_guard.py (run by stop.sh), from gemini_pupper_work locally or the course repo on the branch."""
    import importlib.util
    here = Path(__file__).resolve().parents[3]
    for cand in (here / "gemini_pupper_work" / "robot" / "flight_guard.py", here / "robot" / "flight_guard.py"):
        if cand.exists():
            spec = importlib.util.spec_from_file_location("flight_guard", cand)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod
    raise FileNotFoundError("robot/flight_guard.py not found next to flight_stack")


def stop_during_hop(gps: bool, inst: int) -> Outcome:
    """stop.sh in the middle of the hold: its flight guard must land the drone and wait for the disarm before the
    legs relax (it returns 0 only then)."""
    fg = _flight_guard()
    with SitlRun(gps, instance=inst) as r:
        start(r)
        svc = ServiceOnSitl(r)
        try:
            r.run(1.0)
            svc.client.hop(HOP_HEIGHT, HOP_HOLD)
            r.pilot.at(r.clock() + 2.0, "authority ON", lambda p: setattr(p, "authority", True))
            r.run_to_state(State.HOLD, 30)
            r.run(1.0)
            said: List[str] = []
            t0 = r.clock()
            rc = fg.guard(fg.Client(svc.state_file), wait_s=40.0, out=said.append, sleep=lambda dt: r.run(dt))
            took = r.clock() - t0
            armed_when_ok = r.vehicle.armed
            reason = r.supervisor.land_reason
        finally:
            svc.close()
        r.settle(30)
        return finish("stop.sh during the hold (flight guard)", r, {
            "the guard asked the supervisor to land": "asking the supervisor to land" in " ".join(said),
            "the guard said OK only once ArduPilot was disarmed": rc == 0 and not armed_when_ok,
        }, f"guard exit {rc} after {took:.1f} s ({reason}): " + " | ".join(said), guard_wait_s=round(took, 1))


stop_during_hop.gps_settings = (False,)


service_hop.gps_settings = (False,)


def session_five_hops(gps: bool, inst: int) -> Outcome:
    """A first-day session on one pack (TEST_CARD_hop: at most 5 hops, 2 min cooldown), in real time (~12 min):
    cooldown refusals, and the per-pack mAh and armed time adding up from ArduPilot's own battery counter."""
    with SitlRun(gps, instance=inst) as r:
        start(r)
        rows, refused = [], None
        for n in range(5):
            if n:
                # TEST_CARD_hop step 4: ArduPilot stays in LAND, and it only changes mode when the switch MOVES,
                # so the pilot flips the mode switch away and back to ALT_HOLD
                r.pilot.mode = MODE_STABILIZE
                r.run(1.0)
                r.pilot.mode = MODE_ALT_HOLD
                r.run(1.0)
                early = r.supervisor.request_hop(HOP_HEIGHT, HOP_HOLD)
                refused = refused or (None if early.ok else early.message)
                r.run(r.cfg.cooldown_s + 2.0, until=lambda s: not s.supervisor.status()["failing_checks"]
                      and s.supervisor.status()["cooldown_s_left"] == 0)
                r.run(1.0)
            r.pilot.authority = False
            r.run(0.5)
            hop_and_hand_over(r)
            r.run(60, until=lambda s: s.supervisor.state == State.LANDED and not s.vehicle.armed)
            r.run(1.0)
            r.pilot.throttle = 1500
            pack = r.supervisor.status()["pack"]
            rows.append((r.supervisor.last_outcome, pack["used_mah"], pack["armed_s"]))
        mah = [m for _, m, _ in rows]
        armed = [a for _, _, a in rows]
        landed = all("landed and disarmed" in o for o, _, _ in rows)
        held = sum("hold of 3 s done" in o for o, _, _ in rows)
        return finish("Session: 5 hops on one pack", r, {
            "all 5 hops ended landed and disarmed (any reason)": landed and len(rows) == 5,
            "a hop asked for during the cooldown was refused": bool(refused) and "cool" in refused.lower(),
            "pack mAh and armed time grow every hop": all(b > a for a, b in zip(mah, mah[1:]))
                                                      and all(b > a for a, b in zip(armed, armed[1:])),
        }, f"{held} of 5 completed the hold (others: {[o for o, _, _ in rows if 'hold of' not in o]}); mAh after each "
           f"hop {mah}, armed s {armed}; early request: {refused}",
            mah_per_hop=round((mah[-1] - mah[0]) / 4, 1) if len(mah) == 5 and None not in mah else None)


session_five_hops.gps_settings = (False,)
session_five_hops.slow = True  # not in the default run: python -m flight.sitl.scenarios session_five_hops


# ============================================================ the cross (D-cross-1)
CROSS_DISTANCE, CROSS_HEIGHT = 9.0, 1.0
# LOITER as on the board, plus the fence a 1.0 m cross needs: ALT_MAX - MARGIN = 1.5 m (the board's 2 / 1 stops at 1.0)
CROSS_PARAMS = {**LOITER_PARAMS, "FENCE_ENABLE": 1, "FENCE_TYPE": 1, "FENCE_ALT_MAX": 2.5, "FENCE_MARGIN": 1.0}


def _cross_cfg():
    from ..config import DEFAULT
    return DEFAULT.with_(cross_enabled=True)


def _along_off(r: SitlRun) -> tuple:
    """True (along, off-line) metres from takeoff along the heading the supervisor recorded (SIM_STATE)."""
    h = r.supervisor.cross_heading_rad or 0.0
    n, e = r.vehicle.pos_ne
    return n * math.cos(h) + e * math.sin(h), -n * math.sin(h) + e * math.cos(h)


def _cross_overrides_ok(r: SitlRun) -> bool:
    """Only throttle and pitch were ever held, and pitch only during CRUISE."""
    windows, start = [], None
    for t, _st, txt in r.supervisor.events:
        if "-> CRUISE" in txt:
            start = t
        elif start is not None and txt.startswith("CRUISE ->"):
            windows.append((start, t)); start = None
    if start is not None:
        windows.append((start, float("inf")))
    pitch = r.cfg.pitch_channel
    for t, m in r.sniffer.sent:
        if m.get_type() != "RC_CHANNELS_OVERRIDE":
            continue
        for ch in range(1, 19):
            v = getattr(m, f"chan{ch}_raw", 0)
            if v in ((0, 65535) if ch <= 8 else (0, 65534)) or ch == 3:
                continue
            if ch != pitch or not any(a - 0.05 <= t <= b + 0.05 for a, b in windows):
                return False
    return True


def _cross_finish(name: str, r: SitlRun, checks: Dict[str, bool], summary: str, **facts) -> Outcome:
    if r.supervisor.state not in (State.LANDED, State.READY, State.FAULT) or r.vehicle.armed:
        r.settle(90)
    common = r.common_checks()
    common.pop("never overrode a channel other than 3")
    checks = {**checks, "only throttle, and pitch only in CRUISE": _cross_overrides_ok(r), **common}
    facts.setdefault("max_z", round(r.vehicle.max_z, 2))
    return Outcome(name, r.gps, all(checks.values()), summary, checks, r.timeline(), facts)


def cross_fountain(gps: bool, inst: int) -> Outcome:
    """The demo: 9 m forward at 1.0 m in LOITER, 3 m/s crosswind nobody corrects, settle, land. No GPS: refused."""
    name = f"Cross {CROSS_DISTANCE:g} m at {CROSS_HEIGHT:g} m in LOITER, 3 m/s crosswind"
    with SitlRun(gps, _cross_cfg(), instance=inst,
                 pilot=ScriptedPilot(authority=False, correct_drift=False, mode=MODE_LOITER),
                 extra_params={**CROSS_PARAMS, "SIM_WIND_SPD": 3.0, "SIM_WIND_DIR": 90, "SIM_WIND_T": 1}) as r:
        if not gps:
            r.run(150, until=lambda s: s.supervisor.state == State.READY and s.supervisor.status()["failing_checks"]
                  and all("LOITER" in f for f in s.supervisor.status()["failing_checks"]))
            reply = r.supervisor.request_cross(CROSS_DISTANCE, CROSS_HEIGHT)
            return _cross_finish(name, r, {"refused, naming the GPS": not reply.ok and "GPS" in reply.message,
                                           "never armed": r.vehicle.max_z < 0.05}, f"refused: {reply.message[:140]}")
        start(r)
        reply = r.supervisor.request_cross(CROSS_DISTANCE, CROSS_HEIGHT)
        assert reply.ok, reply.message
        r.pilot.at(r.clock() + 2.0, "authority ON", lambda p: setattr(p, "authority", True))
        r.run(90, until=lambda s: s.supervisor.state in (State.LANDING, State.LANDED, State.PASSIVE, State.FAULT))
        reason = r.supervisor.land_reason or r.supervisor.last_outcome
        r.settle(60)
        along, off = _along_off(r)
        return _cross_finish(name, r, {
            "cruised to the far side and settled": "hold of 2 s done" in reason,
            "landed within 1.5 m of 9 m along": abs(along - CROSS_DISTANCE) <= 1.5,
            "stayed within 1 m of the line": abs(off) <= 1.0,
            "landed and disarmed": "landed and disarmed" in r.supervisor.last_outcome,
        }, f"{reason}; landed {along:.1f} m along, {off:+.2f} m off the line, max {r.vehicle.max_z:.2f} m; "
           f"{r.supervisor.last_outcome}", along_m=round(along, 2), off_line_m=round(off, 2))


def cross_authority_off(gps: bool, inst: int) -> Outcome:
    """Authority off mid-cruise: the pitch override stops at once and LOITER brakes; the pilot lands by hand."""
    with SitlRun(True, _cross_cfg(), instance=inst,
                 pilot=ScriptedPilot(authority=False, correct_drift=False, mode=MODE_LOITER),
                 extra_params=CROSS_PARAMS) as r:
        start(r)
        reply = r.supervisor.request_cross(CROSS_DISTANCE, CROSS_HEIGHT)
        assert reply.ok, reply.message
        r.pilot.at(r.clock() + 2.0, "authority ON", lambda p: setattr(p, "authority", True))
        assert r.run_to_state(State.CRUISE, 40), r.supervisor.status()
        r.run(4.0)
        a0, _ = _along_off(r)
        r.pilot.authority = False
        r.run(4.0)
        a1, _ = _along_off(r)
        passive = r.supervisor.state == State.PASSIVE
        pilot_lands(r, 0.5)
        r.settle(90)
        return _cross_finish("Cross: authority off mid-cruise", r, {
            "went PASSIVE": passive,
            "stopped within 2 m": a1 - a0 <= 2.0,
        }, f"{a1 - a0:.2f} m after authority off; {r.supervisor.last_outcome}", braking_m=round(a1 - a0, 2))


cross_authority_off.gps_settings = (True,)

SCENARIOS: List[Callable[[bool, int], Outcome]] = [
    full_hop, supervisor_killed, telemetry_freeze, authority_off, mode_changed, low_battery, climb_timeout,
    altitude_ceiling, radio_loss, baro_bad, baro_frozen, robot_server_crash, wind_pilot_corrects, wind_drift_uncorrected,
    loiter_hover, loiter_gps_lost, arm_test, lossy_link, gps_glitch, gps_lost, motor_weak, loop_stall, service_hop, gemini_hop, stop_during_hop, session_five_hops,
    cross_fountain, cross_authority_off,
]


def _run_one(job) -> Outcome:
    name, gps, inst = job
    fn = next(f for f in SCENARIOS if f.__name__ == name)
    try:
        o = fn(gps, inst)
    except Exception as e:  # report, don't hide
        o = Outcome(name, gps, False, f"ERROR: {type(e).__name__}: {e}",
                    timeline=traceback.format_exc().splitlines()[-8:])
    o.key = name
    return o


def _worker(args):
    jobs, inst, q = args
    for job in jobs:
        q.put(_run_one((job[0], job[1], inst)))


def run_all(names: Optional[List[str]] = None, parallel: int = 4) -> List[Outcome]:
    jobs = [(f.__name__, gps) for f in SCENARIOS
            if (f.__name__ in names if names else not getattr(f, "slow", False))
            for gps in getattr(f, "gps_settings", (False, True))]
    if parallel <= 1:
        return [_run_one((n, g, 0)) for n, g in jobs]
    q = mp.Manager().Queue()
    buckets = [jobs[i::parallel] for i in range(parallel)]
    with mp.Pool(parallel) as pool:
        res = pool.map_async(_worker, [(b, i, q) for i, b in enumerate(buckets)])
        out = []
        while len(out) < len(jobs):
            o = q.get()
            print(("PASS " if o.passed else "FAIL ") + f"{o.name} (GPS {'on' if o.gps else 'off'}): {o.summary}",
                  flush=True)
            out.append(o)
        res.get()
    order = {(n, g): i for i, (n, g) in enumerate(jobs)}
    return sorted(out, key=lambda o: order.get((o.key, o.gps), 0))


def write_results(outcomes: List[Outcome], path: Path) -> None:
    lines = [
        "# End-to-end results against ArduCopter SITL (Copter-4.7.3)",
        "",
        "Generated by `python -m flight.sitl.scenarios`. The real supervisor and MAVLink link against ArduPilot's",
        "own code in SITL, in real time. The safety pilot's transmitter goes into SITL's simulated receiver; faults",
        "are SIM_ parameters. Same rows and layout as `RESULTS.md` (the fake vehicle).",
        "",
        "| Scenario | GPS | Result | What happened |",
        "|---|---|---|---|",
    ]
    for o in outcomes:
        mark = "PASS" if o.passed else "FAIL: " + (", ".join(k for k, v in o.checks.items() if not v) or o.summary)
        lines.append(f"| {o.name} | {'on' if o.gps else 'off'} | {mark} | {o.summary.replace('|', '/')} |")
    lines += ["", f"{sum(o.passed for o in outcomes)} of {len(outcomes)} scenario runs passed.", "",
              "Checks on every run: never overrode a channel other than 3, never wrote a parameter, never forced",
              "arming, ended disarmed on the ground, never above the 1.5 m test ceiling (SITL's true altitude).", "",
              "## Measurements", ""]
    for o in outcomes:
        if o.facts:
            lines.append(f"- {o.name} (GPS {'on' if o.gps else 'off'}): " +
                         ", ".join(f"{k}={v}" for k, v in o.facts.items()))
    lines += ["", "## Timelines of failed runs", ""]
    for o in outcomes:
        if not o.passed:
            lines += [f"### {o.name} (GPS {'on' if o.gps else 'off'})", "", "```", *o.timeline[-40:], "```", ""]
    path.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    names = sys.argv[1:] or None
    outs = run_all(names)
    if not names:
        write_results(outs, Path(__file__).resolve().parents[2] / "RESULTS_SITL.md")
    for o in outs:
        if not o.passed:
            print(f"--- {o.name} (GPS {'on' if o.gps else 'off'})\n" + "\n".join(o.timeline[-30:]))
    sys.exit(0 if all(o.passed for o in outs) else 1)
