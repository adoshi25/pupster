"""Pure check functions for every preflight and in-flight check (DESIGN.md §6).

Each check returns None when it passes, or a short reason that names the limit
and its number ("heartbeat is 1.4 s old (limit 1.0 s)"), the way `check_move`
does in the course code. No check has side effects or reads a clock: the
snapshot carries the time and the ages.

GPS checks only run when the snapshot says a GPS is healthy (3D fix, enough
satellites, good HDOP, fresh). No check ever requires a GPS.
"""

from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple

from .config import MODE_ALT_HOLD, MODE_LOITER, FlightConfig, mode_name
from .telemetry import (EKF_UNINITIALIZED, EKF_ATTITUDE, EKF_POS_VERT_ABS, EKF_VELOCITY_VERT,
                        AltitudeReading, PackState, PupperReport, Telemetry, distance_m)

Reason = Optional[str]

_EKF_NAMES = {EKF_ATTITUDE: "attitude", EKF_VELOCITY_VERT: "vertical velocity", EKF_POS_VERT_ABS: "vertical position"}


# ============================================================ helpers
def _age(name: str, age: Optional[float], limit: float) -> Reason:
    if age is None:
        return f"no {name} received yet (needs one younger than {limit:g} s)"
    if age > limit:
        return f"{name} is {age:.2f} s old (limit {limit:g} s)"
    return None


def switch_position(pwm: Optional[int], cfg: FlightConfig) -> Optional[str]:
    """'high', 'low', 'middle', or None when the channel isn't reported."""
    if pwm is None:
        return None
    if pwm > cfg.switch_high_pwm:
        return "high"
    if pwm < cfg.switch_low_pwm:
        return "low"
    return "middle"


def authority_on(t: Telemetry, cfg: FlightConfig) -> Optional[bool]:
    """Is the pilot's authority switch (RC Override Enable) on? None if unknown."""
    pos = switch_position(t.rc(cfg.authority_channel), cfg)
    return None if pos is None else pos == "high"


def gps_healthy(t: Telemetry, cfg: FlightConfig) -> bool:
    """True only when telemetry reports a usable GPS. Absent or weak GPS is simply False."""
    return (t.gps_fix_type is not None and t.gps_fix_type >= cfg.gps_min_fix_type
            and t.gps_satellites is not None and t.gps_satellites >= cfg.gps_min_satellites
            and t.gps_hdop is not None and t.gps_hdop <= cfg.gps_max_hdop
            and t.gps_age is not None and t.gps_age <= cfg.gps_max_age_s
            and t.gps_lat_deg is not None and t.gps_lon_deg is not None)


def per_cell(volts: float, cfg: FlightConfig) -> float:
    return volts / cfg.battery_cells


# ============================================================ preflight
def check_heartbeat(t: Telemetry, cfg: FlightConfig) -> Reason:
    return _age("heartbeat", t.heartbeat_age, cfg.preflight_heartbeat_max_age_s)


def check_vehicle(t: Telemetry, cfg: FlightConfig) -> Reason:
    if t.vehicle_type != cfg.expected_vehicle_type:
        return f"vehicle type is {t.vehicle_type} (expected {cfg.expected_vehicle_type}, a quadcopter)"
    if t.autopilot != cfg.expected_autopilot:
        return f"autopilot is {t.autopilot} (expected {cfg.expected_autopilot}, ArduPilot)"
    return None


def check_firmware(t: Telemetry, cfg: FlightConfig) -> Reason:
    want = ".".join(str(v) for v in cfg.expected_firmware_prefix)
    if t.firmware is None:
        return f"firmware version unknown (expected ArduCopter {want}.x)"
    if tuple(t.firmware[:2]) != tuple(cfg.expected_firmware_prefix):
        got = ".".join(str(v) for v in t.firmware)
        return f"firmware is {got} (expected ArduCopter {want}.x, the version the golden parameters are for)"
    return None


def check_params(differences: Optional[Sequence[str]]) -> Reason:
    """`differences` comes from flight.params.check: None means not checked yet."""
    if differences is None:
        return "safety parameters not checked against the golden file yet"
    if differences:
        shown = "; ".join(differences[:3]) + (f"; and {len(differences) - 3} more" if len(differences) > 3 else "")
        return f"{len(differences)} safety parameter(s) differ from the golden file: {shown}"
    return None


def check_ekf(t: Telemetry, cfg: FlightConfig, max_age: float) -> Reason:
    stale = _age("EKF status", t.ekf_age, max_age)
    if stale:
        return stale
    flags = t.ekf_flags or 0
    missing = [name for bit, name in _EKF_NAMES.items() if not flags & bit]
    if missing:
        return f"EKF not healthy: no {', '.join(missing)} estimate (needs attitude, vertical velocity, vertical position)"
    if flags & EKF_UNINITIALIZED:
        return "EKF reports it has never been healthy (EKF_UNINITIALIZED set)"
    return None


def check_baro(t: Telemetry, cfg: FlightConfig, ground_altitudes: Sequence[float]) -> Reason:
    """Barometer healthy, and steady on the ground over the last baro_steady_window_s."""
    if t.baro_healthy is None:
        return "barometer health unknown (no SYS_STATUS yet)"
    if not t.baro_healthy:
        return "barometer reports unhealthy"
    if len(ground_altitudes) < 2:
        return f"not enough altitude samples yet to check the barometer is steady (needs {cfg.baro_steady_window_s:g} s)"
    spread = max(ground_altitudes) - min(ground_altitudes)
    if spread > cfg.baro_steady_max_spread_m:
        return (f"barometer not steady on the ground: {spread:.2f} m spread over {cfg.baro_steady_window_s:g} s "
                f"(limit {cfg.baro_steady_max_spread_m:g} m)")
    return None


def check_ground_altitude(t: Telemetry, cfg: FlightConfig) -> Reason:
    if t.altitude is None:
        return "no altitude reading (no source available)"
    if abs(t.altitude.value_m) > cfg.ground_max_abs_alt_m:
        return (f"relative altitude reads {t.altitude.value_m:.2f} m on the ground "
                f"(limit ±{cfg.ground_max_abs_alt_m:g} m); has the takeoff point been reset?")
    return None


def check_battery_rest(t: Telemetry, cfg: FlightConfig) -> Reason:
    stale = _age("battery reading", t.battery_age, cfg.preflight_telemetry_max_age_s)
    if stale:
        return stale
    v = per_cell(t.battery_v or 0.0, cfg)
    if v < cfg.battery_rest_min_v_per_cell:
        return (f"drone battery {v:.2f} V/cell at rest (needs at least {cfg.battery_rest_min_v_per_cell:g} V/cell, "
                f"{cfg.battery_rest_min_v_per_cell * cfg.battery_cells:.1f} V for {cfg.battery_cells}S)")
    return None


def check_rc_link(t: Telemetry, cfg: FlightConfig) -> Reason:
    stale = _age("RC channels", t.rc_age, cfg.rc_link_max_age_s)
    if stale:
        return "RC link in doubt: " + stale
    if t.rc_receiver_healthy is False:
        return "RC receiver reports unhealthy (radio failsafe?)"
    n = sum(1 for v in t.rc_channels if v not in (0, 65535))
    if n < cfg.rc_min_channels:
        return f"only {n} RC channels reported (needs {cfg.rc_min_channels}: 4 sticks, mode, kill, authority)"
    return None


def check_kill_switch(t: Telemetry, cfg: FlightConfig) -> Reason:
    pos = switch_position(t.rc(cfg.kill_channel), cfg)
    run = "low" if cfg.kill_run_is_low else "high"
    if pos is None:
        return f"kill switch (channel {cfg.kill_channel}) not reported"
    if pos != run:
        return f"kill switch (channel {cfg.kill_channel}) is {pos}, not RUN ({run})"
    return None


def check_flight_mode(t: Telemetry, cfg: FlightConfig) -> Reason:
    """The pilot's mode must be one the supervisor flies in (D-mode-1); LOITER only with a healthy GPS."""
    allowed = " or ".join(mode_name(m) for m in cfg.flight_modes)
    if t.mode not in cfg.flight_modes:
        return f"flight mode is {mode_name(t.mode)}; the safety pilot must select {allowed}"
    if t.mode == MODE_LOITER and not gps_healthy(t, cfg):
        return (f"LOITER needs a healthy GPS (3D fix, {cfg.gps_min_satellites}+ satellites, HDOP <= {cfg.gps_max_hdop:g})"
                + ("; indoors, select ALT_HOLD" if MODE_ALT_HOLD in cfg.flight_modes else ""))
    return None


def check_disarmed(t: Telemetry, cfg: FlightConfig) -> Reason:
    if t.armed is None:
        return "armed state unknown"
    if t.armed:
        return "the drone is already armed (someone else armed it)"
    return None


def check_pupper(report: Optional[PupperReport], now: float, cfg: FlightConfig) -> Reason:
    if not cfg.require_pupper_report:
        return None
    if report is None:
        return "no readiness report from Pupper yet (flight pose, upright, queue empty, ears off)"
    age = now - report.at
    if age > cfg.pupper_report_max_age_s:
        return f"Pupper's readiness report is {age:.1f} s old (limit {cfg.pupper_report_max_age_s:g} s)"
    if not report.ok:
        return f"Pupper not ready: {report.reason}"
    return None


def check_loop_timing(worst_period_s: Optional[float], cfg: FlightConfig) -> Reason:
    if worst_period_s is None:
        return "supervisor loop timing not measured yet"
    if worst_period_s > cfg.max_loop_period_s:
        return f"supervisor loop overran: {worst_period_s:.3f} s between ticks (limit {cfg.max_loop_period_s:g} s)"
    return None


def check_link_alive(t: Telemetry, cfg: FlightConfig) -> Reason:
    """Is the link alive? Judged from the fast ATTITUDE stream, not the 1 Hz heartbeat (D-link-1)."""
    r = _age("attitude (link liveness)", t.attitude_age, cfg.link_alive_max_age_s)
    return None if r is None else "link dead: " + r


def mode_switch_position(pwm: Optional[int]) -> Optional[int]:
    """ArduPilot's flight-mode switch position 1-6 from the mode channel PWM (FLTMODE1..6 bands)."""
    if pwm is None or pwm <= 0:
        return None
    for pos, top in enumerate((1230, 1360, 1490, 1620, 1749), start=1):
        if pwm <= top:
            return pos
    return 6


def check_telemetry_fresh(t: Telemetry, max_age: float, heartbeat_max_age: Optional[float] = None) -> Reason:
    """Every stream the hop needs is younger than max_age (the heartbeat: heartbeat_max_age)."""
    r = _age("heartbeat", t.heartbeat_age, max_age if heartbeat_max_age is None else heartbeat_max_age)
    if r:
        return "telemetry stale: " + r
    for name, age in (("attitude", t.attitude_age),
                      ("altitude", None if t.altitude is None else t.altitude.age_s),
                      ("battery", t.battery_age), ("RC channels", t.rc_age), ("EKF status", t.ekf_age)):
        r = _age(name, age, max_age)
        if r:
            return "telemetry stale: " + r
    return None


STICK_NAMES = (("roll", "RCMAP_ROLL", 1), ("pitch", "RCMAP_PITCH", 2), ("yaw", "RCMAP_YAW", 4))


def stick_param_names() -> List[str]:
    """Read-only parameters for check_sticks_centred: the stick map, and each stick channel's trim and deadzone."""
    out = [m for _, m, _ in STICK_NAMES]
    for ch in range(1, 9):
        out += [f"RC{ch}_TRIM", f"RC{ch}_DZ"]
    out += [f"RC{ch}_REVERSED" for ch in range(1, 9)]  # the cross's forward direction on the pitch stick (read-only)
    out += list(CROSS_PARAMS)
    return out + list(MOTOR_PARAMS)  # and the motor output range, for motor_full_pwm (read-only)


def check_sticks_centred(t: Telemetry, params: dict) -> Reason:
    """ArduPilot refuses to arm unless roll, pitch and yaw are inside their deadzone around trim
    (AP_Arming rc_arm_checks: "Pitch (RC2) is not neutral"). Seen in SITL on a second hop: the arm failed
    and the supervisor went to FAULT. Channels whose trim or deadzone hasn't been read are skipped."""
    off = []
    for name, rcmap, default in STICK_NAMES:
        ch = int(params.get(rcmap, default))
        trim, dz, pwm = params.get(f"RC{ch}_TRIM"), params.get(f"RC{ch}_DZ"), t.rc(ch)
        if trim is None or dz is None or pwm is None:
            continue
        if abs(pwm - trim) > dz:
            off.append(f"{name} (RC{ch}) at {pwm} us, centre {trim:g} +/- {dz:g}")
    if off:
        return ("the pilot's sticks must be centred or ArduPilot refuses to arm: " + "; ".join(off))
    return None


def check_prearm(t: Telemetry) -> Reason:
    """ArduPilot's own pre-arm checks (SYS_STATUS PREARM_CHECK). Seen in SITL: arming early after boot
    fails with "Accels inconsistent"; asking for authority then would end in FAULT, so wait here."""
    if t.prearm_ok is False:
        return "ArduPilot's own pre-arm checks are failing (its PreArm messages say why); wait or fix that first"
    return None


def preflight_reasons(t: Telemetry, cfg: FlightConfig, *, param_differences: Optional[Sequence[str]],
                      ground_altitudes: Sequence[float], pupper: Optional[PupperReport],
                      worst_loop_period_s: Optional[float], pack: Optional[PackState] = None,
                      params: Optional[dict] = None, arm_test: bool = False) -> List[str]:
    """Every preflight check that fails, in a fixed order. Empty list = clear to ask for authority.

    The authority switch is checked separately (it must be turned on freshly,
    which needs state over time: see the supervisor).
    """
    checks: Iterable[Reason] = (
        check_heartbeat(t, cfg),
        check_vehicle(t, cfg),
        check_firmware(t, cfg),
        check_params(param_differences),
        check_telemetry_fresh(t, cfg.preflight_telemetry_max_age_s, cfg.preflight_heartbeat_max_age_s),
        check_ekf(t, cfg, cfg.preflight_telemetry_max_age_s),
        # the height checks guard a takeoff; a props-off arm test never leaves the ground
        None if arm_test else check_baro(t, cfg, ground_altitudes),
        None if arm_test else check_ground_altitude(t, cfg),
        check_battery_rest(t, cfg),
        check_pack(t, cfg, pack),
        check_rc_link(t, cfg),
        check_kill_switch(t, cfg),
        check_prearm(t),
        check_sticks_centred(t, params or {}),
        check_flight_mode(t, cfg),
        check_disarmed(t, cfg),
        check_pupper(pupper, t.now, cfg),
        check_loop_timing(worst_loop_period_s, cfg),
    )
    return [r for r in checks if r]


# ============================================================ in flight
def check_altitude_limits(alt_m: float, target_m: float, cfg: FlightConfig) -> Reason:
    if alt_m > cfg.test_ceiling_m:
        return f"altitude {alt_m:.2f} m is above the test ceiling {cfg.test_ceiling_m:g} m"
    if alt_m > target_m + cfg.altitude_margin_m:
        return (f"altitude {alt_m:.2f} m is above target {target_m:g} m + {cfg.altitude_margin_m:g} m "
                f"(limit {target_m + cfg.altitude_margin_m:g} m)")
    return None


def check_altitude_plausible(t: Telemetry, cfg: FlightConfig) -> Reason:
    """Implausible altitude means a bad barometer or EKF (§9): land."""
    if t.altitude is None:
        return "no altitude reading in flight"
    a = t.altitude.value_m
    if a < cfg.min_plausible_alt_m:
        return f"altitude {a:.2f} m is implausible (below {cfg.min_plausible_alt_m:g} m)"
    for other in t.altitude_others:
        if abs(other.value_m - a) > cfg.alt_source_disagree_m:
            return (f"altitude sources disagree: {t.altitude.source} {a:.2f} m vs {other.source} "
                    f"{other.value_m:.2f} m (limit {cfg.alt_source_disagree_m:g} m apart)")
    return None


def check_baro_flight(t: Telemetry) -> Reason:
    """D-baro-1 (SITL): ArduPilot marks a dead barometer unhealthy within 0.1 s, but its EKF kept the vertical
    flags for 5 s while the drone climbed. Land on ArduPilot's own health bit at once."""
    if t.baro_healthy is False:
        return "barometer reports unhealthy in flight (ArduPilot SYS_STATUS): altitude can't be trusted"
    return None


def altitude_vs_climb(samples: Sequence[tuple], window_s: float) -> Optional[tuple]:
    """(integral of the climb rate, change in altitude) over the last window_s of (t, altitude_m, climb_mps)
    samples, or None if the samples don't cover the window yet."""
    if len(samples) < 2:
        return None
    t_end = samples[-1][0]
    window = [s for s in samples if s[0] >= t_end - window_s - 1e-9]
    if len(window) < 2 or window[0][0] > t_end - 0.9 * window_s:
        return None
    integral = sum((b[0] - a[0]) * (a[2] + b[2]) / 2.0 for a, b in zip(window, window[1:]))
    return integral, window[-1][1] - window[0][1]


def check_altitude_consistent(samples: Sequence[tuple], cfg: FlightConfig, liftoff: bool = False) -> Reason:
    """The altitude estimate must move the way the vertical speed says (a stuck barometer or EKF height doesn't).
    liftoff: the first seconds of CLIMB, in the props' own downwash (D-baro-2): a wider tolerance."""
    got = altitude_vs_climb(samples, cfg.alt_consistency_window_s)
    if got is None:
        return None
    by_speed, by_alt = got
    limit = cfg.alt_consistency_liftoff_max_m if liftoff else cfg.alt_consistency_max_m
    if abs(by_speed - by_alt) > limit:
        return (f"altitude estimate disagrees with the vertical speed: the climb rate says {by_speed:+.2f} m over "
                f"{cfg.alt_consistency_window_s:g} s, the altitude moved {by_alt:+.2f} m (limit "
                f"{limit:g} m apart; stuck barometer?). Pilot: if it keeps climbing, take over")
    return None


MOTOR_PARAMS = ("MOT_PWM_MIN", "MOT_PWM_MAX", "MOT_SPIN_MAX")


def motor_full_pwm(params: dict, cfg: FlightConfig) -> int:
    """The output a motor shows when it has nothing left: this board's top output (MOT_PWM_MIN + MOT_SPIN_MAX x
    range) minus a margin, never above motor_saturation_pwm. SITL (2026-11-30, the board's MOT_SPIN_MAX 0.9): the
    weak motor sat at 1877-1896 us, under the old fixed 1940, and the check never fired. Unread or 0 (ArduPilot
    then uses RC3_MIN/MAX): the configured value."""
    lo, hi, spin = (params.get(n) for n in MOTOR_PARAMS)
    if lo and hi and spin and hi > lo and 0.5 <= spin <= 1.0:
        return int(min(cfg.motor_saturation_pwm, lo + spin * (hi - lo) - cfg.motor_saturation_margin_pwm))
    return cfg.motor_saturation_pwm


def check_motors(saturated_for_s: Sequence[float], cfg: FlightConfig, full_pwm: Optional[int] = None) -> Reason:
    """D-motor-1: a motor pinned at its maximum has no thrust margin left (weak motor, broken prop, overweight).
    saturated_for_s[i] = seconds motor i+1 has been at or above full_pwm (motor_full_pwm) without a break."""
    full_pwm = cfg.motor_saturation_pwm if full_pwm is None else full_pwm
    worst = max(range(len(saturated_for_s)), key=lambda i: saturated_for_s[i], default=None)
    if worst is not None and saturated_for_s[worst] >= cfg.motor_saturation_s:
        return (f"motor {worst + 1} at full output for {saturated_for_s[worst]:.1f} s (at or above "
                f"{full_pwm} us, limit {cfg.motor_saturation_s:g} s): no thrust margin "
                "(weak motor or damaged prop?)")
    return None


def check_tilt(t: Telemetry, cfg: FlightConfig) -> Reason:
    tilt = t.tilt_deg
    if tilt is None:
        return "no attitude reading in flight"
    if tilt > cfg.max_tilt_deg:
        return f"tilt {tilt:.0f} degrees (limit {cfg.max_tilt_deg:g} degrees)"
    return None


def check_vertical_speed(climb_mps: Optional[float], cfg: FlightConfig) -> Reason:
    if climb_mps is None:
        return None  # covered by the freshness check on altitude
    if climb_mps > cfg.max_climb_rate_mps:
        return f"climbing at {climb_mps:.2f} m/s, much faster than commanded (limit {cfg.max_climb_rate_mps:g} m/s)"
    if climb_mps < -cfg.max_descent_rate_mps:
        return f"descending at {-climb_mps:.2f} m/s (limit {cfg.max_descent_rate_mps:g} m/s)"
    return None


def land_mark_mah(cfg: FlightConfig) -> float:
    """mAh used from this pack at which to land (rounded so 70% of 5200 is exactly 3640)."""
    return round(cfg.battery_capacity_mah * cfg.battery_land_used_fraction, 6)


def _pack(t: Telemetry, pack: Optional[PackState]) -> PackState:
    return pack if pack is not None else PackState(used_mah=t.battery_used_mah)


def check_pack(t: Telemetry, cfg: FlightConfig, pack: Optional[PackState] = None) -> Reason:
    """Preflight: is there room on this pack for one more hop (mAh and armed time)?"""
    p = _pack(t, pack)
    mark = land_mark_mah(cfg)
    if p.used_mah is not None and p.used_mah + cfg.battery_hop_reserve_mah > mark:
        return (f"this pack has {p.used_mah:.0f} mAh used; a hop needs about {cfg.battery_hop_reserve_mah:.0f} mAh "
                f"more and the land mark is {mark:.0f} mAh ({cfg.battery_land_used_fraction:.0%} of "
                f"{cfg.battery_capacity_mah:.0f} mAh): swap the pack")
    if p.armed_s > cfg.max_pack_armed_s - cfg.pack_min_left_s:
        return (f"this pack has been armed {p.armed_s:.0f} s of {cfg.max_pack_armed_s:g} s and a hop needs "
                f"{cfg.pack_min_left_s:g} s left: swap the pack")
    return None


def check_battery_flight(t: Telemetry, cfg: FlightConfig, pack: Optional[PackState] = None) -> Reason:
    """In flight: hard floor, sustained sag, mAh used, armed time on this pack."""
    p = _pack(t, pack)
    if t.battery_v is not None:
        v = per_cell(t.battery_v, cfg)
        if t.battery_v <= cfg.battery_floor_v_per_cell * cfg.battery_cells + 1e-9:  # pack volts: no rounding at the floor
            return f"battery {v:.2f} V/cell at or below the hard floor {cfg.battery_floor_v_per_cell:g} V/cell"
        if v < cfg.battery_sag_v_per_cell and p.sag_for_s > cfg.battery_sag_hold_s:
            return (f"battery {v:.2f} V/cell under load, below {cfg.battery_sag_v_per_cell:g} V/cell for "
                    f"{p.sag_for_s:.1f} s (limit {cfg.battery_sag_hold_s:g} s)")
    if p.used_mah is not None:
        limit = land_mark_mah(cfg)
        if p.used_mah >= limit:
            return (f"battery {p.used_mah:.0f} mAh used, at or past the land threshold {limit:.0f} mAh "
                    f"({cfg.battery_land_used_fraction:.0%} of {cfg.battery_capacity_mah:.0f} mAh)")
    if p.armed_s >= cfg.max_pack_armed_s:
        return f"armed {p.armed_s:.0f} s on this pack (limit {cfg.max_pack_armed_s:g} s for early tests)"
    return None


def check_gps_drift(t: Telemetry, takeoff: Optional[tuple], cfg: FlightConfig) -> Reason:
    """Only when a healthy GPS is reported now and a takeoff point was recorded. Never requires GPS."""
    if takeoff is None or not gps_healthy(t, cfg):
        return None
    d = distance_m(takeoff[0], takeoff[1], t.gps_lat_deg, t.gps_lon_deg)
    if d > cfg.gps_drift_radius_m:
        return f"drifted {d:.1f} m from the takeoff point (GPS; limit {cfg.gps_drift_radius_m:g} m)"
    return None


def check_pupper_flight(report: Optional[PupperReport]) -> Reason:
    """In flight, only an explicit fault lands. A missing or stale report doesn't: the
    robot server may crash and the supervisor carries on (DESIGN.md §9)."""
    if report is not None and not report.ok:
        return f"Pupper fault: {report.reason}"
    return None


def check_rc_flight(t: Telemetry, cfg: FlightConfig) -> Reason:
    """Radio lost in flight: ArduPilot's radio failsafe should land; the supervisor lands too."""
    if t.rc_receiver_healthy is False:
        return "RC receiver reports unhealthy (radio link lost)"
    if t.rc_age is not None and t.rc_age > cfg.rc_link_max_age_s:
        return f"RC channels {t.rc_age:.2f} s old (limit {cfg.rc_link_max_age_s:g} s): radio link in doubt"
    return None


def inflight_reasons(t: Telemetry, cfg: FlightConfig, *, target_m: float, takeoff_gps: Optional[tuple],
                     pupper: Optional[PupperReport], loop_period_s: Optional[float],
                     pack: Optional[PackState] = None, vertical: Sequence[tuple] = (),
                     motors_saturated_s: Sequence[float] = (), motor_full_pwm: Optional[int] = None,
                     cross: Optional[tuple] = None, liftoff: bool = False) -> List[str]:
    """Every in-flight reason to LAND, in priority order. Empty list = keep going.

    cross: (start lat/lon, heading rad, distance m) during a cross (D-cross-1), else None."""
    stale = check_link_alive(t, cfg) or check_telemetry_fresh(t, cfg.flight_telemetry_max_age_s,
                                                             cfg.flight_heartbeat_max_age_s)
    if stale:
        return [stale]  # nothing else can be trusted
    checks: Iterable[Reason] = (
        check_ekf(t, cfg, cfg.flight_telemetry_max_age_s),
        check_baro_flight(t),
        check_altitude_plausible(t, cfg),
        check_altitude_consistent(vertical, cfg, liftoff),
        check_altitude_limits(t.altitude.value_m, target_m, cfg) if t.altitude else None,
        check_tilt(t, cfg),
        check_motors(motors_saturated_s, cfg, motor_full_pwm),
        check_vertical_speed(t.climb_mps, cfg),
        check_battery_flight(t, cfg, pack),
        # a cross moves on purpose: its line check replaces the drift radius (cross = (start, heading, distance))
        check_cross_track(t, cfg, *cross) if cross else check_gps_drift(t, takeoff_gps, cfg),
        check_rc_flight(t, cfg),
        check_pupper_flight(pupper),
        check_loop_timing(loop_period_s, cfg),
    )
    return [r for r in checks if r]


def passive_reason(t: Telemetry, cfg: FlightConfig, allowed_modes: Sequence[int],
                   mode_switch_at_start: Optional[int] = None) -> Reason:
    """Pilot takeover: authority switch off, the mode switch moved, or a flight mode the supervisor didn't choose."""
    on = authority_on(t, cfg)
    if on is False:
        return f"the safety pilot switched authority off (channel {cfg.authority_channel})"
    if cfg.watch_mode_switch and mode_switch_at_start is not None:
        now_pos = mode_switch_position(t.rc(cfg.mode_channel))
        if now_pos is not None and now_pos != mode_switch_at_start:
            return (f"the safety pilot moved the mode switch (channel {cfg.mode_channel}: position "
                    f"{mode_switch_at_start} -> {now_pos})")
    if t.mode is not None and t.mode not in allowed_modes:
        if ardupilot_radio_failsafe(t, cfg):
            return ("ArduPilot's radio failsafe: the safety pilot's radio is lost, ArduPilot switched to "
                    f"{mode_name(t.mode)} and is landing; supervisor released the throttle")
        allowed = ", ".join(mode_name(m) for m in allowed_modes)
        return f"flight mode changed to {mode_name(t.mode)} by someone else (supervisor expected {allowed})"
    return None


def ardupilot_radio_failsafe(t: Telemetry, cfg: FlightConfig) -> bool:
    """ArduPilot announced a radio failsafe within the last 2 s, or reports the receiver unhealthy (D-radio-1).

    With spaced overrides the failsafe can clear again on the next override (radio.cpp), so the
    text is the dependable sign; SYS_STATUS health may already read healthy."""
    if t.rc_receiver_healthy is False:
        return True
    return t.radio_failsafe_text_age is not None and t.radio_failsafe_text_age <= 2.0


# ============================================================ the cross (D-cross-1)
CROSS_PARAMS = ("FENCE_ENABLE", "FENCE_ALT_MAX", "FENCE_MARGIN")  # read-only: the fence must leave room for the height
EARTH_R_M = 6_371_000.0


def check_cross_request(distance_m: float, height_m: float, cfg: FlightConfig) -> Reason:
    """The request itself: crossing enabled, height from the list, distance within bounds."""
    if not cfg.cross_enabled:
        return "crossing is not enabled on this flight service (start it with --cross)"
    if not any(abs(height_m - h) < 1e-6 for h in cfg.cross_heights_m):
        return f"cross height {height_m:g} m not allowed; allowed: {[float(h) for h in cfg.cross_heights_m]} m"
    if not (cfg.cross_min_distance_m <= distance_m <= cfg.cross_max_distance_m):
        return (f"cross distance {distance_m:g} m out of range ({cfg.cross_min_distance_m:g} to "
                f"{cfg.cross_max_distance_m:g} m)")
    return None


def pitch_forward_pwm(params: dict, cfg: FlightConfig) -> Optional[int]:
    """The pitch-stick PWM that means 'forward' by cross_pitch_step_pwm, or None if trim/reversal aren't known.

    ArduPilot (RC_Channel::pwm_to_angle) maps a channel's input to reverse_mul x (radio_in - trim), and a negative
    pitch input is nose down, i.e. forward. Not reversed: below trim is forward; RCn_REVERSED 1: above trim is."""
    ch = int(params.get("RCMAP_PITCH", cfg.pitch_channel))
    trim, rev = params.get(f"RC{ch}_TRIM"), params.get(f"RC{ch}_REVERSED")
    if ch != cfg.pitch_channel or trim is None or rev is None:
        return None
    pwm = int(round(trim + (cfg.cross_pitch_step_pwm if int(rev) else -cfg.cross_pitch_step_pwm)))
    return pwm if cfg.throttle_min_pwm <= pwm <= cfg.throttle_max_pwm else None


def cross_preflight_reasons(t: Telemetry, cfg: FlightConfig, params: dict, height_m: float) -> List[str]:
    """What a cross needs beyond a hop's preflight: LOITER, a healthy GPS, a heading, the pitch stick's direction,
    and a fence that leaves room above the cruise height (fence avoidance stops climbs at ALT_MAX - MARGIN)."""
    out = []
    if t.mode != MODE_LOITER:
        out.append(f"a cross flies in LOITER only; the safety pilot must select LOITER (now {mode_name(t.mode)})")
    if not gps_healthy(t, cfg):
        out.append(f"a cross needs a healthy GPS (3D fix, {cfg.gps_min_satellites}+ satellites, HDOP <= "
                   f"{cfg.gps_max_hdop:g})")
    if t.yaw_rad is None:
        out.append("no heading reported (ATTITUDE.yaw): can't tell which way is forward")
    ch = int(params.get("RCMAP_PITCH", cfg.pitch_channel))
    if ch != cfg.pitch_channel:
        out.append(f"RCMAP_PITCH is {ch} but the flight stack overrides channel {cfg.pitch_channel}")
    elif pitch_forward_pwm(params, cfg) is None:
        out.append(f"RC{ch}_TRIM / RC{ch}_REVERSED not read yet: can't tell which pitch direction is forward")
    if params.get("FENCE_ENABLE") is None:
        out.append("FENCE_ENABLE not read yet")
    elif int(params["FENCE_ENABLE"]) == 1:
        alt_max, margin = params.get("FENCE_ALT_MAX"), params.get("FENCE_MARGIN")
        if alt_max is None or margin is None:
            out.append("FENCE_ALT_MAX / FENCE_MARGIN not read yet")
        elif alt_max - margin < height_m + cfg.cross_fence_clearance_m:
            out.append(f"the altitude fence stops climbs at {alt_max - margin:g} m (FENCE_ALT_MAX {alt_max:g} - "
                       f"FENCE_MARGIN {margin:g}); a {height_m:g} m cross needs at least "
                       f"{height_m + cfg.cross_fence_clearance_m:g} m: raise FENCE_ALT_MAX")
    return out


def cross_progress(t: Telemetry, start: Optional[Tuple[float, float]], heading_rad: Optional[float]
                   ) -> Optional[Tuple[float, float]]:
    """(along-track, cross-track) metres from the start point along the heading (clockwise from north; cross-track
    positive to the right), from GPS. None without a start, heading or position."""
    if start is None or heading_rad is None or t.gps_lat_deg is None or t.gps_lon_deg is None:
        return None
    n = math.radians(t.gps_lat_deg - start[0]) * EARTH_R_M
    e = math.radians(t.gps_lon_deg - start[1]) * EARTH_R_M * math.cos(math.radians((t.gps_lat_deg + start[0]) / 2))
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    return n * c + e * s, -n * s + e * c


def check_cross_track(t: Telemetry, cfg: FlightConfig, start: Optional[Tuple[float, float]],
                      heading_rad: Optional[float], distance_m: float) -> Reason:
    """In a cross the GPS is required (LOITER needs it too): unhealthy -> LAND. Off the line, past the far side, or
    behind the start -> LAND (a wrong heading or compass shows up here first)."""
    if not gps_healthy(t, cfg):
        return "GPS no longer healthy during a cross"
    p = cross_progress(t, start, heading_rad)
    if p is None:
        return "no position for the cross (start, heading or GPS missing)"
    along, cross = p
    if abs(cross) > cfg.cross_track_max_m:
        return (f"{abs(cross):.1f} m {'right' if cross > 0 else 'left'} of the cross line (limit "
                f"{cfg.cross_track_max_m:g} m): heading or compass off?")
    if along > distance_m + cfg.cross_overshoot_m:
        return f"{along:.1f} m along the line, past the {distance_m:g} m crossing + {cfg.cross_overshoot_m:g} m"
    if along < -cfg.cross_overshoot_m:
        return f"{-along:.1f} m behind the start of the cross (limit {cfg.cross_overshoot_m:g} m): flying backwards?"
    return None


def check_hop_request(height_m: float, hold_s: float, cfg: FlightConfig) -> Reason:
    """The request itself: height from the allowed list, hold within bounds."""
    if not any(abs(height_m - h) < 1e-6 for h in cfg.allowed_heights_m):
        return f"height {height_m:g} m not allowed; allowed heights: {[float(h) for h in cfg.allowed_heights_m]} m"
    if not (cfg.min_hold_s <= hold_s <= cfg.max_hold_s):
        return f"hold {hold_s:g} s out of range ({cfg.min_hold_s:g} to {cfg.max_hold_s:g} s)"
    return None


__all__ = [n for n in dir() if n.startswith(("check_", "preflight", "inflight", "passive", "gps_", "authority",
                                               "switch_", "per_cell", "mode_switch"))] + ["AltitudeReading"]
