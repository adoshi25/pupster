"""Every envelope check at, inside and outside its limit; reasons name the limit and number."""

from __future__ import annotations

import math

import pytest

from flight import envelope as E
from flight.config import MODE_ALT_HOLD, MODE_LAND, MODE_LOITER, MODE_STABILIZE
from flight.telemetry import EKF_ATTITUDE, EKF_POS_VERT_ABS, EKF_UNINITIALIZED, EKF_VELOCITY_VERT, AltitudeReading, PupperReport

from .helpers import CFG, NOW, PUPPER_OK, good, rc_with, with_gps, AUTH_CH, KILL_CH, MODE_CH

ALT = "global_position_int.relative_alt"


def alt(v, age=0.05):
    return AltitudeReading(v, ALT, age)


# ------------------------------------------------------------------ a fully healthy snapshot
def test_good_snapshot_passes_every_preflight_check():
    reasons = E.preflight_reasons(good(), CFG, param_differences=[], ground_altitudes=[0.0, 0.05],
                                  pupper=PUPPER_OK, worst_loop_period_s=0.05)
    assert reasons == []


def test_good_snapshot_passes_every_inflight_check():
    t = good(armed=True, altitude=alt(0.5))
    assert E.inflight_reasons(t, CFG, target_m=0.5, takeoff_gps=None, pupper=PUPPER_OK, loop_period_s=0.05) == []


# ------------------------------------------------------------------ ages
@pytest.mark.parametrize("age, ok", [(0.5, True), (1.5, True), (1.51, False), (None, False)])
def test_heartbeat_age(age, ok):  # preflight: 1 Hz heartbeats plus margin (D-link-1)
    r = E.check_heartbeat(good(heartbeat_age=age), CFG)
    assert (r is None) == ok
    if not ok:
        assert "1.5 s" in r


@pytest.mark.parametrize("age, ok", [(0.1, True), (0.3, True), (0.31, False)])
def test_inflight_freshness_limit(age, ok):
    r = E.check_telemetry_fresh(good(attitude_age=age), CFG.flight_telemetry_max_age_s)
    assert (r is None) == ok
    if not ok:
        assert "0.3 s" in r and "attitude" in r


@pytest.mark.parametrize("age, ok", [(0.5, True), (1.2, True), (2.5, True), (2.51, False)])
def test_inflight_heartbeat_limit(age, ok):  # 1 Hz heartbeats in flight are fine (D-link-1)
    t = good(armed=True, altitude=alt(0.5), heartbeat_age=age)
    r = E.inflight_reasons(t, CFG, target_m=0.5, takeoff_gps=None, pupper=None, loop_period_s=0.05)
    assert (r == []) == ok
    if not ok:
        assert "2.5 s" in r[0]


@pytest.mark.parametrize("age, ok", [(0.05, True), (0.3, True), (0.31, False), (None, False)])
def test_link_alive_from_attitude(age, ok):
    r = E.check_link_alive(good(attitude_age=age), CFG)
    assert (r is None) == ok
    if not ok:
        assert "link dead" in r and "0.3 s" in r


def test_link_dead_short_circuits_inflight():
    t = good(armed=True, altitude=alt(9.0), attitude_age=0.5, heartbeat_age=0.2)
    reasons = E.inflight_reasons(t, CFG, target_m=0.5, takeoff_gps=None, pupper=None, loop_period_s=0.05)
    assert len(reasons) == 1 and "link dead" in reasons[0]


@pytest.mark.parametrize("pwm, pos", [(None, None), (0, None), (1000, 1), (1230, 1), (1231, 2), (1425, 3),
                                      (1555, 4), (1700, 5), (1750, 6), (2000, 6)])
def test_mode_switch_position(pwm, pos):
    assert E.mode_switch_position(pwm) == pos


def test_mode_switch_moved_is_passive():
    from .helpers import rc_with
    t = good(rc_channels=rc_with(AUTH_CH, 2000))
    start = E.mode_switch_position(t.rc(CFG.mode_channel))
    assert E.passive_reason(t, CFG, (2,), start) is None
    moved = good(rc_channels=rc_with(MODE_CH, 1000, base=t.rc_channels))
    assert "moved the mode switch" in E.passive_reason(moved, CFG, (2,), start)
    assert E.passive_reason(moved, CFG.with_(watch_mode_switch=False), (2,), start) is None


def test_inflight_stale_telemetry_short_circuits():
    t = good(armed=True, altitude=alt(9.0), heartbeat_age=2.7)
    reasons = E.inflight_reasons(t, CFG, target_m=0.5, takeoff_gps=None, pupper=None, loop_period_s=0.05)
    assert len(reasons) == 1 and "stale" in reasons[0]


# ------------------------------------------------------------------ identity
def test_vehicle_and_firmware():
    assert E.check_vehicle(good(), CFG) is None
    assert "expected 2" in E.check_vehicle(good(vehicle_type=1), CFG)
    assert "expected 3" in E.check_vehicle(good(autopilot=12), CFG)
    assert E.check_firmware(good(firmware=(4, 7, 3)), CFG) is None  # what the board runs (lab 1 inventory)
    assert "4.7" in E.check_firmware(good(firmware=(4, 6, 2)), CFG)
    assert "unknown" in E.check_firmware(good(firmware=None), CFG)


def test_params():
    assert E.check_params([]) is None
    assert "not checked" in E.check_params(None)
    r = E.check_params(["A: 1 (golden 2)", "B", "C", "D"])
    assert "4 safety parameter" in r and "1 more" in r


# ------------------------------------------------------------------ EKF / baro / ground altitude
def test_ekf():
    assert E.check_ekf(good(), CFG, 1.0) is None
    r = E.check_ekf(good(ekf_flags=EKF_ATTITUDE | EKF_VELOCITY_VERT), CFG, 1.0)
    assert "vertical position" in r
    r = E.check_ekf(good(ekf_flags=EKF_ATTITUDE | EKF_VELOCITY_VERT | EKF_POS_VERT_ABS | EKF_UNINITIALIZED), CFG, 1.0)
    assert "never been healthy" in r
    assert "1 s" in E.check_ekf(good(ekf_age=1.5), CFG, 1.0)


@pytest.mark.parametrize("spread, ok", [(0.1, True), (0.3, True), (0.31, False)])
def test_baro_steady(spread, ok):
    r = E.check_baro(good(), CFG, [0.0, spread])
    assert (r is None) == ok
    if not ok:
        assert "0.3 m" in r and "0.31" in r


def test_baro_health_and_samples():
    assert "unhealthy" in E.check_baro(good(baro_healthy=False), CFG, [0, 0])
    assert "unknown" in E.check_baro(good(baro_healthy=None), CFG, [0, 0])
    assert "not enough" in E.check_baro(good(), CFG, [0.0])


@pytest.mark.parametrize("a, ok", [(0.0, True), (0.5, True), (-0.5, True), (0.51, False), (-0.6, False)])
def test_ground_altitude(a, ok):
    r = E.check_ground_altitude(good(altitude=alt(a)), CFG)
    assert (r is None) == ok
    if not ok:
        assert "0.5 m" in r


# ------------------------------------------------------------------ battery (5200 mAh 100C 6S, D-bat-6..9)
from flight.telemetry import PackState  # noqa: E402


@pytest.mark.parametrize("volts, ok", [(25.0, True), (23.76, True), (23.5, True), (23.49, False)])
def test_battery_rest(volts, ok):  # team decision 2026-11-30 (D-bat-10): 23.5 V for 6S, the board's BATT_ARM_VOLT
    r = E.check_battery_rest(good(battery_v=volts), CFG)
    assert (r is None) == ok
    if not ok:
        assert "23.5 V" in r


@pytest.mark.parametrize("volts, ok", [(22.0, True), (19.81, True), (19.8, False), (18.0, False)])
def test_battery_hard_floor(volts, ok):  # 3.3 V/cell x 6 = 19.8 V; any single reading at the floor lands
    r = E.check_battery_flight(good(battery_v=volts), CFG, PackState(used_mah=0.0, sag_for_s=0.0))
    assert (r is None) == ok
    if not ok:
        assert "hard floor 3.3 V/cell" in r


@pytest.mark.parametrize("volts, sag_for, ok", [
    (20.7, 0.5, True),    # 3.45 V/cell for 0.5 s: a climb's dip, no landing
    (20.7, 1.0, True),    # exactly the hold time: not yet
    (20.7, 1.01, False),  # held past 1 s: land
    (21.1, 5.0, True),    # 3.52 V/cell is above the sag threshold however long
])
def test_battery_sustained_sag(volts, sag_for, ok):
    r = E.check_battery_flight(good(battery_v=volts), CFG, PackState(used_mah=0.0, sag_for_s=sag_for))
    assert (r is None) == ok
    if not ok:
        assert "3.5 V/cell" in r and "1 s" in r


@pytest.mark.parametrize("used, ok", [(1000, True), (3639, True), (3640, False)])
def test_battery_flight_mah(used, ok):  # 70% of 5200 mAh = 3640 mAh
    r = E.check_battery_flight(good(battery_v=23.0), CFG, PackState(used_mah=used))
    assert (r is None) == ok
    if not ok:
        assert "3640 mAh" in r and "5200 mAh" in r


def test_battery_flight_mah_falls_back_to_fc_counter():
    assert "3640 mAh" in E.check_battery_flight(good(battery_v=23.0, battery_used_mah=3700), CFG)


@pytest.mark.parametrize("armed_s, ok", [(179.9, True), (180.0, False)])
def test_battery_pack_time_in_flight(armed_s, ok):
    r = E.check_battery_flight(good(battery_v=23.0), CFG, PackState(used_mah=0.0, armed_s=armed_s))
    assert (r is None) == ok
    if not ok:
        assert "180 s" in r


@pytest.mark.parametrize("used, armed_s, words", [
    (0, 0, None), (3440, 0, None), (3441, 0, "swap the pack"), (0, 150, None), (0, 150.1, "30 s left"),
])
def test_pack_preflight(used, armed_s, words):  # a hop needs 200 mAh under the 3640 mAh mark, and 30 s of pack time
    r = E.check_pack(good(), CFG, PackState(used_mah=used, armed_s=armed_s))
    assert (r is None) == (words is None)
    if words:
        assert words in r


def test_pack_preflight_is_in_the_preflight_list():
    reasons = E.preflight_reasons(good(), CFG, param_differences=[], ground_altitudes=[0.0] * 20,
                                  pupper=None, worst_loop_period_s=0.05, pack=PackState(used_mah=3500))
    assert any("swap the pack" in r for r in reasons)


def test_battery_thresholds_must_be_ordered():
    with pytest.raises(ValueError):
        CFG.with_(battery_sag_v_per_cell=3.1).validate()
    with pytest.raises(ValueError):
        CFG.with_(battery_land_used_fraction=0.9).validate()


# ------------------------------------------------------------------ RC, switches, mode
def test_rc_link():
    assert E.check_rc_link(good(), CFG) is None
    assert "0.5 s" in E.check_rc_link(good(rc_age=0.6), CFG)
    assert "unhealthy" in E.check_rc_link(good(rc_receiver_healthy=False), CFG)
    assert "needs 7" in E.check_rc_link(good(rc_channels=(1500,) * 6), CFG)


@pytest.mark.parametrize("pwm, ok", [(1000, True), (1199, True), (1200, False), (1500, False), (2000, False)])
def test_kill_switch(pwm, ok):
    r = E.check_kill_switch(good(rc_channels=rc_with(KILL_CH, pwm)), CFG)
    assert (r is None) == ok
    if not ok:
        assert f"channel {KILL_CH}" in r


@pytest.mark.parametrize("pwm, expect", [(1801, True), (1800, None), (1500, None), (1199, False)])
def test_authority_switch_positions(pwm, expect):
    on = E.authority_on(good(rc_channels=rc_with(AUTH_CH, pwm)), CFG)
    # 1800 and 1500 are "middle": not high, so not on
    assert on == (expect if expect is not None else False)


def test_mode_and_disarmed():
    assert E.check_flight_mode(good(), CFG) is None
    assert "STABILIZE" in E.check_flight_mode(good(mode=MODE_STABILIZE), CFG)
    assert "already armed" in E.check_disarmed(good(armed=True), CFG)


def test_loiter_needs_a_healthy_gps():
    """D-mode-1: LOITER holds position on GPS, so it is a hop mode only with a healthy GPS."""
    assert E.check_flight_mode(with_gps(good(mode=MODE_LOITER)), CFG) is None
    no_gps = E.check_flight_mode(good(mode=MODE_LOITER), CFG)
    assert no_gps and "LOITER needs a healthy GPS" in no_gps and "ALT_HOLD" in no_gps
    weak = E.check_flight_mode(with_gps(good(mode=MODE_LOITER), sats=5), CFG)
    assert weak and "healthy GPS" in weak
    # ALT_HOLD still works with or without GPS
    assert E.check_flight_mode(with_gps(good()), CFG) is None
    # a config that only allows ALT_HOLD refuses LOITER even with GPS
    only_alt = CFG.with_(flight_modes=(MODE_ALT_HOLD,))
    assert "must select ALT_HOLD" in E.check_flight_mode(with_gps(good(mode=MODE_LOITER)), only_alt)
    assert "must select ALT_HOLD or LOITER" in E.check_flight_mode(good(mode=MODE_STABILIZE), CFG)


# ------------------------------------------------------------------ Pupper and loop
def test_pupper_report():
    assert E.check_pupper(PUPPER_OK, NOW, CFG) is None
    assert "no readiness" in E.check_pupper(None, NOW, CFG)
    assert "2 s" in E.check_pupper(PupperReport(True, "", NOW - 2.5), NOW, CFG)
    assert E.check_pupper(PupperReport(True, "", NOW - 2.0), NOW, CFG) is None
    assert "not ready: legs relaxed" in E.check_pupper(PupperReport(False, "legs relaxed", NOW), NOW, CFG)
    assert E.check_pupper(None, NOW, CFG.with_(require_pupper_report=False)) is None


def test_pupper_in_flight_only_faults_land():
    assert E.check_pupper_flight(None) is None  # the robot server may crash: keep going
    assert "Pupper fault: ears on" in E.check_pupper_flight(PupperReport(False, "ears on", 0.0))


@pytest.mark.parametrize("period, ok", [(0.05, True), (0.15, True), (0.151, False)])
def test_loop_timing(period, ok):
    r = E.check_loop_timing(period, CFG)
    assert (r is None) == ok
    if not ok:
        assert "0.15 s" in r


# ------------------------------------------------------------------ altitude in flight
@pytest.mark.parametrize("a, ok", [(0.5, True), (1.0, True), (1.01, False)])
def test_altitude_above_target(a, ok):
    r = E.check_altitude_limits(a, 0.5, CFG)
    assert (r is None) == ok
    if not ok:
        assert "0.5 m" in r and "limit 1 m" in r


@pytest.mark.parametrize("a, ok", [(1.5, True), (1.51, False)])
def test_altitude_ceiling(a, ok):
    r = E.check_altitude_limits(a, 5.0, CFG)  # a target high enough that only the ceiling matters
    assert (r is None) == ok
    if not ok:
        assert "ceiling 1.5 m" in r


def test_altitude_plausible():
    assert E.check_altitude_plausible(good(altitude=alt(0.4)), CFG) is None
    assert "-0.5 m" in E.check_altitude_plausible(good(altitude=alt(-0.6)), CFG)
    t = good(altitude=alt(0.5), altitude_others=(AltitudeReading(1.4, "scaled_pressure", 0.1),))
    assert E.check_altitude_plausible(t, CFG) is None
    t = good(altitude=alt(0.5), altitude_others=(AltitudeReading(1.6, "scaled_pressure", 0.1),))
    assert "disagree" in E.check_altitude_plausible(t, CFG) and "1 m" in E.check_altitude_plausible(t, CFG)


def test_baro_unhealthy_in_flight_lands():
    """D-baro-1: SITL marks a dead baro unhealthy in 0.1 s; the EKF kept its flags for 5 s."""
    assert E.check_baro_flight(good()) is None
    assert E.check_baro_flight(good(baro_healthy=None)) is None  # missing SYS_STATUS is the freshness check's job
    r = E.check_baro_flight(good(baro_healthy=False))
    assert "barometer" in r and "unhealthy" in r
    reasons = E.inflight_reasons(good(armed=True, baro_healthy=False), CFG, target_m=0.5, takeoff_gps=None,
                                 pupper=PUPPER_OK, loop_period_s=0.02)
    assert any("barometer" in x for x in reasons)


def _samples(climb, dalt_per_s, seconds=1.2, dt=0.1, t0=NOW):
    n = int(round(seconds / dt))
    return [(t0 + i * dt, 0.2 + dalt_per_s * i * dt, climb) for i in range(n + 1)]


def test_altitude_moves_with_the_climb_rate():
    assert E.check_altitude_consistent(_samples(0.3, 0.3), CFG) is None  # a normal climb
    assert E.check_altitude_consistent(_samples(0.0, 0.0), CFG) is None  # a hover
    assert E.check_altitude_consistent(_samples(0.6, 0.3), CFG) is None  # 0.3 m apart over 1 s: inside 0.4 (D-baro-3)
    r = E.check_altitude_consistent(_samples(0.5, 0.0), CFG)  # the frozen-baro case: speed says climbing, alt stuck
    assert r and "+0.50 m" in r and "+0.00 m" in r and "0.4 m" in r and "take over" in r
    assert E.check_altitude_consistent(_samples(-0.5, 0.0), CFG)  # either direction


def test_liftoff_tolerance_is_wider_but_bounded():
    """D-baro-2: at liftoff the downwash makes the barometer read low; the first outdoor hop had +0.34 vs +0.06 m."""
    seen = _samples(0.55, 0.06)
    assert E.check_altitude_consistent(seen, CFG)  # the normal 0.4 m check lands it
    assert E.check_altitude_consistent(seen, CFG, liftoff=True) is None  # in the liftoff window: allowed
    r = E.check_altitude_consistent(_samples(0.8, 0.0), CFG, liftoff=True)  # a barometer frozen at liftoff
    assert r and "0.6 m apart" in r


def test_altitude_consistency_needs_a_full_window():
    assert E.check_altitude_consistent([], CFG) is None
    assert E.check_altitude_consistent(_samples(0.6, 0.0, seconds=0.5), CFG) is None  # too short to judge
    assert E.altitude_vs_climb(_samples(0.6, 0.0, seconds=0.95), 1.0) is not None  # 90% of the window is enough
    by_speed, by_alt = E.altitude_vs_climb(_samples(0.3, 0.3, seconds=3.0), 1.0)
    assert by_speed == pytest.approx(0.3) and by_alt == pytest.approx(0.3)  # only the last second counts


# ------------------------------------------------------------------ tilt and vertical speed
@pytest.mark.parametrize("deg, ok", [(10, True), (29.9, True), (30.5, False)])
def test_tilt(deg, ok):
    r = E.check_tilt(good(roll_rad=math.radians(deg)), CFG)
    assert (r is None) == ok
    if not ok:
        assert "30 degrees" in r


@pytest.mark.parametrize("v, ok", [(0.3, True), (1.0, True), (1.01, False), (-2.0, True), (-2.01, False)])
def test_vertical_speed(v, ok):
    r = E.check_vertical_speed(v, CFG)
    assert (r is None) == ok
    if not ok:
        assert ("1 m/s" in r) or ("2 m/s" in r)


# ------------------------------------------------------------------ GPS: only when healthy
def test_gps_health_rules():
    t = good()
    assert not E.gps_healthy(t, CFG)  # no GPS at all
    assert E.gps_healthy(with_gps(t), CFG)
    assert not E.gps_healthy(with_gps(t, sats=7), CFG)
    assert E.gps_healthy(with_gps(t, sats=8), CFG)
    assert not E.gps_healthy(with_gps(t, fix=2), CFG)
    assert not E.gps_healthy(with_gps(t, hdop=2.1), CFG)
    assert not E.gps_healthy(with_gps(t, age=1.5), CFG)


def test_gps_drift_only_with_healthy_gps():
    home = (37.4275, -122.1697)
    north_2m = home[0] + 2.0 / 111_195
    north_4m = home[0] + 4.0 / 111_195
    assert E.check_gps_drift(with_gps(good(), lat=north_2m), home, CFG) is None
    r = E.check_gps_drift(with_gps(good(), lat=north_4m), home, CFG)
    assert r and "3 m" in r and "4.0 m" in r
    # unhealthy GPS (7 satellites): no drift check at all, even far away
    assert E.check_gps_drift(with_gps(good(), lat=north_4m, sats=7), home, CFG) is None
    # no GPS, no takeoff point: nothing
    assert E.check_gps_drift(good(), None, CFG) is None


# ------------------------------------------------------------------ RC in flight
def test_rc_flight():
    assert E.check_rc_flight(good(), CFG) is None
    assert "lost" in E.check_rc_flight(good(rc_receiver_healthy=False), CFG)
    assert "0.5 s" in E.check_rc_flight(good(rc_age=0.8), CFG)


# ------------------------------------------------------------------ pilot takeover
def test_passive_reason():
    allowed = (2,)
    assert E.passive_reason(good(), CFG, allowed) is None
    assert "authority off" in E.passive_reason(good(rc_channels=rc_with(AUTH_CH, 1000)), CFG, allowed)
    assert "STABILIZE" in E.passive_reason(good(mode=MODE_STABILIZE), CFG, allowed)
    assert E.passive_reason(good(mode=MODE_LAND), CFG, (2, 9)) is None


# ------------------------------------------------------------------ the request
@pytest.mark.parametrize("h, hold, ok", [(0.5, 3, True), (0.5, 0, True), (0.5, 5, True), (0.5, 5.1, False),
                                         (0.5, -1, False), (1.0, 3, True), (1.2, 3, False), (0.4, 3, False)])
def test_hop_request(h, hold, ok):
    r = E.check_hop_request(h, hold, CFG)
    assert (r is None) == ok
    if not ok:
        assert "0.5" in r or "5 s" in r


def test_prearm_failing_blocks_preflight_unknown_does_not():
    from dataclasses import replace

    from flight import envelope as E
    from flight.telemetry import Telemetry

    t = Telemetry(now=0.0)
    assert E.check_prearm(replace(t, prearm_ok=False))
    assert E.check_prearm(replace(t, prearm_ok=True)) is None
    assert E.check_prearm(t) is None  # not reported (older firmware, the fake): no opinion


def test_motor_saturation():
    assert E.check_motors([], CFG) is None  # no SERVO_OUTPUT_RAW stream: nothing to judge
    assert E.check_motors([0.0, 0.4, 0.0, 0.0], CFG) is None
    r = E.check_motors([0.0, 0.0, 0.6, 0.0], CFG)
    assert r and "motor 3" in r and "1940 us" in r and "0.5 s" in r


def test_motor_full_output_follows_the_board():
    """D-motor-1 with the board's MOT_SPIN_MAX 0.9: its motors top out at 1900 us, under the old fixed 1940."""
    board = {"MOT_PWM_MIN": 1000, "MOT_PWM_MAX": 2000, "MOT_SPIN_MAX": 0.9}
    assert E.motor_full_pwm(board, CFG) == 1840  # 1900 minus the 60 us margin
    assert E.motor_full_pwm({**board, "MOT_SPIN_MAX": 0.95}, CFG) == 1890
    assert E.motor_full_pwm({**board, "MOT_SPIN_MAX": 1.0}, CFG) == CFG.motor_saturation_pwm  # never above the config
    assert E.motor_full_pwm({}, CFG) == CFG.motor_saturation_pwm  # not read yet
    assert E.motor_full_pwm({**board, "MOT_PWM_MIN": 0, "MOT_PWM_MAX": 0}, CFG) == CFG.motor_saturation_pwm  # RC3 range
    msg = E.check_motors([0.0, 0.6, 0.0, 0.0], CFG, 1870)
    assert msg and "motor 2" in msg and "1870 us" in msg
    assert E.check_motors([0.0, 0.4, 0.0, 0.0], CFG, 1870) is None
