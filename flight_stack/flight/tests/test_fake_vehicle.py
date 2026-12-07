"""The fake vehicle's own behaviour, driven through the real link (no supervisor)."""

from __future__ import annotations

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from flight.config import DEFAULT, MODE_ALT_HOLD, MODE_LAND, MODE_STABILIZE
from flight.fake_vehicle import ScriptedPilot
from flight.sim import Sim


def gcs(sim, seconds, throttle=None):
    """Run with the link heartbeating; optionally hold a throttle override."""
    for _ in range(int(round(seconds / sim.dt))):
        if throttle is not None:
            sim.link.send_throttle(throttle)
        sim.step()


def arm(sim):
    sim.link.request_streams()
    gcs(sim, 0.5, throttle=1000)
    sim.link.arm()
    gcs(sim, 0.2, throttle=1000)
    assert sim.vehicle.armed, sim.vehicle.events


def test_labelled_not_a_simulator():
    import flight.fake_vehicle as fv
    assert "NOT A PHYSICS SIMULATOR AND NOT A SUBSTITUTE FOR ARDUPILOT SITL" in fv.__doc__


def test_telemetry_streams_and_identity():
    sim = Sim()
    sim.link.request_streams()
    sim.link.request_autopilot_version()
    gcs(sim, 2.0)
    t = sim.link.telemetry()
    assert t.vehicle_type == 2 and t.autopilot == 3 and t.mode == MODE_ALT_HOLD and t.armed is False
    assert t.firmware == (4, 7, 3)
    assert t.heartbeat_age <= 0.25 + 1e-6  # 4 Hz after the request
    assert t.attitude_age <= 0.06 and t.rc_age <= 0.11 and t.ekf_age <= 0.21
    assert t.landed_state == 1  # EXTENDED_SYS_STATE only after it was requested
    assert t.gps_fix_type == 0  # no GPS by default
    assert abs(t.altitude.value_m) < 0.2


def test_extended_sys_state_off_until_requested():
    sim = Sim()
    gcs(sim, 2.0)
    assert sim.link.telemetry().landed_state is None


@pytest.mark.parametrize("mode, throttle, ok", [
    (MODE_ALT_HOLD, 1000, True), (MODE_ALT_HOLD, 1500, True), (MODE_ALT_HOLD, 1600, True),
    (MODE_ALT_HOLD, 1700, False), (MODE_STABILIZE, 1000, True), (MODE_STABILIZE, 1300, False),
    (MODE_LAND, 1000, False)])
def test_arming_throttle_and_mode_checks(mode, throttle, ok):
    sim = Sim(pilot=ScriptedPilot(mode=mode, authority=True))
    gcs(sim, 0.3, throttle=throttle)
    sim.link.arm()
    gcs(sim, 0.2, throttle=throttle)
    assert sim.vehicle.armed == ok
    if not ok:
        assert any("Arm:" in e for _, e in sim.vehicle.events)
        assert sim.link.acks[-1][2] == mavlink.MAV_RESULT_FAILED


def test_arming_refused_with_kill_switch():
    sim = Sim(pilot=ScriptedPilot(kill=True, authority=True))
    gcs(sim, 0.3, throttle=1000)
    sim.link.arm()
    gcs(sim, 0.2, throttle=1000)
    assert not sim.vehicle.armed and "Arm: Motor Emergency Stopped" in sim.link.telemetry().status_texts


def test_althold_climb_rate_deadzone_and_limits():
    sim = Sim(pilot=ScriptedPilot(authority=True), params={"AVOID_ENABLE": 0})  # the stick mapping alone
    v = sim.vehicle
    for thr, want in [(1500, 0.0), (1599, 0.0), (1401, 0.0), (1660, 2.5 * 60 / 400), (2000, 2.5),
                      (1000, -2.5), (1300, -2.5 * 100 / 400)]:
        v.overrides[3] = (thr, sim.clock())
        assert v.climb_command() == pytest.approx(want), thr


def test_hop_by_hand_climbs_holds_and_lands():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    assert 0.4 < sim.vehicle.z < 1.0
    gcs(sim, 0.5, throttle=1500)  # the centred stick reaches the FC within one override gap (D-radio-1)
    z = sim.vehicle.z
    gcs(sim, 2.5, throttle=1500)
    assert abs(sim.vehicle.z - z) < 0.15  # holds (baro drift is slow)
    sim.link.set_mode(MODE_LAND)
    gcs(sim, 6.0, throttle=1000)
    assert sim.vehicle.landed and not sim.vehicle.armed
    assert any("Disarming: landed" in e for _, e in sim.vehicle.events)


def test_land_disarms_with_the_stick_centred():
    """A12, settled in SITL (probes.py a12): LAND disarms after touchdown without the stick at minimum."""
    sim = Sim(pilot=ScriptedPilot(authority=True, lower_throttle_on_touchdown=False))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    sim.link.set_mode(MODE_LAND)
    gcs(sim, 6.0, throttle=1500)  # centred, not minimum
    assert sim.vehicle.landed and not sim.vehicle.armed


def test_land_disarm_with_the_stricter_docs_reading():
    """The option keeps the docs' reading ("if the pilot's throttle is at minimum") for tests that want it."""
    sim = Sim(pilot=ScriptedPilot(authority=True, lower_throttle_on_touchdown=False))
    sim.vehicle.land_disarm_needs_min_throttle = True
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    sim.link.set_mode(MODE_LAND)
    gcs(sim, 6.0, throttle=1500)
    assert sim.vehicle.landed and sim.vehicle.armed
    gcs(sim, 1.5, throttle=1000)
    assert not sim.vehicle.armed


def test_land_lets_the_pilot_steer():
    sim = Sim(pilot=ScriptedPilot(authority=True, correct_drift=False))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    sim.link.set_mode(MODE_LAND)
    sim.pilot.roll = 1700
    gcs(sim, 1.0, throttle=1000)
    assert sim.vehicle.y > 0.5


def test_override_times_out_back_to_pilot_stick():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    gcs(sim, 1.0, throttle=1660)
    t_last = sim.vehicle.overrides[3][1]  # the last override message the FC got (they are spaced, D-radio-1)
    for _ in range(100):  # 2 s with no override messages (but heartbeats continue)
        sim.step()
        if not sim.vehicle.override_active(3):
            break
    assert sim.clock() - t_last == pytest.approx(DEFAULT.expected_rc_override_time_s, abs=0.05)
    assert sim.vehicle.effective(3) == 1500  # the pilot's centred stick


def test_overrides_ignored_with_authority_off():
    sim = Sim(pilot=ScriptedPilot(authority=False))
    gcs(sim, 0.5, throttle=1660)
    assert not sim.vehicle.override_active(3) and sim.vehicle.effective(3) == 1500
    sim.pilot.authority = True
    gcs(sim, DEFAULT.override_min_gap_s + 0.05, throttle=1660)  # the next spaced override is accepted
    assert sim.vehicle.effective(3) == 1660
    sim.pilot.authority = False
    sim.step()
    assert sim.vehicle.effective(3) == 1500 and not sim.vehicle.overrides  # dropped at once


def test_overrides_from_another_sysid_rejected():
    from flight.link import MavLink
    from flight.transport import InProcessTransport
    sim = Sim(pilot=ScriptedPilot(authority=True))
    rogue = MavLink(sim.link_end, DEFAULT.with_(gcs_system_id=200), sim.clock)
    rogue.send_throttle(1900)
    sim.step()
    assert sim.vehicle.rejected_overrides == 1 and sim.vehicle.effective(3) == 1500


def test_gcs_failsafe_lands_after_heartbeat_loss():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    lost_at = sim.clock()
    sim.kill_supervisor()  # link stops: no heartbeats, no overrides
    sim.run(10.0, until=lambda s: s.vehicle.mode == MODE_LAND)
    assert sim.vehicle.gcs_failsafe
    assert sim.clock() - lost_at == pytest.approx(2.0, abs=0.1)
    sim.run(10.0, until=lambda s: not s.vehicle.armed)
    assert sim.vehicle.landed and not sim.vehicle.armed


def test_gcs_failsafe_inactive_if_no_gcs_ever_seen():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    sim.link.heartbeat_enabled = False
    sim.vehicle.request_arm(True, source="test")
    sim.run(6.0)
    assert not sim.vehicle.gcs_failsafe


def test_radio_failsafe_lands():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    t0 = sim.clock()
    sim.pilot.radio_ok = False
    gcs(sim, 1.5, throttle=1500)  # the link spaces overrides past RC_FS_TIMEOUT (D-radio-1)
    fs = [t for t, e in sim.vehicle.events if e == "Radio Failsafe" and t >= t0]
    assert fs and fs[0] - t0 <= DEFAULT.override_min_gap_s + DEFAULT.expected_rc_fs_timeout_s + 0.1
    assert sim.vehicle.mode == MODE_LAND
    t = sim.link.telemetry()
    assert t.radio_failsafe_text_age is not None and t.radio_failsafe_text_age < 1.0
    # ArduPilot keeps streaming RC_CHANNELS with the receiver's held values (it doesn't go stale)
    assert t.rc_age is not None and t.rc_age < 0.2


def test_steady_overrides_hide_a_lost_radio():
    """The ArduPilot behaviour SITL found (A25): every override message counts as fresh RC input,
    so overrides closer together than RC_FS_TIMEOUT keep the radio failsafe from ever firing."""
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    sim.pilot.radio_ok = False
    chans = [0] * 2 + [1500] + [0] * 5 + [0] * 10
    for _ in range(int(round(2.0 / sim.dt))):  # 20 Hz overrides, straight past the link's spacing
        sim.link.mav.rc_channels_override_send(1, 1, *chans)
        sim.step()
    assert not any(e == "Radio Failsafe" for _, e in sim.vehicle.events)
    assert sim.vehicle.mode == MODE_ALT_HOLD and sim.link.telemetry().rc_receiver_healthy is True


def test_battery_sag_and_voltage_failsafe_raw():
    # raw voltage source: a tired, low pack sags under BATT_LOW_VOLT and the timer runs out
    sim = Sim(pilot=ScriptedPilot(authority=True), battery_soc=0.2, r_internal=0.12,
              params={"BATT_FS_VOLTSRC": 0, "BATT_ARM_VOLT": 0})  # start low on purpose: arming check off here
    rest = sim.vehicle.volts
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    assert sim.vehicle.volts < rest - 4.0  # ~42 A x 0.12 ohm
    assert sim.vehicle.mah_used > 10
    gcs(sim, 7.0, throttle=1500)
    assert sim.vehicle.battery_failsafe and sim.vehicle.mode == MODE_LAND


def test_sag_compensated_voltage_ignores_load_sag():
    # FS_VOLTSRC 1 (proposed): the same sag doesn't trip ArduPilot's voltage failsafe on a charged pack
    sim = Sim(pilot=ScriptedPilot(authority=True), battery_soc=0.95, r_internal=0.12)
    arm(sim)
    gcs(sim, 8.0, throttle=1660)
    assert sim.vehicle.volts / 6 < 3.5 and sim.vehicle.resting_estimate() / 6 > 4.0
    assert not sim.vehicle.battery_failsafe


def test_capacity_failsafe_is_immediate():
    sim = Sim(pilot=ScriptedPilot(authority=True), mah_used=3800.0,  # 1400 mAh left, BATT_LOW_MAH 1300
              params={"BATT_ARM_MAH": 0})  # starts below the arming capacity on purpose
    arm(sim)
    gcs(sim, 1.0, throttle=1660)
    assert not sim.vehicle.battery_failsafe
    sim.vehicle.mah_used = 3905.0  # 1295 left
    gcs(sim, 0.1, throttle=1660)
    assert sim.vehicle.battery_failsafe and sim.vehicle.battery_failsafe_level == "low"
    assert sim.vehicle.mode == MODE_LAND


def test_lipo_curve_and_current_reported():
    sim = Sim(battery_soc=1.0)
    assert sim.vehicle.volts == pytest.approx(25.2 - 0.5 * 0.025, abs=0.05)
    sim.run(1.0)
    t = sim.link.telemetry()
    assert t.battery_current_a == pytest.approx(0.5, abs=0.01)


@pytest.mark.parametrize("kw, words", [
    ({"battery_soc": 0.5}, "minimum arming voltage"),       # 3.84 V/cell resting < BATT_ARM_VOLT 24.0
    ({"mah_used": 3600.0}, "minimum arming capacity"),      # 1600 left < BATT_ARM_MAH 1700
])
def test_arming_refused_on_a_tired_pack(kw, words):
    sim = Sim(pilot=ScriptedPilot(authority=True), **kw)
    gcs(sim, 0.6, throttle=1000)
    assert not sim.vehicle.request_arm(True, source="test")
    assert any(words in e for _, e in sim.vehicle.events)


def test_altitude_fence():
    # avoidance off: this checks the breach action itself (with avoidance on it never gets there)
    sim = Sim(pilot=ScriptedPilot(authority=True), params={"FENCE_ALT_MAX": 1.0, "AVOID_ENABLE": 0})
    arm(sim)
    sim.run  # noqa
    gcs(sim, 5.0, throttle=1800)
    assert sim.vehicle.fence_breached and sim.vehicle.mode == MODE_LAND


def test_disarm_in_flight_refused():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    sim.link.disarm()
    gcs(sim, 0.2, throttle=1500)
    assert sim.vehicle.armed and "Disarm refused: flying" in sim.link.telemetry().status_texts


def test_flight_termination_unsupported_without_afs():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    sim.link.flight_termination(i_understand_the_drone_will_fall=True)
    sim.step()
    assert sim.vehicle.armed and sim.link.acks[-1][2] == mavlink.MAV_RESULT_UNSUPPORTED


def test_baro_noise_and_drift():
    sim = Sim()
    sim.link.request_streams()
    gcs(sim, 1.0)
    samples = []
    for _ in range(50):
        gcs(sim, 0.1)
        samples.append(sim.vehicle.baro_alt)
    spread = max(samples) - min(samples)
    assert 0.02 < spread < 0.3
    assert sim.vehicle.baro_drift > 0


def test_gps_on_and_wind_drift():
    sim = Sim(gps=True, wind_mps=(1.0, 0.0), pilot=ScriptedPilot(authority=True, correct_drift=False))
    arm(sim)
    gcs(sim, 4.0, throttle=1660)
    t = sim.link.telemetry()
    assert t.gps_fix_type == 3 and t.gps_satellites == 12
    assert sim.vehicle.distance_from_takeoff() > 1.5


def test_pilot_corrects_drift():
    sim = Sim(wind_mps=(1.0, 0.5), pilot=ScriptedPilot(authority=True, correct_drift=True))
    arm(sim)
    gcs(sim, 6.0, throttle=1600)
    assert sim.vehicle.distance_from_takeoff() < 0.5


def test_pilot_mode_switch_and_scripted_events():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    sim.pilot.at(sim.clock() + 0.5, "mode to STABILIZE", lambda p: setattr(p, "mode", MODE_STABILIZE))
    gcs(sim, 1.0)
    assert sim.vehicle.mode == MODE_STABILIZE
    assert sim.vehicle.mode_changes[-1][2] == "pilot mode switch"


def test_kill_switch_in_flight_drops_it():
    sim = Sim(pilot=ScriptedPilot(authority=True))
    arm(sim)
    gcs(sim, 2.0, throttle=1660)
    sim.pilot.kill = True
    gcs(sim, 2.0, throttle=1500)
    assert sim.vehicle.landed and sim.vehicle.impact_speeds


def test_param_read_and_no_writes_seen():
    sim = Sim()
    sim.link.request_params(["FS_GCS_ENABLE", "RC_OVERRIDE_TIME"])
    gcs(sim, 0.1)
    assert sim.link.params == {"FS_GCS_ENABLE": 5.0, "RC_OVERRIDE_TIME": 1.0}
    assert sim.vehicle.param_set_attempts == []


def test_fence_avoidance_stops_climb_at_alt_max_minus_margin():
    """Real 4.7.3 behaviour found in SITL: AC_Avoid caps climbs at FENCE_ALT_MAX - FENCE_MARGIN."""
    sim = Sim(pilot=ScriptedPilot(authority=True), params={"FENCE_MARGIN": 2.0})
    arm(sim)
    gcs(sim, 6.0, throttle=1800)
    assert sim.vehicle.max_z < 0.3  # 2 m fence - 2 m margin: no climb
    sim = Sim(pilot=ScriptedPilot(authority=True))  # FENCE_MARGIN 1.0 (safety list)
    arm(sim)
    gcs(sim, 10.0, throttle=1800)
    assert 0.8 < sim.vehicle.max_z < 1.15 and not sim.vehicle.fence_breached


def test_gcs_failsafe_continues_in_althold_with_fs_options_16():
    """ArduCopter 4.7.3 default FS_OPTIONS=16 (seen in SITL): the GCS failsafe doesn't land in AltHold."""
    for opts, lands in ((16, False), (0, True)):
        sim = Sim(pilot=ScriptedPilot(authority=True), params={"FS_OPTIONS": opts})
        arm(sim)
        gcs(sim, 3.0, throttle=1660)
        sim.kill_supervisor()
        sim.run(4.0)
        assert sim.vehicle.gcs_failsafe and (sim.vehicle.mode == MODE_LAND) == lands, opts
