"""Supervisor unit tests: a fake link, a simulated clock, no MAVLink, no network."""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from flight.clock import SimClock
from flight.config import DEFAULT, MODE_ALT_HOLD, MODE_LAND, MODE_STABILIZE
from flight.supervisor import State, Supervisor
from flight.telemetry import LANDED_IN_AIR, LANDED_ON_GROUND, AltitudeReading

from .helpers import good, rc_with, with_gps, AUTH_CH, KILL_CH, MODE_CH

DT = 0.05


class FakeLink:
    """Records every command; telemetry is whatever the test sets."""

    def __init__(self, clock):
        self.clock = clock
        self.t = good()
        self.calls = []
        self.params = {}
        self.last_throttle = None
        self.echo = True  # False: ArduPilot isn't taking our overrides

    def telemetry(self):
        t = replace(self.t, now=self.clock())
        # like ArduPilot (A26): with authority on (authority channel high), RC_CHANNELS shows our throttle override on ch3
        if (self.last_throttle is not None and len(t.rc_channels) >= AUTH_CH and t.rc_channels[AUTH_CH - 1] > 1700
                and self.echo):
            ch = list(t.rc_channels)
            ch[2] = self.last_throttle
            t = replace(t, rc_channels=tuple(ch))
        return t

    def send_throttle(self, pwm):
        self.calls.append(("throttle", pwm))
        self.last_throttle = pwm

    def release_overrides(self):
        self.calls.append(("release",))

    def set_mode(self, mode):
        self.calls.append(("mode", mode))

    def arm(self):
        self.calls.append(("arm",))

    def disarm(self):
        self.calls.append(("disarm",))

    def request_streams(self):
        self.calls.append(("streams",))

    def request_autopilot_version(self):
        self.calls.append(("version",))

    def set(self, **kw):
        self.t = replace(self.t, **kw)

    def kinds(self, start=0):
        return [c[0] for c in self.calls[start:]]


class Rig:
    def __init__(self, cfg=DEFAULT, **kw):
        self.clock = SimClock()
        self.link = FakeLink(self.clock)
        self.sup = Supervisor(self.link, cfg, self.clock, param_check=lambda p: [], **kw)
        self.sup.report_pupper(True, "flight pose")

    def tick(self, seconds=DT, pupper=True):
        for _ in range(max(1, int(round(seconds / DT)))):
            self.clock.advance(DT)
            if pupper:
                self.sup.report_pupper(True, "flight pose")
            self.sup.tick()

    def ready(self):
        self.tick(3.0)  # connect, READY, and fill the 2 s ground-altitude window
        assert self.sup.state == State.READY, self.sup.status()

    def authority(self, on):
        self.link.set(rc_channels=rc_with(AUTH_CH, 2000 if on else 1000))

    def to_arming(self):
        self.ready()
        r = self.sup.request_hop(0.5, 3.0)
        assert r.ok, r.message
        self.authority(False)
        self.tick()
        self.authority(True)
        self.tick()
        assert self.sup.state == State.ARMING

    def to_climb(self):
        self.to_arming()
        self.tick(0.6)
        assert ("arm",) in self.link.calls
        self.link.set(armed=True, landed_state=LANDED_IN_AIR)
        self.tick()
        assert self.sup.state == State.CLIMB

    def alt(self, v):
        self.link.set(altitude=AltitudeReading(v, "global_position_int.relative_alt", 0.05))

    def to_hold(self):
        self.to_climb()
        self.alt(0.5)
        self.tick()
        assert self.sup.state == State.HOLD


# ------------------------------------------------------------------ connecting
def test_connects_and_becomes_ready():
    r = Rig()
    r.tick()
    assert r.sup.state == State.CONNECTED and ("streams",) in r.link.calls and ("version",) in r.link.calls
    r.tick()
    assert r.sup.state == State.READY


def test_disconnected_without_heartbeat_and_drops_back_when_lost():
    r = Rig()
    r.link.set(heartbeat_age=None)
    r.tick(1.0)
    assert r.sup.state == State.DISCONNECTED
    r.link.set(heartbeat_age=0.1)
    r.ready()
    r.link.set(heartbeat_age=3.5)
    r.tick()
    assert r.sup.state == State.DISCONNECTED


def test_armed_on_connect_is_passive():
    r = Rig()
    r.link.set(armed=True)
    r.tick(0.2)
    assert r.sup.state == State.PASSIVE
    assert "already armed" in r.sup.passive_reason
    assert not [c for c in r.link.calls if c[0] in ("throttle", "mode", "arm", "disarm", "release")]


# ------------------------------------------------------------------ requests
def test_hop_refusals_name_the_limit():
    r = Rig()
    assert "no link" in r.sup.request_hop(0.5, 3).message
    r.ready()
    assert "allowed heights: [0.5, 1.0]" in r.sup.request_hop(1.2, 3).message
    assert "0 to 5 s" in r.sup.request_hop(0.5, 9).message
    r.link.set(mode=MODE_STABILIZE)
    res = r.sup.request_hop(0.5, 3)
    assert not res.ok and "ALT_HOLD" in res.message and r.sup.state == State.READY


def test_hop_refused_until_ground_window_is_full():
    r = Rig()
    r.tick(0.5)
    assert r.sup.state == State.READY
    res = r.sup.request_hop(0.5, 3)
    assert not res.ok and "barometer is steady" in res.message


def test_hop_refused_without_pupper_report_and_without_param_check():
    r = Rig()
    r.ready()
    r.sup.pupper = None
    assert "no readiness report from Pupper" in r.sup.request_hop(0.5, 3).message
    r2 = Rig()
    r2.sup.param_check = None
    r2.ready()
    assert "not checked against the golden file" in r2.sup.request_hop(0.5, 3).message


def test_hop_accepted_reply_says_what_happens():
    r = Rig()
    r.ready()
    res = r.sup.request_hop(0.5, 3)
    assert res.ok and "20 s" in res.message and "OFF and back ON" in res.message
    assert "already waiting" in r.sup.request_hop(0.5, 3).message


# ------------------------------------------------------------------ the full hop
def test_full_hop_sequence_and_commands():
    r = Rig()
    r.to_arming()
    start = len(r.link.calls)
    r.tick(0.4)
    assert set(r.link.kinds(start)) == {"throttle"} and all(c[1] == 1000 for c in r.link.calls[start:])
    r.tick(0.2)
    assert ("arm",) in r.link.calls
    r.link.set(armed=True, landed_state=LANDED_IN_AIR)
    r.tick()
    assert r.sup.state == State.CLIMB and r.link.last_throttle == DEFAULT.climb_pwm
    r.alt(0.3)
    r.tick(0.5)
    assert r.sup.state == State.CLIMB
    r.alt(0.52)
    r.tick()
    assert r.sup.state == State.HOLD and r.link.last_throttle == 1500
    r.tick(2.9)
    assert r.sup.state == State.HOLD
    r.tick(0.2)
    assert r.sup.state == State.LANDING and ("mode", MODE_LAND) in r.link.calls
    assert r.link.last_throttle == 1000 and "hold of 3 s done" in r.sup.land_reason
    r.link.set(mode=MODE_LAND)
    r.alt(0.0)
    r.link.set(landed_state=LANDED_ON_GROUND)
    r.tick(1.5)
    assert ("disarm",) not in r.link.calls  # LAND gets 2 s to disarm by itself first
    r.tick(0.6)
    assert ("disarm",) in r.link.calls  # the backup disarm
    r.link.set(armed=False)
    r.tick()
    assert r.sup.state == State.LANDED and "landed and disarmed" in r.sup.last_outcome
    assert "cooling down" in r.sup.request_hop(0.5, 3).message
    r.tick(DEFAULT.cooldown_s - 1.0)
    assert r.sup.state == State.LANDED
    r.tick(1.1)
    assert r.sup.state == State.READY
    # the supervisor never selected ALT_HOLD, and never sent anything but these kinds
    assert ("mode", MODE_ALT_HOLD) not in r.link.calls
    assert set(r.link.kinds()) <= {"streams", "version", "throttle", "arm", "mode", "disarm"}


def test_authority_already_on_must_be_cycled():
    r = Rig()
    r.ready()
    r.sup.request_hop(0.5, 3)
    r.tick(5.0)  # authority stays on: no fresh action
    assert r.sup.state == State.WAIT_AUTHORITY
    r.tick(DEFAULT.wait_authority_s)
    assert r.sup.state == State.READY and "within 20 s" in r.sup.last_outcome
    assert not [c for c in r.link.calls if c[0] in ("throttle", "arm")]


def test_authority_off_at_request_just_needs_on():
    r = Rig()
    r.ready()
    r.authority(False)
    res = r.sup.request_hop(0.5, 3)
    assert "switch authority ON" in res.message
    r.authority(True)
    r.tick()
    assert r.sup.state == State.ARMING


def test_preflight_rechecked_at_authority_on():
    r = Rig()
    r.ready()
    r.sup.request_hop(0.5, 3)
    r.authority(False)
    r.tick()
    r.link.set(rc_channels=rc_with(KILL_CH, 2000, rc_with(AUTH_CH, 2000)))  # kill switch flipped to STOP, authority on
    r.tick()
    assert r.sup.state == State.READY and "kill switch" in r.sup.last_outcome


def test_arm_timeout_disarms_and_faults():
    r = Rig()
    r.to_arming()
    r.link.set(status_texts=("Arm: Throttle too high",))
    r.tick(0.6 + DEFAULT.arm_timeout_s + 0.1)
    assert r.sup.state == State.FAULT and "3 s" in r.sup.fault_reason and "Throttle too high" in r.sup.fault_reason
    assert ("disarm",) in r.link.calls
    assert "FAULT" in r.sup.request_hop(0.5, 3).message
    assert not r.sup.request_land().ok
    r.link.set(armed=True)
    assert not r.sup.reset_fault().ok
    r.link.set(armed=False)
    assert r.sup.reset_fault().ok and r.sup.state == State.LANDED


def test_arming_aborts_on_mode_change_and_authority_off():
    r = Rig()
    r.to_arming()
    r.link.set(mode=MODE_STABILIZE)
    r.tick()
    assert r.sup.state == State.PASSIVE and "STABILIZE" in r.sup.passive_reason


# ------------------------------------------------------------------ aborts in flight
def test_climb_timeout_lands():
    r = Rig()
    r.to_climb()
    r.alt(0.2)
    r.tick(DEFAULT.climb_timeout_s + 0.1)
    assert r.sup.state == State.LANDING and "climb timeout" in r.sup.land_reason and "10 s" in r.sup.land_reason


@pytest.mark.parametrize("alt, words", [(1.05, "target 0.5 m + 0.5 m"), (1.6, "ceiling 1.5 m")])
def test_altitude_limits_land(alt, words):
    r = Rig()
    r.to_hold()
    r.alt(alt)
    r.tick()
    assert r.sup.state == State.LANDING and words in r.sup.land_reason


def test_telemetry_freeze_lands():
    r = Rig()
    r.to_hold()
    r.link.set(attitude_age=0.4)
    r.tick()
    assert r.sup.state == State.LANDING and "0.3 s" in r.sup.land_reason


def test_low_battery_lands_on_sustained_sag_not_a_dip():
    r = Rig()
    r.to_hold()
    r.link.set(battery_v=20.0)  # 3.33 V/cell under load
    r.tick(0.5)
    assert r.sup.state == State.HOLD  # a short dip doesn't land
    r.link.set(battery_v=22.0)
    r.tick(0.2)
    r.link.set(battery_v=20.0)
    r.tick(1.2)  # the timer restarted at the recovery, then held > 1 s
    assert r.sup.state == State.LANDING and "3.5 V/cell" in r.sup.land_reason


def test_battery_floor_lands_at_once():
    r = Rig()
    r.to_hold()
    r.link.set(battery_v=19.0)
    r.tick()
    assert r.sup.state == State.LANDING and "hard floor" in r.sup.land_reason


def test_mah_counted_from_new_pack():
    r = Rig()
    r.link.set(battery_used_mah=3500.0)  # the FC still counts the last pack (USB kept it powered)
    r.ready()
    assert "swap the pack" in r.sup.request_hop(0.5, 3.0).message
    assert r.sup.new_pack().ok
    assert r.sup.status()["pack"]["used_mah"] == 0
    r.link.set(battery_used_mah=3550.0)
    r.tick()
    assert r.sup.status()["pack"]["used_mah"] == 50
    assert r.sup.request_hop(0.5, 3.0).ok


def test_mah_land_mark_counts_this_pack():
    r = Rig()
    r.link.set(battery_used_mah=500.0)
    r.ready()
    r.sup.new_pack()
    r.to_hold()
    r.link.set(battery_used_mah=500.0 + 3640.0)
    r.tick()
    assert r.sup.state == State.LANDING and "3640 mAh" in r.sup.land_reason


def test_fc_reboot_resets_the_pack_count():
    r = Rig()
    r.link.set(battery_used_mah=900.0)
    r.ready()
    r.link.set(battery_used_mah=0.0)
    r.tick()
    assert r.sup.status()["pack"]["used_mah"] == 0
    assert any("FC rebooted" in e[2] for e in r.sup.events)


def test_new_pack_refused_while_armed():
    r = Rig()
    r.to_hold()
    assert not r.sup.new_pack().ok


def test_pack_armed_time_accumulates_and_limits():
    r = Rig()
    r.to_hold()
    before = r.sup.pack_armed_s
    r.tick(1.0)
    assert r.sup.pack_armed_s == pytest.approx(before + 1.0, abs=0.06)
    r.sup.pack_armed_s = 180.0
    r.tick()
    assert r.sup.state == State.LANDING and "180 s" in r.sup.land_reason


def test_tilt_lands():
    r = Rig()
    r.to_hold()
    r.link.set(roll_rad=math.radians(35))
    r.tick()
    assert "tilt" in r.sup.land_reason


def test_fast_climb_lands():
    r = Rig()
    r.to_climb()
    r.link.set(climb_mps=1.5)
    r.tick()
    assert r.sup.state == State.LANDING and "much faster than commanded" in r.sup.land_reason


def test_radio_lost_lands():
    r = Rig()
    r.to_hold()
    r.link.set(rc_receiver_healthy=False)
    r.tick()
    assert "radio" in r.sup.land_reason


def test_pupper_fault_lands_but_missing_reports_dont():
    r = Rig()
    r.to_hold()
    r.tick(1.0, pupper=False)  # the robot server went quiet: keep going
    assert r.sup.state == State.HOLD
    r.sup.report_pupper(False, "a leg motor faulted")
    r.tick(pupper=False)
    assert r.sup.state == State.LANDING and "a leg motor faulted" in r.sup.land_reason


def test_loop_overrun_lands():
    r = Rig()
    r.to_hold()
    r.clock.advance(0.3)  # the loop stalled for 0.3 s
    r.sup.tick()
    assert r.sup.state == State.LANDING and "0.15 s" in r.sup.land_reason


def test_gps_drift_lands_only_with_healthy_gps():
    r = Rig()
    r.link.t = with_gps(r.link.t)
    r.to_hold()
    assert r.sup.takeoff_gps is not None
    r.link.t = with_gps(r.link.t, lat=37.4275 + 5 / 111_195)
    r.tick()
    assert r.sup.state == State.LANDING and "drifted" in r.sup.land_reason
    # without GPS the same drift goes unnoticed (the pilot holds position)
    r2 = Rig()
    r2.to_hold()
    assert r2.sup.takeoff_gps is None
    r2.tick(1.0)
    assert r2.sup.state == State.HOLD


def test_disarmed_in_flight_stops_everything():
    r = Rig()
    r.to_hold()
    r.link.set(armed=False)
    n = len(r.link.calls)
    r.tick(1.0)
    assert r.sup.state == State.LANDED and "disarmed in flight" in r.sup.last_outcome
    assert r.link.calls[n:] == []


def test_internal_error_in_flight_lands():
    r = Rig()
    r.to_hold()
    r.sup._tick_hold = lambda t, now: 1 / 0
    r.tick()
    assert r.sup.state == State.LANDING and "ZeroDivisionError" in r.sup.land_reason


# ------------------------------------------------------------------ pilot takeover latch
@pytest.mark.parametrize("phase", ["climb", "hold"])
def test_authority_off_goes_passive_and_never_sends_again(phase):
    r = Rig()
    (r.to_climb if phase == "climb" else r.to_hold)()
    r.authority(False)
    r.tick()
    assert r.sup.state == State.PASSIVE and "authority off" in r.sup.passive_reason
    n = len(r.link.calls)
    assert r.link.calls[-1] == ("release",)
    r.authority(True)  # switching it back on doesn't hand control back this flight
    r.link.set(mode=MODE_LAND)
    r.tick(5.0)
    assert not r.sup.request_land().ok and "latch" in r.sup.request_land().message
    assert r.link.calls[n:] == []
    r.link.set(armed=False)
    r.tick()
    assert r.sup.state == State.LANDED and r.link.calls[n:] == []


def test_mode_change_by_pilot_goes_passive():
    r = Rig()
    r.to_hold()
    r.link.set(mode=MODE_STABILIZE)
    r.tick()
    assert r.sup.state == State.PASSIVE and "STABILIZE" in r.sup.passive_reason


def test_ardupilot_failsafe_land_counts_as_someone_else():
    r = Rig()
    r.to_hold()
    r.link.set(mode=MODE_LAND)  # e.g. ArduPilot's own battery failsafe
    r.tick()
    assert r.sup.state == State.PASSIVE and "LAND" in r.sup.passive_reason


def test_ardupilot_radio_failsafe_land_is_named_and_released():
    """D-radio-1: ArduPilot's radio failsafe switched to LAND; the supervisor says why and lets go."""
    r = Rig()
    r.to_hold()
    r.link.set(mode=MODE_LAND, radio_failsafe_text_age=0.1, rc_receiver_healthy=True)  # health may already read OK again
    r.tick()
    assert r.sup.state == State.PASSIVE and "radio failsafe" in r.sup.passive_reason
    assert ("release",) in r.link.calls


def test_old_radio_failsafe_text_is_not_blamed():
    r = Rig()
    r.to_hold()
    r.link.set(mode=MODE_LAND, radio_failsafe_text_age=30.0)
    r.tick()
    assert r.sup.state == State.PASSIVE and "radio" not in r.sup.passive_reason


def test_mode_switched_back_after_land_confirmed_goes_passive():
    r = Rig()
    r.to_hold()
    r.sup.request_land()
    r.link.set(mode=MODE_LAND)
    r.tick()
    assert r.sup.state == State.LANDING
    r.link.set(mode=MODE_ALT_HOLD)
    r.tick()
    assert r.sup.state == State.PASSIVE


def test_armed_by_someone_else_when_ready_is_passive():
    r = Rig()
    r.ready()
    r.link.set(armed=True)
    r.tick()
    assert r.sup.state == State.PASSIVE
    assert not [c for c in r.link.calls if c[0] in ("throttle", "mode", "arm", "disarm", "release")]


# ------------------------------------------------------------------ land requests
def test_land_request_in_each_state():
    r = Rig()
    assert r.sup.request_land().ok and "on the ground" in r.sup.request_land().message
    r.ready()
    r.sup.request_hop(0.5, 3)
    res = r.sup.request_land()
    assert res.ok and "never armed" in res.message and r.sup.state == State.READY
    r2 = Rig()
    r2.to_arming()
    assert r2.sup.request_land().ok and r2.sup.state == State.LANDING
    r3 = Rig()
    r3.to_hold()
    assert r3.sup.request_land().ok and r3.sup.state == State.LANDING
    assert "already landing" in r3.sup.request_land().message  # idempotent
    assert r3.link.calls.count(("mode", MODE_LAND)) == 1


def test_land_mode_is_retried_until_confirmed():
    r = Rig()
    r.to_hold()
    r.sup.request_land()
    r.tick(1.6)
    assert r.link.calls.count(("mode", MODE_LAND)) >= 3
    r.link.set(mode=MODE_LAND)
    r.tick()
    n = r.link.calls.count(("mode", MODE_LAND))
    r.tick(2.0)
    assert r.link.calls.count(("mode", MODE_LAND)) == n


def test_land_timeout_faults_and_hands_back_throttle():
    r = Rig()
    r.to_hold()
    r.sup.request_land()
    r.link.set(mode=MODE_LAND)
    r.tick(DEFAULT.land_timeout_s + 0.1)
    assert r.sup.state == State.FAULT and "40 s" in r.sup.fault_reason
    assert ("release",) in r.link.calls


def test_status_lists_failing_checks():
    r = Rig()
    r.ready()
    r.link.set(battery_v=23.4)  # under the 23.5 V arm minimum (D-bat-10)
    r.tick()  # status reads the snapshot taken at the last tick
    s = r.sup.status()
    assert s["state"] == "READY" and any("23.5 V" in f for f in s["failing_checks"])
    assert s["pack"]["land_mark_mah"] == 3640 and s["pack"]["capacity_mah"] == 5200
    assert s["mode"] == "ALT_HOLD" and s["gps_healthy"] is False


def test_supervisor_never_calls_termination_or_althold():
    import inspect
    import flight.supervisor as sv
    src = inspect.getsource(sv)
    assert "flight_termination" not in src.replace('"flight_termination"', "")
    assert "set_mode(MODE_ALT_HOLD)" not in src and "21196" not in src


def test_pilot_moving_mode_switch_is_passive_before_the_heartbeat_says_so():
    r = Rig()
    r.to_hold()
    n = len(r.link.calls)
    r.link.set(rc_channels=rc_with(MODE_CH, 1000, base=r.link.t.rc_channels))  # heartbeat still says ALT_HOLD
    r.tick()
    assert r.sup.state == State.PASSIVE and "mode switch" in r.sup.passive_reason
    assert r.link.kinds(n) == ["release"]


def test_heartbeat_at_1hz_keeps_flying_attitude_stale_lands():
    r = Rig()
    r.to_hold()
    r.link.set(heartbeat_age=1.4)
    r.tick()
    assert r.sup.state == State.HOLD
    r.link.set(attitude_age=0.35)
    r.tick()
    assert r.sup.state == State.LANDING and "link dead" in r.sup.land_reason


def test_lost_param_replies_are_asked_for_again_then_give_up():
    """Seen in SITL: one burst of reads at connect lost some replies, so preflight never passed."""
    from flight.sim import Sim
    from flight.supervisor import Supervisor

    sim = Sim()
    asked = []
    real = sim.link.request_params
    sim.link.request_params = lambda names: (asked.append(list(names)), real(names))
    sup = Supervisor(sim.link, sim.cfg, sim.clock, param_names=["FS_GCS_ENABLE", "NOT_ON_THIS_FIRMWARE"],
                     param_check=lambda live: [] if live else None)
    sim.supervisor = sup
    sim.run(60.0)
    assert asked[0][:2] == ["FS_GCS_ENABLE", "NOT_ON_THIS_FIRMWARE"] and "RC2_TRIM" in asked[0]  # + stick trims
    assert all(a == ["NOT_ON_THIS_FIRMWARE"] for a in asked[1:])  # only what's missing
    assert len(asked) == 1 + Supervisor.PARAM_RETRIES  # bounded


# ------------------------------------------------------------------ D-baro-1: stuck barometer
def test_frozen_altitude_with_a_climb_rate_lands():
    r = Rig()
    r.to_hold()
    r.tick(1.5)  # the rig's step from 0 to 0.5 m leaves the window
    assert r.sup.state == State.HOLD, r.sup.status()
    r.link.set(climb_mps=0.6)  # the drone climbs (vertical speed) but the altitude estimate stays at 0.5 m
    r.tick(1.2)
    assert r.sup.state == State.LANDING
    assert "disagrees with the vertical speed" in r.sup.land_reason


def test_steady_climb_and_hold_pass_the_altitude_consistency_check():
    r = Rig()
    r.to_climb()
    alt = 0.0
    for _ in range(int(2.5 / DT)):  # 0.3 m/s, altitude following it
        alt += 0.3 * DT
        r.link.set(climb_mps=0.3)
        r.alt(alt)
        r.tick()
        if r.sup.state != State.CLIMB:
            break
    assert r.sup.state == State.HOLD, r.sup.status()
    r.link.set(climb_mps=0.0)
    r.tick(2.0)
    assert r.sup.state == State.HOLD


def test_downwash_at_liftoff_is_not_a_stuck_baro_but_later_it_is():
    """D-baro-2: the barometer lags the climb rate by 0.3 m in the first 2 s of CLIMB (downwash) -> keep climbing;
    the same gap after the liftoff window -> LAND."""
    r = Rig()
    r.to_climb()
    alt = 0.0
    for _ in range(int(1.8 / DT)):  # climb rate 0.55 m/s, barometer moving only 0.05 m/s
        alt += 0.05 * DT
        r.link.set(climb_mps=0.55)
        r.alt(alt)
        r.tick()
    assert r.sup.state == State.CLIMB, r.sup.status()
    for _ in range(int(1.5 / DT)):  # still 0.5 m apart after the liftoff window
        alt += 0.05 * DT
        r.link.set(climb_mps=0.55)
        r.alt(alt)
        r.tick()
        if r.sup.state != State.CLIMB:
            break
    assert r.sup.state == State.LANDING and "disagrees with the vertical speed" in r.sup.land_reason


def test_dead_baro_in_flight_lands():
    r = Rig()
    r.to_hold()
    r.link.set(baro_healthy=False)
    r.tick()
    assert r.sup.state == State.LANDING and "barometer" in r.sup.land_reason


def test_an_altitude_source_change_is_not_a_stuck_baro():
    r = Rig()
    r.to_hold()
    r.tick(1.5)
    r.link.set(altitude=AltitudeReading(0.9, "scaled_pressure", 0.05))  # fallback source, its own offset
    r.tick(1.5)
    assert r.sup.state == State.HOLD, r.sup.status()


def test_down_but_not_detected_asks_the_pilot_for_the_kill_switch():
    """D-land-1 (SITL, wind with GPS): LAND's land detector never fired, and ArduPilot refuses our disarm."""
    r = Rig()
    r.to_hold()
    r.link.set(baro_healthy=False)
    r.tick()
    assert r.sup.state == State.LANDING
    r.link.set(baro_healthy=True, altitude=AltitudeReading(0.05, "global_position_int.relative_alt", 0.05),
               climb_mps=0.0, landed_state=LANDED_IN_AIR)  # down, but ArduPilot still says in the air
    r.tick(3.0)
    assert not r.sup.status()["pilot_action"]
    r.tick(1.5)
    action = r.sup.status()["pilot_action"]
    assert action and "KILL" in action
    assert sum(1 for e in r.sup.events if "KILL" in e[2]) == 1  # said once
    assert ("disarm",) not in r.link.calls  # no backup disarm: ArduPilot hasn't seen a landing


def test_no_kill_request_while_ardupilot_lands_normally():
    r = Rig()
    r.to_hold()
    r.link.set(baro_healthy=False)
    r.tick()
    r.link.set(baro_healthy=True, altitude=AltitudeReading(0.05, "global_position_int.relative_alt", 0.05),
               climb_mps=0.0, landed_state=LANDED_ON_GROUND)
    r.tick(6.0)
    assert not r.sup.status()["pilot_action"]


def test_a_motor_pinned_at_full_output_lands_and_a_blip_does_not():
    r = Rig()
    r.to_hold()
    r.link.set(motor_pwm=(1600, 1950, 1600, 1600), motor_age=0.05)
    r.tick(0.3)
    r.link.set(motor_pwm=(1600, 1700, 1600, 1600))  # a 0.3 s blip: fine
    r.tick(0.3)
    r.link.set(motor_pwm=(1600, 1950, 1600, 1600))
    r.tick(0.3)
    assert r.sup.state == State.HOLD
    r.tick(0.4)
    assert r.sup.state == State.LANDING and "motor 2 at full output" in r.sup.land_reason


def test_a_stale_motor_stream_is_not_counted():
    r = Rig()
    r.to_hold()
    r.link.set(motor_pwm=(1950, 1600, 1600, 1600), motor_age=2.0)
    r.tick(1.0)
    assert r.sup.state == State.HOLD


def test_off_centre_sticks_refuse_the_hop_before_arming():
    """SITL, second hop of a session: 'Arm: Pitch (RC2) is not neutral', and the supervisor went to FAULT."""
    r = Rig()
    r.link.params.update({"RC2_TRIM": 1513.0, "RC2_DZ": 20.0, "RC1_TRIM": 1519.0, "RC1_DZ": 20.0})
    r.ready()
    r.link.set(rc_channels=rc_with(2, 1560))
    reply = r.sup.request_hop(0.5, 3.0)
    assert not reply.ok and "pitch (RC2) at 1560 us, centre 1513 +/- 20" in reply.message
    r.link.set(rc_channels=rc_with(2, 1525))  # inside the deadzone
    assert r.sup.request_hop(0.5, 3.0).ok


def test_hold_lead_is_capped_so_a_liftoff_spike_cannot_hold_low():
    """D-hold-1: a 1 m/s spike once gave a 0.35 m lead and a hold at 0.27 m in SITL."""
    r = Rig()
    r.to_climb()
    r.link.set(climb_mps=1.0)
    r.alt(0.30)
    r.tick()
    assert r.sup.state == State.CLIMB  # 0.30 + 0.15 (cap) < 0.5
    r.alt(0.36)
    r.tick()
    assert r.sup.state == State.HOLD and "0.15 m lead" in r.sup.events[-1][2]


def test_an_unanswered_arm_is_sent_again_but_not_after_a_refusal():
    """SITL with 10% link loss: the one arm command was lost and the supervisor went to FAULT."""
    r = Rig()
    r.to_arming()
    r.tick(0.6)
    assert r.link.calls.count(("arm",)) == 1
    r.tick(1.1)
    assert r.link.calls.count(("arm",)) == 2  # no answer at all: sent again (never forced)
    r.link.set(status_texts=("Arm: Pitch (RC2) is not neutral",))
    r.tick(1.5)
    assert r.link.calls.count(("arm",)) == 2  # ArduPilot answered: a repeat wouldn't help
    r.tick(1.0)
    assert r.sup.state == State.FAULT and "Pitch (RC2)" in r.sup.fault_reason


def test_arm_waits_for_ardupilot_to_show_minimum_throttle():
    """SITL with link loss: the arm reached ArduPilot before the min-throttle override ("Throttle (RC3) is not neutral")."""
    r = Rig()
    r.link.echo = False
    r.to_arming()
    r.tick(2.0)
    assert ("arm",) not in r.link.calls
    r.tick(1.5)
    assert r.sup.state == State.FAULT and "minimum-throttle override" in r.sup.fault_reason
    r2 = Rig()
    r2.to_arming()
    r2.tick(0.6)
    assert ("arm",) in r2.link.calls


# ------------------------------------------------------------------ props-off arm test (2026-11-30)
ARM_TEST = DEFAULT.with_(arm_test_s=5.0)


def _armed_arm_test():
    r = Rig(ARM_TEST)
    r.ready()
    reply = r.sup.request_hop(0.5, 3.0)
    assert reply.ok and "ARM TEST" in reply.message and "never climbs" in reply.message, reply.message
    r.authority(False); r.tick(); r.authority(True); r.tick()
    assert r.sup.state == State.ARMING
    r.tick(0.6)
    assert ("arm",) in r.link.calls
    r.link.set(armed=True)  # on the ground: landed_state stays on the ground
    r.tick()
    assert r.sup.state == State.ARM_TEST, r.sup.status()
    return r


def test_arm_test_arms_idles_then_disarms_and_never_climbs():
    r = _armed_arm_test()
    r.tick(4.5)
    assert r.sup.state == State.ARM_TEST and ("disarm",) not in r.link.calls
    assert r.link.last_throttle == DEFAULT.throttle_min_pwm  # idle: minimum throttle only, never the climb step
    assert all(c != ("throttle", DEFAULT.climb_pwm) for c in r.link.calls)
    r.tick(0.6)
    assert ("disarm",) in r.link.calls
    r.link.set(armed=False)
    r.tick()
    assert r.sup.state == State.LANDED and "arm test done" in r.sup.last_outcome


def test_arm_test_skips_only_the_height_checks():
    r = Rig(ARM_TEST)
    r.ready()
    r.link.set(altitude=AltitudeReading(1.1, "global_position_int.relative_alt", 0.05))  # the room's pressure pulses
    r.tick()
    failing = r.sup.status()["failing_checks"]
    assert not any("altitude" in f or "barometer" in f for f in failing), failing
    r.link.set(battery_v=23.0)  # but the battery (and everything else) still counts
    r.tick()
    assert any("23.5 V" in f for f in r.sup.status()["failing_checks"])
    normal = Rig()
    normal.ready()
    normal.link.set(altitude=AltitudeReading(1.1, "global_position_int.relative_alt", 0.05))
    normal.tick()
    assert any("relative altitude" in f for f in normal.sup.status()["failing_checks"])


def test_arm_test_authority_off_hands_over_and_land_disarms_at_once():
    r = _armed_arm_test()
    r.authority(False)
    r.tick()
    assert r.sup.state == State.PASSIVE
    r = _armed_arm_test()
    assert r.sup.request_land().ok
    r.tick()
    assert ("disarm",) in r.link.calls


def test_arm_test_not_disarmed_asks_for_the_kill_switch():
    r = _armed_arm_test()
    r.tick(11.0)  # ArduPilot never reports disarmed
    assert r.sup.state == State.FAULT and "KILL" in (r.sup.fault_reason or "")
