"""The cross (D-cross-1): fly forward over an obstacle in the pilot's LOITER, then land.

Unit tests for the pure pieces (config, envelope) and end-to-end runs on the fake vehicle (flight/scenarios.py).
"""

import math

import pytest

from flight import envelope as E
from flight import scenarios as S
from flight.config import DEFAULT, MODE_ALT_HOLD, MODE_LOITER
from flight.link import MavLink, OverrideRefused
from flight.sim import Sim
from flight.supervisor import State
from flight.telemetry import Telemetry
from flight.clock import SimClock
from flight.transport import InProcessTransport

CROSS = DEFAULT.with_(cross_enabled=True)
HOME = (37.43, -122.17)
PARAMS = {"RCMAP_PITCH": 2, "RC2_TRIM": 1513, "RC2_REVERSED": 1, "FENCE_ENABLE": 1, "FENCE_ALT_MAX": 2.5,
          "FENCE_MARGIN": 1.0}


def gps_t(**kw):
    base = dict(now=0.0, mode=MODE_LOITER, yaw_rad=0.0, gps_fix_type=3, gps_satellites=12, gps_hdop=0.9,
                gps_lat_deg=HOME[0], gps_lon_deg=HOME[1], gps_age=0.1)
    base.update(kw)
    return Telemetry(**base)


def moved(north_m, east_m, **kw):
    lat = HOME[0] + math.degrees(north_m / E.EARTH_R_M)
    lon = HOME[1] + math.degrees(east_m / (E.EARTH_R_M * math.cos(math.radians(HOME[0]))))
    return gps_t(gps_lat_deg=lat, gps_lon_deg=lon, **kw)


# ------------------------------------------------------------------ config and link
def test_pitch_is_not_overridable_unless_crossing_is_enabled():
    assert DEFAULT.override_channels_allowed == (3,)
    assert CROSS.override_channels_allowed == (3, 2)
    link = MavLink(InProcessTransport.pair()[0], DEFAULT, SimClock())
    with pytest.raises(OverrideRefused):
        link.send_sticks(1500, 1600)


def test_config_refuses_a_fast_or_unbounded_cross():
    for bad in ({"cross_pitch_step_pwm": 300}, {"cross_max_distance_m": 50.0}, {"cross_heights_m": (1.5,)},
                {"pitch_channel": 3}, {"cross_brake_lead_m": 5.0}):
        with pytest.raises(ValueError):
            CROSS.with_(**bad).validate()


# ------------------------------------------------------------------ envelope
@pytest.mark.parametrize("reversed_, expect", [(1, 1613), (0, 1413)])
def test_forward_follows_the_pitch_channel_reversal(reversed_, expect):
    """ArduPilot: negative pitch input is nose down (forward); RC2_REVERSED flips which side of trim that is."""
    assert E.pitch_forward_pwm({**PARAMS, "RC2_REVERSED": reversed_}, CROSS) == expect


def test_forward_unknown_without_trim_or_reversal():
    assert E.pitch_forward_pwm({"RC2_TRIM": 1500}, CROSS) is None
    assert E.pitch_forward_pwm({"RC2_REVERSED": 1}, CROSS) is None


@pytest.mark.parametrize("heading_deg, north, east, along, off", [
    (0, 5, 0, 5, 0), (0, 0, 2, 0, 2), (90, 0, 5, 5, 0), (90, 2, 0, 0, -2), (180, -3, 0, 3, 0), (45, 1, 1, 1.414, 0)])
def test_progress_along_the_heading(heading_deg, north, east, along, off):
    a, c = E.cross_progress(moved(north, east), HOME, math.radians(heading_deg))
    assert a == pytest.approx(along, abs=0.01) and c == pytest.approx(off, abs=0.01)


def test_line_check():
    h = 0.0
    assert E.check_cross_track(moved(4, 0.5), CROSS, HOME, h, 9.0) is None
    assert "right of the cross line" in E.check_cross_track(moved(4, 2.5), CROSS, HOME, h, 9.0)
    assert "left of the cross line" in E.check_cross_track(moved(4, -2.5), CROSS, HOME, h, 9.0)
    assert "past the 9 m crossing" in E.check_cross_track(moved(11.5, 0), CROSS, HOME, h, 9.0)
    assert "behind the start" in E.check_cross_track(moved(-2.5, 0), CROSS, HOME, h, 9.0)
    assert "GPS no longer healthy" in E.check_cross_track(moved(4, 0, gps_satellites=5), CROSS, HOME, h, 9.0)


def test_request_bounds():
    assert "not enabled" in E.check_cross_request(9.0, 1.0, DEFAULT)
    assert E.check_cross_request(9.0, 1.0, CROSS) is None
    assert "height" in E.check_cross_request(9.0, 0.7, CROSS)
    assert "distance" in E.check_cross_request(13.0, 1.0, CROSS)
    assert "distance" in E.check_cross_request(1.0, 1.0, CROSS)


def test_cross_preflight():
    assert E.cross_preflight_reasons(gps_t(), CROSS, PARAMS, 1.0) == []
    r = E.cross_preflight_reasons(gps_t(mode=MODE_ALT_HOLD, gps_satellites=4, yaw_rad=None), CROSS,
                                  {**PARAMS, "FENCE_ALT_MAX": 2.0}, 1.0)
    text = " | ".join(r)
    for want in ("LOITER only", "healthy GPS", "no heading", "raise FENCE_ALT_MAX"):
        assert want in text, text
    assert "not read yet" in " ".join(E.cross_preflight_reasons(gps_t(), CROSS, {"FENCE_ENABLE": 0}, 1.0))
    assert E.cross_preflight_reasons(gps_t(), CROSS, {**PARAMS, "FENCE_ENABLE": 0, "FENCE_ALT_MAX": 1.0}, 1.0) == []


# ------------------------------------------------------------------ supervisor (fake vehicle)
def test_a_hop_service_refuses_a_cross():
    sim = S.build(True, pilot=S.ScriptedPilot(authority=False, mode=MODE_LOITER))
    reply = sim.supervisor.request_cross(9.0, 1.0)
    assert not reply.ok and "--cross" in reply.message


def test_land_request_during_cruise_lands():
    sim = S.build_cross(True)
    S.request_cross_and_hand_over(sim)
    assert S.run_to_state(sim, State.CRUISE), sim.supervisor.status()
    sim.run(2.0)
    assert sim.supervisor.status()["hop"]["mission"] == "cross"
    assert sim.supervisor.request_land().ok
    assert sim.supervisor.state == State.LANDING
    S.settle(sim)
    assert not sim.vehicle.armed and sim.vehicle.landed and S._along(sim) < 5.0


def test_mode_switch_moved_mid_cruise_is_a_takeover():
    sim = S.build_cross(True)
    S.request_cross_and_hand_over(sim)
    assert S.run_to_state(sim, State.CRUISE), sim.supervisor.status()
    sim.run(1.0)
    sim.pilot.mode = MODE_ALT_HOLD
    sim.run(0.5)
    assert sim.supervisor.state == State.PASSIVE and "mode switch" in sim.supervisor.passive_reason


@pytest.mark.parametrize("scenario", [S.cross_fountain, S.cross_heading_east, S.cross_authority_off,
                                      S.cross_compass_off, S.cross_fence_too_low, S.cross_not_loiter,
                                      S.cross_gps_lost])
def test_cross_scenarios(scenario):
    for gps in getattr(scenario, "gps_settings", (False, True)):
        out = scenario(gps)
        assert out.passed, (out.name, gps, {k: v for k, v in out.checks.items() if not v}, out.summary,
                            "\n".join(out.timeline[-25:]))
