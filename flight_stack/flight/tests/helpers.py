"""Shared test helpers: a telemetry snapshot where every check passes."""

from __future__ import annotations

from dataclasses import replace

from flight.config import DEFAULT, MODE_ALT_HOLD
from flight.telemetry import EKF_ATTITUDE, EKF_POS_VERT_ABS, EKF_VELOCITY_VERT, AltitudeReading, PupperReport, Telemetry

NOW = 1000.0
def _rc_good() -> tuple:
    """Sticks centred, mode switch mid, kill low = RUN, authority high: on config.py's channels."""
    rc = [1500] * max(8, DEFAULT.kill_channel, DEFAULT.authority_channel, DEFAULT.mode_channel)
    rc[DEFAULT.kill_channel - 1] = 1000
    rc[DEFAULT.authority_channel - 1] = 2000
    return tuple(rc)


RC_GOOD = _rc_good()


def good(**changes) -> Telemetry:
    """A healthy, disarmed drone on the ground in ALT_HOLD, no GPS."""
    t = Telemetry(
        now=NOW, heartbeat_age=0.1, vehicle_type=2, autopilot=3, mode=MODE_ALT_HOLD, armed=False,
        firmware=(4, 7, 3), roll_rad=0.0, pitch_rad=0.0, attitude_age=0.05,
        altitude=AltitudeReading(0.0, "global_position_int.relative_alt", 0.05), climb_mps=0.0, climb_age=0.05,
        battery_v=24.6, battery_used_mah=0.0, battery_age=0.1, rc_channels=RC_GOOD, rc_age=0.05,
        rc_receiver_healthy=True, ekf_flags=EKF_ATTITUDE | EKF_VELOCITY_VERT | EKF_POS_VERT_ABS, ekf_age=0.1,
        baro_healthy=True, sys_status_age=0.1, gps_fix_type=0, gps_satellites=0, landed_state=1, landed_age=0.1,
    )
    return replace(t, **changes)


def with_gps(t: Telemetry, lat=37.4275, lon=-122.1697, sats=12, hdop=0.9, fix=3, age=0.2) -> Telemetry:
    return replace(t, gps_fix_type=fix, gps_satellites=sats, gps_hdop=hdop, gps_lat_deg=lat, gps_lon_deg=lon,
                   gps_age=age)


def rc_with(channel: int, pwm: int, base=RC_GOOD) -> tuple:
    rc = list(base)
    rc[channel - 1] = pwm
    return tuple(rc)


PUPPER_OK = PupperReport(True, "flight pose, upright", NOW - 0.5)
CFG = DEFAULT
MODE_CH, KILL_CH, AUTH_CH = DEFAULT.mode_channel, DEFAULT.kill_channel, DEFAULT.authority_channel
