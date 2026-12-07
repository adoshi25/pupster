"""Plain data the checks read: one snapshot of the vehicle's telemetry.

The link fills a `Telemetry` from its cache (with each stream's age at the
moment of the snapshot). The envelope checks and the supervisor read only this,
so they can be tested with hand-made snapshots and no MAVLink at all.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

# EKF_STATUS_REPORT.flags bits: ardupilotmega EKF_STATUS_FLAGS (NOT common ESTIMATOR_STATUS_FLAGS,
# which differ above 512). Checked in AP_AHRS.cpp send_ekf_status_report; see ASSUMPTIONS.md.
EKF_ATTITUDE = 1
EKF_VELOCITY_HORIZ = 2
EKF_VELOCITY_VERT = 4
EKF_POS_HORIZ_REL = 8
EKF_POS_HORIZ_ABS = 16
EKF_POS_VERT_ABS = 32
EKF_POS_VERT_AGL = 64
EKF_CONST_POS_MODE = 128
EKF_PRED_POS_HORIZ_REL = 256
EKF_PRED_POS_HORIZ_ABS = 512
EKF_UNINITIALIZED = 1024  # "Set if EKF has never been healthy"
EKF_GPS_GLITCHING = 32768
EKF_NEEDED = EKF_ATTITUDE | EKF_VELOCITY_VERT | EKF_POS_VERT_ABS  # what AltHold needs; no horizontal position

# EXTENDED_SYS_STATE.landed_state (MAV_LANDED_STATE).
LANDED_UNDEFINED = 0
LANDED_ON_GROUND = 1
LANDED_IN_AIR = 2
LANDED_TAKEOFF = 3
LANDED_LANDING = 4


@dataclass(frozen=True)
class AltitudeReading:
    """Height above the takeoff point, from one source."""

    value_m: float
    source: str  # e.g. "global_position_int.relative_alt"
    age_s: float


@dataclass(frozen=True)
class PupperReport:
    """What the robot side last said about Pupper (flight pose, upright, no faults)."""

    ok: bool
    reason: str
    at: float  # supervisor clock time it arrived


@dataclass(frozen=True)
class Telemetry:
    """One snapshot. Ages are seconds since the message arrived; None = never received."""

    now: float
    heartbeat_age: Optional[float] = None
    vehicle_type: Optional[int] = None
    autopilot: Optional[int] = None
    mode: Optional[int] = None
    armed: Optional[bool] = None
    firmware: Optional[Tuple[int, int, int]] = None

    roll_rad: Optional[float] = None
    pitch_rad: Optional[float] = None
    yaw_rad: Optional[float] = None  # heading, radians clockwise from north (ATTITUDE.yaw); the cross flies along it
    attitude_age: Optional[float] = None

    altitude: Optional[AltitudeReading] = None  # the preferred source
    altitude_others: Tuple[AltitudeReading, ...] = ()  # every other source that is available
    climb_mps: Optional[float] = None
    climb_age: Optional[float] = None

    battery_v: Optional[float] = None
    battery_used_mah: Optional[float] = None  # the FC's counter (BATTERY_STATUS.current_consumed); see PackState
    battery_current_a: Optional[float] = None  # SYS_STATUS.current_battery; None if the FC doesn't measure current
    battery_age: Optional[float] = None

    rc_channels: Tuple[int, ...] = ()
    rc_age: Optional[float] = None
    rc_receiver_healthy: Optional[bool] = None

    ekf_flags: Optional[int] = None
    ekf_age: Optional[float] = None
    baro_healthy: Optional[bool] = None
    prearm_ok: Optional[bool] = None  # SYS_STATUS PREARM_CHECK bit (None: not reported)
    sys_status_age: Optional[float] = None

    gps_fix_type: Optional[int] = None
    gps_satellites: Optional[int] = None
    gps_hdop: Optional[float] = None
    gps_lat_deg: Optional[float] = None
    gps_lon_deg: Optional[float] = None
    gps_age: Optional[float] = None

    motor_pwm: Tuple[int, ...] = ()  # SERVO_OUTPUT_RAW servo1..N (D-motor-1); () if not streamed
    motor_age: Optional[float] = None

    landed_state: Optional[int] = None
    landed_age: Optional[float] = None
    status_texts: Tuple[str, ...] = field(default_factory=tuple)
    radio_failsafe_text_age: Optional[float] = None  # age of ArduPilot's newest "Radio Failsafe..." text (not "...Cleared")

    def rc(self, channel: int) -> Optional[int]:
        """PWM of a 1-based RC channel, or None if not reported."""
        if 1 <= channel <= len(self.rc_channels):
            v = self.rc_channels[channel - 1]
            return v if v not in (0, 65535) else None
        return None

    @property
    def tilt_deg(self) -> Optional[float]:
        """Angle between body up and world up, from roll and pitch."""
        if self.roll_rad is None or self.pitch_rad is None:
            return None
        c = max(-1.0, min(1.0, math.cos(self.roll_rad) * math.cos(self.pitch_rad)))
        return math.degrees(math.acos(c))


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Ground distance between two points in degrees (equirectangular; fine for metres)."""
    r = 6_371_000.0
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    y = math.radians(lat2 - lat1)
    return r * math.hypot(x, y)


@dataclass(frozen=True)
class PackState:
    """What the supervisor has counted for the pack in use (it needs state over time).

    used_mah: mAh used from this pack (the FC's counter minus its value when the pack
    started), or None if the FC doesn't report it. armed_s: time armed on this pack.
    sag_for_s: how long the loaded voltage has been under the sag threshold (0 if not).
    """

    used_mah: Optional[float] = None
    armed_s: float = 0.0
    sag_for_s: float = 0.0
