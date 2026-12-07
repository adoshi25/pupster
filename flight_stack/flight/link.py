"""The MAVLink link to ArduPilot: heartbeat, telemetry cache, throttle-only override.

What it does:
- heartbeats as a GCS at a fixed rate with the configured system id, so
  ArduPilot's GCS failsafe lands the drone if this process dies;
- keeps a telemetry cache stamped with receive times, and makes `Telemetry`
  snapshots with each stream's age;
- works out height above the takeoff point without GPS (see `altitude_readings`);
- sends RC overrides on the throttle channel only (and yaw only if the config
  allows it); every other channel is released, per the MAVLink spec;
- set mode, arm, disarm, and flight termination (which nothing calls by default);
- reads parameters. **There is no parameter-write function, on purpose.**

Override values (mavlink.io RC_CHANNELS_OVERRIDE, checked against ArduPilot's
GCS_Common.cpp; ASSUMPTIONS.md A2): channels 1-8, 0 = release back to the RC
radio and 65535 = ignore; channels 9-18, 0 or 65535 = ignore and 65534 = release.
This link sends the throttle value on channel 3, 0 (release) on channels 1, 2
and 4-8, and 0 (ignore) on 9-18: it never holds any channel but throttle.
"""

from __future__ import annotations

import collections
import logging
from dataclasses import dataclass
from typing import Callable, Deque, Dict, List, Optional, Sequence, Tuple

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from .clock import Clock
from .config import FlightConfig, mode_name
from .telemetry import AltitudeReading, Telemetry
from .transport import Transport

log = logging.getLogger("flight.link")

RELEASE_1_8 = 0  # chan1..8: give the channel back to the RC radio
IGNORE_9_18 = 0  # chan9..18: leave the channel alone
FORCE_MAGIC = (21196, 2989)  # the forced arm/disarm values: never sent by this link

ALT_RELATIVE = "global_position_int.relative_alt"
ALT_BARO = "scaled_pressure"
ALTITUDE_PREFERENCE = (ALT_RELATIVE, ALT_BARO)  # ASSUMPTIONS.md A13-A16
ALT_AVAILABLE_S = 1.0  # a source older than this isn't offered as the preferred one

# Messages the link asks ArduPilot to stream (msg id -> Hz). A stream request, not a parameter write.
STREAMS = {
    mavlink.MAVLINK_MSG_ID_ATTITUDE: 20,
    mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 20,
    mavlink.MAVLINK_MSG_ID_VFR_HUD: 10,
    mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE: 10,
    mavlink.MAVLINK_MSG_ID_SYS_STATUS: 10,  # battery voltage + sensor health: DESIGN §10 says >= 10 Hz
    mavlink.MAVLINK_MSG_ID_BATTERY_STATUS: 10,
    mavlink.MAVLINK_MSG_ID_RC_CHANNELS: 10,
    mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 10,
    mavlink.MAVLINK_MSG_ID_GPS_RAW_INT: 5,
    mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 5,
    mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: 10,  # motor outputs: saturation check (D-motor-1)
}


class OverrideRefused(ValueError):
    """The link was asked to override a channel or value it must never send."""


PREARM_BIT = getattr(mavlink, "MAV_SYS_STATUS_PREARM_CHECK", 0x10000000)  # ArduPilot's own pre-arm checks


def baro_height_m(press_hpa: float, ground_hpa: float) -> float:
    """Height above the ground reference from static pressure (standard atmosphere)."""
    return 44330.0 * (1.0 - (press_hpa / ground_hpa) ** 0.190295)


@dataclass
class Sent:
    """One thing the link sent (for timelines and tests)."""

    t: float
    what: str


class _Writer:
    def __init__(self, transport: Transport) -> None:
        self.transport = transport

    def write(self, data: bytes) -> None:
        self.transport.write(data)


class MavLink:
    """The only object that writes to the flight controller."""

    def __init__(self, transport: Transport, cfg: FlightConfig, clock: Clock) -> None:
        cfg.validate()
        self.cfg, self.clock, self.transport = cfg, clock, transport
        self.mav = mavlink.MAVLink(_Writer(transport), srcSystem=cfg.gcs_system_id, srcComponent=cfg.gcs_component_id)
        self.mav.robust_parsing = True
        self._rx: Dict[str, Tuple[float, object]] = {}  # message type -> (receive time, message)
        self.params: Dict[str, float] = {}
        self.param_times: Dict[str, float] = {}
        self.status_texts: Deque[Tuple[float, str]] = collections.deque(maxlen=20)
        self.acks: Deque[Tuple[float, int, int]] = collections.deque(maxlen=20)  # (t, command, result)
        self.sent: List[Sent] = []
        self.firmware: Optional[Tuple[int, int, int]] = None
        self.ground_hpa: Optional[float] = None  # ground pressure for the baro fallback
        self._next_heartbeat = 0.0
        self.heartbeat_enabled = True
        self.last_throttle: Optional[int] = None
        self._last_override_at: Optional[float] = None  # any RC_CHANNELS_OVERRIDE, release included

    # ------------------------------------------------------------------ loop
    def update(self) -> None:
        """Read everything waiting, and heartbeat if it's due. Call every loop."""
        self.poll()
        now = self.clock()
        if self.heartbeat_enabled and now >= self._next_heartbeat:
            self.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, mavlink.MAV_STATE_ACTIVE)
            self._next_heartbeat = now + 1.0 / self.cfg.heartbeat_hz

    def poll(self) -> None:
        data = self.transport.read()
        if not data:
            return
        try:
            msgs = self.mav.parse_buffer(data) or []
        except mavlink.MAVError as e:  # robust_parsing makes this rare
            log.warning("MAVLink parse error: %s", e)
            return
        now = self.clock()
        for m in msgs:
            self._on_message(m, now)

    def _on_message(self, m, now: float) -> None:
        kind = m.get_type()
        if kind == "BAD_DATA":
            return
        if m.get_srcSystem() != self.cfg.target_system:
            return  # only the flight controller we were configured for
        if kind == "HEARTBEAT" and m.get_srcComponent() != self.cfg.target_component:
            return  # e.g. a camera or gimbal heartbeat on the same system
        self._rx[kind] = (now, m)
        if kind == "SCALED_PRESSURE":
            self._track_ground_pressure(m.press_abs)
        elif kind == "STATUSTEXT":
            self.status_texts.append((now, m.text))
        elif kind == "COMMAND_ACK":
            self.acks.append((now, m.command, m.result))
        elif kind == "PARAM_VALUE":
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode(errors="replace")
            self.params[name.rstrip("\x00")] = float(m.param_value)
            self.param_times[name.rstrip("\x00")] = now
        elif kind == "AUTOPILOT_VERSION":
            v = m.flight_sw_version
            self.firmware = ((v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF)

    def _track_ground_pressure(self, press_hpa: float) -> None:
        """While disarmed, follow the ground pressure slowly; freeze it once armed."""
        hb = self._rx.get("HEARTBEAT")
        armed = bool(hb and hb[1].base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if armed:
            return
        self.ground_hpa = press_hpa if self.ground_hpa is None else 0.9 * self.ground_hpa + 0.1 * press_hpa

    # ------------------------------------------------------------------ telemetry
    def age(self, kind: str) -> Optional[float]:
        got = self._rx.get(kind)
        return None if got is None else self.clock() - got[0]

    def last(self, kind: str):
        got = self._rx.get(kind)
        return None if got is None else got[1]

    def altitude_readings(self) -> List[AltitudeReading]:
        """Every available height-above-takeoff reading, best source first."""
        out = []
        now = self.clock()
        g = self._rx.get("GLOBAL_POSITION_INT")
        if g:
            out.append(AltitudeReading(g[1].relative_alt / 1000.0, ALT_RELATIVE, now - g[0]))
        p = self._rx.get("SCALED_PRESSURE")
        if p and self.ground_hpa:
            out.append(AltitudeReading(baro_height_m(p[1].press_abs, self.ground_hpa), ALT_BARO, now - p[0]))
        order = {name: i for i, name in enumerate(ALTITUDE_PREFERENCE)}
        out.sort(key=lambda r: (r.age_s > ALT_AVAILABLE_S, order[r.source]))
        return out

    def telemetry(self) -> Telemetry:
        """A snapshot of the cache, with ages at this moment."""
        now = self.clock()
        kw: dict = {"now": now, "firmware": self.firmware}
        hb = self.last("HEARTBEAT")
        if hb is not None:
            kw.update(heartbeat_age=self.age("HEARTBEAT"), vehicle_type=hb.type, autopilot=hb.autopilot,
                      mode=hb.custom_mode, armed=bool(hb.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
        att = self.last("ATTITUDE")
        if att is not None:
            kw.update(roll_rad=att.roll, pitch_rad=att.pitch, yaw_rad=att.yaw, attitude_age=self.age("ATTITUDE"))
        alts = self.altitude_readings()
        if alts:
            kw.update(altitude=alts[0], altitude_others=tuple(a for a in alts[1:] if a.age_s <= ALT_AVAILABLE_S))
        hud = self.last("VFR_HUD")
        if hud is not None:
            kw.update(climb_mps=hud.climb, climb_age=self.age("VFR_HUD"))  # VFR_HUD.alt is AMSL: not used (A14)
        sys_status = self.last("SYS_STATUS")
        if sys_status is not None:
            baro = mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
            rc = mavlink.MAV_SYS_STATUS_SENSOR_RC_RECEIVER
            kw.update(battery_v=sys_status.voltage_battery / 1000.0, battery_age=self.age("SYS_STATUS"),
                      battery_current_a=(sys_status.current_battery / 100.0 if sys_status.current_battery >= 0 else None),
                      sys_status_age=self.age("SYS_STATUS"),
                      baro_healthy=bool(sys_status.onboard_control_sensors_health & baro),
                      rc_receiver_healthy=(bool(sys_status.onboard_control_sensors_health & rc)
                                           if sys_status.onboard_control_sensors_present & rc else None),
                      prearm_ok=(bool(sys_status.onboard_control_sensors_health & PREARM_BIT)
                                 if sys_status.onboard_control_sensors_present & PREARM_BIT else None))
        batt = self.last("BATTERY_STATUS")
        if batt is not None and batt.current_consumed >= 0:
            kw.update(battery_used_mah=float(batt.current_consumed))
        rc_msg = self.last("RC_CHANNELS")
        if rc_msg is not None:
            chans = tuple(getattr(rc_msg, f"chan{i}_raw") for i in range(1, 19))[: max(rc_msg.chancount, 0)]
            kw.update(rc_channels=chans, rc_age=self.age("RC_CHANNELS"))
        ekf = self.last("EKF_STATUS_REPORT")
        if ekf is not None:
            kw.update(ekf_flags=ekf.flags, ekf_age=self.age("EKF_STATUS_REPORT"))
        gps = self.last("GPS_RAW_INT")
        if gps is not None:
            kw.update(gps_fix_type=gps.fix_type,
                      gps_satellites=None if gps.satellites_visible == 255 else gps.satellites_visible,
                      gps_hdop=None if gps.eph == 65535 else gps.eph / 100.0,
                      gps_lat_deg=gps.lat / 1e7 if gps.fix_type >= 2 else None,
                      gps_lon_deg=gps.lon / 1e7 if gps.fix_type >= 2 else None, gps_age=self.age("GPS_RAW_INT"))
        servo = self.last("SERVO_OUTPUT_RAW")
        if servo is not None:
            kw.update(motor_pwm=tuple(getattr(servo, f"servo{i}_raw") for i in range(1, self.cfg.motor_count + 1)),
                      motor_age=self.age("SERVO_OUTPUT_RAW"))
        ext = self.last("EXTENDED_SYS_STATE")
        if ext is not None:
            kw.update(landed_state=ext.landed_state, landed_age=self.age("EXTENDED_SYS_STATE"))
        kw["status_texts"] = tuple(t for _, t in self.status_texts)
        # events.cpp announce_failsafe: "Radio Failsafe" or "Radio Failsafe - <action>"; regained: "...Cleared"
        fs = [at for at, txt in self.status_texts if txt.startswith("Radio Failsafe") and "Cleared" not in txt]
        if fs:
            kw["radio_failsafe_text_age"] = now - fs[-1]
        return Telemetry(**kw)

    # ------------------------------------------------------------------ overrides
    def send_override(self, values: Dict[int, int]) -> bool:
        """Override some RC channels (1-based channel -> PWM). Every other channel is released.

        Refuses (raises OverrideRefused, sending nothing) any channel outside
        cfg.override_channels_allowed, or a PWM outside throttle_min..throttle_max.

        Spacing (D-radio-1): if the last override message went out less than
        cfg.override_min_gap_s ago, nothing is sent and False is returned. ArduPilot
        treats each override message as fresh radio input, so the gaps are what let
        its radio failsafe (RC_FS_TIMEOUT) see a dead receiver. Callers send every
        loop, so the newest value goes out at the next free slot. Returns True if sent.
        """
        allowed = self.cfg.override_channels_allowed
        bad = sorted(ch for ch in values if ch not in allowed)
        if bad:
            raise OverrideRefused(f"refusing to override channel(s) {bad}: only {list(allowed)} may be overridden")
        for ch, pwm in values.items():
            if not (self.cfg.throttle_min_pwm <= pwm <= self.cfg.throttle_max_pwm):
                raise OverrideRefused(f"refusing PWM {pwm} on channel {ch}: outside "
                                      f"{self.cfg.throttle_min_pwm}-{self.cfg.throttle_max_pwm}")
        now = self.clock()
        if self._last_override_at is not None and now - self._last_override_at < self.cfg.override_min_gap_s:
            return False
        chans = [RELEASE_1_8] * 8 + [IGNORE_9_18] * 10
        for ch, pwm in values.items():
            chans[ch - 1] = int(pwm)
        self.mav.rc_channels_override_send(self.cfg.target_system, self.cfg.target_component, *chans)
        self._last_override_at = now
        if self.cfg.throttle_channel in values:
            self.last_throttle = int(values[self.cfg.throttle_channel])
        self._note(f"override {values}")
        return True

    def send_throttle(self, pwm: int) -> bool:
        """Override the throttle channel only (spaced, see send_override)."""
        return self.send_override({self.cfg.throttle_channel: pwm})

    def send_sticks(self, throttle_pwm: int, pitch_pwm: Optional[int] = None) -> bool:
        """Throttle, plus the pitch stick in a cross's CRUISE (D-cross-1). One message, spaced like every override;
        the pitch channel must be in the whitelist (cfg.cross_enabled). pitch_pwm None = pitch released (0)."""
        values = {self.cfg.throttle_channel: throttle_pwm}
        if pitch_pwm is not None:
            values[self.cfg.pitch_channel] = pitch_pwm
        return self.send_override(values)

    def release_overrides(self) -> None:
        """Hand every channel back to the pilot's transmitter (0 on ch1-8). Never delayed by the spacing."""
        chans = [RELEASE_1_8] * 8 + [IGNORE_9_18] * 10
        self.mav.rc_channels_override_send(self.cfg.target_system, self.cfg.target_component, *chans)
        self._last_override_at = self.clock()
        self.last_throttle = None
        self._note("release all overrides")

    # ------------------------------------------------------------------ commands
    def set_mode(self, mode: int) -> None:
        self.mav.command_long_send(self.cfg.target_system, self.cfg.target_component,
                                   mavlink.MAV_CMD_DO_SET_MODE, 0,
                                   mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, 0, 0, 0, 0, 0)
        self._note(f"set mode {mode_name(mode)}")

    def arm(self) -> None:
        """Ask ArduPilot to arm. Never forced: ArduPilot's own arming checks still run."""
        self._arm_disarm(1)

    def disarm(self) -> None:
        """Ask ArduPilot to disarm. Never forced: ArduPilot refuses in flight (ASSUMPTIONS.md A23)."""
        self._arm_disarm(0)

    def _arm_disarm(self, arm: int) -> None:
        param2 = 0
        assert param2 not in FORCE_MAGIC
        self.mav.command_long_send(self.cfg.target_system, self.cfg.target_component,
                                   mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, arm, param2, 0, 0, 0, 0, 0)
        self._note("arm" if arm else "disarm")

    def rezero_baro(self) -> None:
        """MAV_CMD_PREFLIGHT_CALIBRATION, ground pressure only (param3 = 1): today's pressure becomes 0 m relative
        altitude. ArduPilot refuses any calibration while armed. The supervisor sends it only READY, disarmed and on
        the ground (D-baro-4)."""
        self.mav.command_long_send(self.cfg.target_system, self.cfg.target_component,
                                   mavlink.MAV_CMD_PREFLIGHT_CALIBRATION, 0, 0, 0, 1, 0, 0, 0, 0)
        self._note("re-zero barometer")

    def flight_termination(self, *, i_understand_the_drone_will_fall: bool = False) -> None:
        """MAV_CMD_DO_FLIGHTTERMINATION: disarms at once and the drone falls (needs AFS; A19).

        Nothing in this package calls it. It exists for the team's written-down
        termination cases (DESIGN.md §6) and refuses unless the keyword is passed.
        """
        if i_understand_the_drone_will_fall is not True:
            raise PermissionError("flight termination refused: it drops the drone; pass "
                                  "i_understand_the_drone_will_fall=True only for a written-down case")
        self.mav.command_long_send(self.cfg.target_system, self.cfg.target_component,
                                   mavlink.MAV_CMD_DO_FLIGHTTERMINATION, 0, 1, 0, 0, 0, 0, 0, 0)
        self._note("FLIGHT TERMINATION")

    def request_streams(self, streams: Optional[Dict[int, float]] = None) -> None:
        """Ask for the telemetry streams the checks need (MAV_CMD_SET_MESSAGE_INTERVAL)."""
        wanted = dict(streams or STREAMS)
        wanted.setdefault(mavlink.MAVLINK_MSG_ID_HEARTBEAT, self.cfg.heartbeat_request_hz)
        for msg_id, hz in wanted.items():
            self.mav.command_long_send(self.cfg.target_system, self.cfg.target_component,
                                       mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def request_autopilot_version(self) -> None:
        self.mav.command_long_send(self.cfg.target_system, self.cfg.target_component,
                                   mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                   mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)

    # ------------------------------------------------------------------ parameters: read only
    def request_params(self, names: Sequence[str]) -> None:
        """Ask for some parameters by name (PARAM_REQUEST_READ). Answers land in self.params."""
        for name in names:
            self.mav.param_request_read_send(self.cfg.target_system, self.cfg.target_component,
                                             name.encode()[:16], -1)

    def request_all_params(self) -> None:
        self.mav.param_request_list_send(self.cfg.target_system, self.cfg.target_component)

    # (no parameter-write function: changes go through flight/params and the student)

    # ------------------------------------------------------------------ helpers
    def _note(self, what: str) -> None:
        self.sent.append(Sent(self.clock(), what))
        if len(self.sent) > 5000:
            del self.sent[:1000]
