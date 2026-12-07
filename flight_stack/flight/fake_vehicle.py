"""A behavioural stand-in for ArduCopter, FOR TESTS ONLY.

    THIS IS NOT A PHYSICS SIMULATOR AND NOT A SUBSTITUTE FOR ARDUPILOT SITL.

It copies, in a few lines each, the ArduCopter behaviours the supervisor relies
on, as I understood them from ArduPilot's docs and source on 2026-11-28. If an
assumption is wrong, this fake is wrong in the same way, and tests pass for the
wrong reason. Every behaviour below links its doc page and has a line in
ASSUMPTIONS.md that must be checked in SITL and on the bench.

It speaks real MAVLink (pymavlink) through the same Transport interface as the
real link, so the supervisor can't tell it's a fake.

Simulated time: call `step(dt)` with the SimClock advanced by the caller.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from .clock import Clock
from .config import DEFAULT, MODE_ALT_HOLD, MODE_LAND, MODE_LOITER, MODE_STABILIZE, FlightConfig, mode_name
from .telemetry import (EKF_ATTITUDE, EKF_POS_HORIZ_ABS, EKF_POS_HORIZ_REL, EKF_POS_VERT_ABS, EKF_VELOCITY_HORIZ,
                        EKF_VELOCITY_VERT, LANDED_IN_AIR, LANDED_LANDING, LANDED_ON_GROUND)
from .transport import Transport

G = 9.81
HOME = (37.4275, -122.1697)  # an arbitrary field; only used when the fake GPS is on
SUPPORTED_MODES = (MODE_STABILIZE, MODE_ALT_HOLD, MODE_LOITER, MODE_LAND)
MODE_SWITCH_PWM = {MODE_STABILIZE: 1100, MODE_ALT_HOLD: 1425, MODE_LOITER: 1690, MODE_LAND: 1900}  # FLTMODE1/3/5/6 bands

# https://ardupilot.org/copter/docs/parameters.html (names for 4.5/4.6; 4.7 renames: ASSUMPTIONS.md A9)
DEFAULT_PARAMS: Dict[str, float] = {
    "SYSID_THISMAV": 1, "SYSID_MYGCS": 255,
    "RC_OVERRIDE_TIME": 1.0,  # proposal; ArduPilot default 3.0
    "FS_GCS_ENABLE": 5, "FS_GCS_TIMEOUT": 2.0, "FS_OPTIONS": 0,  # proposal; ArduPilot default timeout 5 s
    "FS_THR_ENABLE": 3, "FS_THR_VALUE": 975, "RC_FS_TIMEOUT": 0.2,  # proposal; ArduPilot default 1 s
    "THR_DZ": 100, "PILOT_SPEED_UP": 250, "PILOT_SPEED_DN": 0,  # cm/s; DN 0 = use UP
    "LAND_SPEED": 35,  # cm/s (LAND_SPD_MS on 4.7)
    "LAND_REPOSITION": 1, "DISARM_DELAY": 10,
    # Battery: proposals for the 5200 mAh 100C 6S pack (safety_params.yaml; names checked in Copter-4.7.3 source,
    # AP_BattMonitor_Params.cpp). Voltages are judged on the sag-compensated estimate (FS_VOLTSRC 1).
    "BATT_LOW_VOLT": 21.0, "BATT_CRT_VOLT": 20.4, "BATT_FS_LOW_ACT": 1, "BATT_FS_CRT_ACT": 1, "BATT_LOW_TIMER": 5,
    "BATT_FS_VOLTSRC": 1, "BATT_CAPACITY": 5200, "BATT_LOW_MAH": 1300, "BATT_CRT_MAH": 780,
    "BATT_ARM_VOLT": 24.0, "BATT_ARM_MAH": 1700,
    "FENCE_ENABLE": 1, "FENCE_TYPE": 1, "FENCE_ALT_MAX": 2.0, "FENCE_ACTION": 2, "FENCE_MARGIN": 1.0,
    "AVOID_ENABLE": 3,
    "MOT_PWM_MIN": 1000, "MOT_PWM_MAX": 2000, "MOT_SPIN_MAX": 0.95, "FLTMODE1": 0, "FLTMODE3": 2, "FLTMODE4": 2, "FLTMODE5": 5, "FLTMODE6": 9, "FS_EKF_ACTION": 1,
    "ANGLE_MAX": 2000, "ARMING_CHECK": 1, "COMPASS_ENABLE": 0, "LOG_BITMASK": 176126,
    "FRAME_CLASS": 1, "FRAME_TYPE": 18, "MOT_PWM_TYPE": 5, "LOG_BACKEND_TYPE": 2,  # as on the real board (lab 1)
    "AFS_ENABLE": 0,
    "LOIT_SPEED": 300,  # cm/s (LOIT_SPEED_MS 3 on 4.7): LOITER's speed at full stick (the cross, D-cross-1)
}

# Default stream rates (Hz) before anyone asks; EXTENDED_SYS_STATE is off until requested (A18).
DEFAULT_RATES = {
    "HEARTBEAT": 1.0, "ATTITUDE": 10.0, "GLOBAL_POSITION_INT": 10.0, "VFR_HUD": 10.0, "SCALED_PRESSURE": 5.0,
    "SYS_STATUS": 2.0, "BATTERY_STATUS": 2.0, "RC_CHANNELS": 5.0, "EKF_STATUS_REPORT": 2.0, "GPS_RAW_INT": 2.0,
    "EXTENDED_SYS_STATE": 0.0, "SERVO_OUTPUT_RAW": 2.0,
}
_MSG_IDS = {name: getattr(mavlink, f"MAVLINK_MSG_ID_{name}") for name in DEFAULT_RATES}


def layout_of(cfg: FlightConfig) -> Tuple[int, int, int]:
    """(mode, kill, authority) channels, 1-based."""
    return cfg.mode_channel, cfg.kill_channel, cfg.authority_channel


def layout_params(cfg: FlightConfig = DEFAULT) -> Dict[str, float]:
    """ArduPilot's side of config.py's switch layout (flight.params.channels keeps the real files in step)."""
    mode, kill, authority = layout_of(cfg)
    out: Dict[str, float] = {f"RC{n}_OPTION": 0 for n in range(5, 17)}
    out.update({f"RC{kill}_OPTION": 31, f"RC{authority}_OPTION": 46, "FLTMODE_CH": mode})
    return out


DEFAULT_PARAMS.update(layout_params(DEFAULT))
DEFAULT_PARAMS.update({f"RC{n}_TRIM": 1500.0 for n in range(1, 9)})
DEFAULT_PARAMS.update({f"RC{n}_DZ": (30.0 if n == 3 else 20.0) for n in range(1, 9)})
DEFAULT_PARAMS.update({"RCMAP_ROLL": 1, "RCMAP_PITCH": 2, "RCMAP_THROTTLE": 3, "RCMAP_YAW": 4})
# The board's radio calibration (golden.parm): RC2_REVERSED 1, so a higher pitch PWM means nose down = forward.
DEFAULT_PARAMS.update({f"RC{n}_REVERSED": (1 if n == 2 else 0) for n in range(1, 9)})


@dataclass
class ScriptedPilot:
    """The safety pilot's transmitter. Tests change it directly or schedule changes with `at()`.

    Sticks are PWM. `mode` is where the flight-mode switch sits; ArduPilot changes
    mode when the switch *moves* (like a real transmitter).
    """

    roll: int = 1500
    pitch: int = 1500
    throttle: int = 1500  # briefing: centred whenever the supervisor has authority (DESIGN.md §5)
    yaw: int = 1500
    mode: int = MODE_ALT_HOLD
    kill: bool = False  # Motor Emergency Stop (RC6_OPTION 31): True = stop
    authority: bool = False  # RC Override Enable (RC7_OPTION 46): True = overrides allowed
    radio_ok: bool = True
    correct_drift: bool = True  # keep the drone over its spot with roll/pitch (the pilot's job without GPS)
    lower_throttle_on_touchdown: bool = True  # after touchdown, stick to minimum so ArduPilot disarms
    events: List[Tuple[float, str, Callable[["ScriptedPilot"], None]]] = field(default_factory=list)
    other_channels: Dict[int, int] = field(default_factory=lambda: {5: 1000})  # the board's ch5 arm knob (153) at rest
    layout: Optional[Tuple[int, int, int]] = None  # (mode, kill, authority) channels; None = config.py's DEFAULT

    def at(self, t: float, what: str, change: Callable[["ScriptedPilot"], None]) -> None:
        """Schedule a change at simulated time t (absolute clock time)."""
        self.events.append((t, what, change))
        self.events.sort(key=lambda e: e[0])

    def channels(self) -> List[int]:
        mode, kill, authority = self.layout or layout_of(DEFAULT)
        ch = [self.roll, self.pitch, self.throttle, self.yaw] + [1500] * (max(8, mode, kill, authority) - 4)
        ch[mode - 1] = MODE_SWITCH_PWM.get(self.mode, 1500)
        ch[kill - 1] = 2000 if self.kill else 1000
        ch[authority - 1] = 2000 if self.authority else 1000
        for c, pwm in self.other_channels.items():  # e.g. the board's ch5 arm/disarm knob, resting low
            if c not in (mode, kill, authority) and c > 4:
                ch += [1500] * (c - len(ch))
                ch[c - 1] = pwm
        return ch


class _W:
    def __init__(self, t: Transport) -> None:
        self.t = t

    def write(self, b: bytes) -> None:
        self.t.write(b)


class FakeVehicle:
    """ArduCopter as the supervisor sees it over MAVLink. Behaviour, not physics."""

    def __init__(self, transport: Transport, clock: Clock, *, gps: bool = False, wind_mps: Tuple[float, float] = (0, 0),
                 seed: int = 1, params: Optional[Dict[str, float]] = None, pilot: Optional[ScriptedPilot] = None,
                 battery_soc: float = 0.95, firmware: Tuple[int, int, int] = (4, 7, 3),
                 land_disarm_needs_min_throttle: bool = False,
                 r_internal: float = 0.025, mah_used: float = 0.0, honor_heartbeat_interval: bool = True) -> None:
        self.t, self.clock = transport, clock
        self.mav = mavlink.MAVLink(_W(transport), srcSystem=1, srcComponent=1)
        self.rx = mavlink.MAVLink(None)
        self.rx.robust_parsing = True
        self.params = dict(DEFAULT_PARAMS, **(params or {}))
        self.pilot = pilot or ScriptedPilot()
        self.gps_enabled, self.wind = gps, wind_mps
        self.rng = random.Random(seed)
        self.firmware = firmware
        self.honor_heartbeat_interval = honor_heartbeat_interval  # False: HEARTBEAT stays at 1 Hz whatever is asked (A28)
        self.land_disarm_needs_min_throttle = land_disarm_needs_min_throttle
        # vehicle state
        self.armed = False
        self.mode = self.pilot.mode
        self._last_pilot_mode = self.pilot.mode
        self.z = 0.0  # true height above takeoff, m
        self.vz = 0.0
        self.true_vz = 0.0
        self.x = self.y = 0.0  # true position, m (north, east)
        self.loiter_x = self.loiter_y = 0.0  # where LOITER holds (set when it is selected)
        self.roll = self.pitch = 0.0
        self.yaw_rad = 0.0  # heading, clockwise from north; tests turn it to check the cross follows the heading
        self.compass_error_rad = 0.0  # reported heading minus true heading (a bad compass: Pupper's motors, metal)
        self.landed = True
        self.landed_for = 10.0
        self.ground_idle_low_for = 0.0
        self.impact_speeds: List[float] = []
        self.max_z = 0.0
        # sensors
        self.baro_drift = 0.0
        self.baro_drift_rate = 0.002  # m/s of slow drift (~0.1 m per minute)
        self.baro_noise = 0.03  # m (1 sigma)
        self.ekf_alt = 0.0
        self.baro_alt = 0.0
        self.baro_ok = True  # False = the sensor died (SIM_BARO_DISABLE): unhealthy at once, estimate stuck
        self.motor_mul = [1.0, 1.0, 1.0, 1.0]  # thrust per motor (SIM_ENGINE_MUL); a weak one runs harder (D-motor-1)
        self.baro_frozen = False  # True = readings stuck but still reported healthy (SIM_BARO_FREEZE)
        self.baro_dead_for = 0.0
        self.stuck_target: Optional[float] = None  # AltHold's height target while the estimate is stuck
        self.p0_hpa = 1013.25
        # battery
        self.capacity = float(self.params["BATT_CAPACITY"])
        self.soc = battery_soc
        self.mah_used = mah_used  # the FC's counter (it survives a pack swap while USB powers the FC: A29)
        self.r_internal = r_internal  # ohm, whole pack: ~4 mOhm/cell for a healthy 100C 5200; tired/cold: 0.06-0.12
        self.amps = 0.5
        self.volts = self._ocv()
        self.batt_low_for = 0.0
        self.batt_crt_for = 0.0
        self.battery_failsafe_level = ""  # "", "low", "critical"
        self.updraft_mps = 0.0  # extra vertical speed while airborne (a gust), set by tests
        # RC and failsafes
        self.overrides: Dict[int, Tuple[int, float]] = {}  # channel -> (pwm, time set)
        self.last_gcs_heartbeat: Optional[float] = None
        self.gcs_failsafe = False
        self.last_receiver_at: Optional[float] = None  # last receiver frame
        self.last_override_msg_at: Optional[float] = None  # last override message ArduPilot accepted
        self.radio_failsafe = False
        self.radio_failsafe_at: Optional[float] = None
        self.battery_failsafe = False
        self.fence_breached = False
        self.held_rc = self.pilot.channels()
        # MAVLink bookkeeping
        self.telemetry_enabled = True  # False: telemetry freezes (still receives)
        self.rates = dict(DEFAULT_RATES)
        self._next_send = {k: 0.0 for k in self.rates}
        self.events: List[Tuple[float, str]] = []
        self.mode_changes: List[Tuple[float, int, str]] = []
        self.received: List[Tuple[float, object]] = []
        self.param_set_attempts: List[object] = []
        self.forced_arm_requests = 0
        self.rejected_overrides = 0

    # ================================================================ helpers
    def now(self) -> float:
        return self.clock()

    def log(self, text: str, statustext: bool = True) -> None:
        self.events.append((self.now(), text))
        if statustext:
            self.mav.statustext_send(mavlink.MAV_SEVERITY_WARNING, text.encode()[:50])

    def set_mode(self, mode: int, source: str) -> bool:
        if mode not in SUPPORTED_MODES:
            return False
        if mode != self.mode:
            if mode in (MODE_LOITER, MODE_LAND):
                self.loiter_x, self.loiter_y = self.x, self.y
            self.mode = mode
            self.mode_changes.append((self.now(), mode, source))
            self.log(f"mode {mode_name(mode)} ({source})", statustext=False)
        return True

    # LiPo resting voltage per cell against state of charge (typical published curves; not this pack's).
    OCV_CURVE = ((0.0, 3.30), (0.05, 3.55), (0.10, 3.68), (0.20, 3.73), (0.30, 3.77), (0.40, 3.80), (0.50, 3.84),
                 (0.60, 3.88), (0.70, 3.95), (0.80, 4.02), (0.90, 4.10), (1.0, 4.20))

    def _ocv(self) -> float:
        soc = max(0.0, min(1.0, self.soc))
        pts = self.OCV_CURVE
        for (s0, v0), (s1, v1) in zip(pts, pts[1:]):
            if soc <= s1:
                return 6 * (v0 + (v1 - v0) * (soc - s0) / (s1 - s0))
        return 6 * pts[-1][1]

    def resting_estimate(self) -> float:
        """ArduPilot's sag-compensated voltage: V + I x R (it estimates R; the fake knows it)."""
        return self.volts + self.amps * self.r_internal

    # ================================================================ RC
    def pilot_channels(self) -> List[int]:
        """What the receiver delivers. With the radio lost, the last frame is held
        (but ArduPilot treats throttle as zero in radio failsafe)."""
        if self.pilot.radio_ok:
            self.held_rc = self.pilot.channels()
        return list(self.held_rc)

    def override_active(self, ch: int) -> bool:
        """https://ardupilot.org/copter/docs/common-joystick.html: an override lasts
        RC_OVERRIDE_TIME after the last message (A4), and only while the RC
        Override Enable switch is high (A5, A27)."""
        if ch not in self.overrides or not self.pilot.authority:
            return False
        pwm, t = self.overrides[ch]
        timeout = self.params["RC_OVERRIDE_TIME"]
        return pwm != 0 and (timeout < 0 or self.now() - t <= timeout)

    def _radio_in(self, ch: int) -> int:
        """RC_Channel radio_in: the override if one is active, else the receiver's (held) value."""
        return self.overrides[ch][0] if self.override_active(ch) else self.pilot_channels()[ch - 1]

    def effective(self, ch: int) -> int:
        if self.override_active(ch):
            return self.overrides[ch][0]
        if ch == 3 and self.radio_failsafe:
            return 1000
        return self.pilot_channels()[ch - 1]

    def throttle_low(self) -> bool:
        return self.effective(3) <= 1050

    def climb_command(self) -> float:
        """AltHold stick -> climb rate (A10; Attitude.cpp get_pilot_desired_climb_rate).
        https://ardupilot.org/copter/docs/altholdmode.html"""
        thr, dz = self.effective(3), self.params["THR_DZ"]
        up = self.params["PILOT_SPEED_UP"] / 100.0
        dn = (self.params["PILOT_SPEED_DN"] or self.params["PILOT_SPEED_UP"]) / 100.0
        top, bottom = 1500 + dz, 1500 - dz
        if thr > top:
            rate = up * (thr - top) / (2000 - top)
            # AC_Avoid::adjust_velocity_z (AVOID_ENABLE bit 1 "stop at fence"): no climbing past
            # FENCE_ALT_MAX - FENCE_MARGIN. Found in SITL: margin 2 with a 2 m fence = no climb at all.
            if (self.params.get("FENCE_ENABLE") and int(self.params.get("FENCE_TYPE", 0)) & 1
                    and int(self.params.get("AVOID_ENABLE", 0)) & 1):
                safe = self.params["FENCE_ALT_MAX"] - self.params.get("FENCE_MARGIN", 2.0)
                rate = min(rate, max(0.0, (safe - self.ekf_alt) * 1.0))  # slows to a stop at the safe altitude
            return rate
        if thr < bottom:
            return -dn * (bottom - thr) / (bottom - 1000)
        return 0.0

    # ================================================================ MAVLink in
    def _receive(self) -> None:
        data = self.t.read()
        if not data:
            return
        for m in self.rx.parse_buffer(data) or []:
            kind = m.get_type()
            if kind == "BAD_DATA":
                continue
            self.received.append((self.now(), m))
            if len(self.received) > 20000:
                del self.received[:5000]
            from_gcs = m.get_srcSystem() == int(self.params["SYSID_MYGCS"])
            if kind == "HEARTBEAT" and from_gcs and m.type == mavlink.MAV_TYPE_GCS:
                self.last_gcs_heartbeat = self.now()
                if self.gcs_failsafe:
                    self.gcs_failsafe = False
                    self.log("GCS Failsafe Cleared")
            elif kind == "RC_CHANNELS_OVERRIDE":
                self._on_override(m, from_gcs)
            elif kind == "COMMAND_LONG":
                self._on_command(m)
            elif kind == "SET_MODE":
                self.set_mode(m.custom_mode, "mavlink SET_MODE")
            elif kind == "PARAM_REQUEST_READ":
                name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
                self._send_param(name.rstrip("\x00"))
            elif kind == "PARAM_REQUEST_LIST":
                for name in self.params:
                    self._send_param(name)
            elif kind == "PARAM_SET":
                self.param_set_attempts.append(m)  # recorded so tests can prove nobody writes params

    def _on_override(self, m, from_gcs: bool) -> None:
        """GCS_Common.cpp handle_rc_channels_override (A2, A3): only from the GCS
        sysid; ch1-8 65535 = ignore, 0 = release; ch9-16 0/65535 = ignore, 65534 = release."""
        if not from_gcs:
            self.rejected_overrides += 1
            return
        if not self.pilot.authority:
            return  # RC Override Enable is low: ArduPilot ignores overrides (A5)
        now = self.now()
        # RC_Channel::set_override -> new_override_received: every accepted message, a release (0) too,
        # counts as fresh RC input for the radio failsafe (RC_Channels::read_input; A25, D-radio-1).
        self.last_override_msg_at = now
        for i in range(1, 17):
            v = getattr(m, f"chan{i}_raw")
            if i <= 8:
                if v == 65535:
                    continue
                self.overrides[i] = (v, now)
            else:
                if v in (0, 65535):
                    continue
                self.overrides[i] = (0 if v == 65534 else v, now)

    def _ack(self, command: int, result: int) -> None:
        self.mav.command_ack_send(command, result)

    def _on_command(self, m) -> None:
        cmd = m.command
        if cmd == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            forced = int(round(m.param2)) in (21196, 2989)
            if forced:
                self.forced_arm_requests += 1
            ok = self.request_arm(bool(m.param1 > 0.5), forced, source="mavlink")
            self._ack(cmd, mavlink.MAV_RESULT_ACCEPTED if ok else mavlink.MAV_RESULT_FAILED)
        elif cmd == mavlink.MAV_CMD_DO_SET_MODE:
            ok = self.set_mode(int(m.param2), "mavlink")
            self._ack(cmd, mavlink.MAV_RESULT_ACCEPTED if ok else mavlink.MAV_RESULT_FAILED)
        elif cmd == mavlink.MAV_CMD_PREFLIGHT_CALIBRATION:
            # GCS_Common.cpp: refused armed; param3 = 1 re-zeroes the barometer (ground pressure) at the current height
            if self.armed or int(round(m.param3)) != 1:
                self._ack(cmd, mavlink.MAV_RESULT_DENIED if self.armed else mavlink.MAV_RESULT_UNSUPPORTED)
            else:
                self.baro_drift = -self.z
                self.rezero_count = getattr(self, "rezero_count", 0) + 1
                self.log("Barometer calibration complete")
                self._ack(cmd, mavlink.MAV_RESULT_ACCEPTED)
        elif cmd == mavlink.MAV_CMD_DO_FLIGHTTERMINATION:
            # GCS_Common.cpp: only with Advanced Failsafe (A19)
            if not self.params.get("AFS_ENABLE"):
                self._ack(cmd, mavlink.MAV_RESULT_UNSUPPORTED)
            else:
                self.armed = False
                self.log("Flight terminated")
                self._ack(cmd, mavlink.MAV_RESULT_ACCEPTED)
        elif cmd == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
            name = next((n for n, i in _MSG_IDS.items() if i == int(m.param1)), None)
            if name:
                if not (name == "HEARTBEAT" and not self.honor_heartbeat_interval):
                    self.rates[name] = 0.0 if m.param2 <= 0 else 1e6 / m.param2
            self._ack(cmd, mavlink.MAV_RESULT_ACCEPTED if name else mavlink.MAV_RESULT_UNSUPPORTED)
        elif cmd == mavlink.MAV_CMD_REQUEST_MESSAGE and int(m.param1) == mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
            maj, mn, pa = self.firmware
            self.mav.autopilot_version_send(0, (maj << 24) | (mn << 16) | (pa << 8) | 255, 0, 0, 0,
                                            [0] * 8, [0] * 8, [0] * 8, 0, 0, 0)
            self._ack(cmd, mavlink.MAV_RESULT_ACCEPTED)
        else:
            self._ack(cmd, mavlink.MAV_RESULT_UNSUPPORTED)

    def request_arm(self, arm: bool, forced: bool = False, source: str = "") -> bool:
        """Arming checks (A11; AP_Arming_Copter.cpp). Disarm in flight refused unless forced (A23)."""
        if not arm:
            if not self.armed:
                return True
            if not self.landed and not forced:
                self.log("Disarm refused: flying")
                return False
            self.disarm(f"disarmed by {source}")
            return True
        if self.armed:
            return True
        why = None
        if self.pilot.kill:
            why = "Arm: Motor Emergency Stopped"
        elif self.radio_failsafe or not self.pilot.radio_ok:
            why = "Arm: Radio failsafe on"
        elif self.mode not in (MODE_STABILIZE, MODE_ALT_HOLD, MODE_LOITER):
            why = f"Arm: Mode not armable ({mode_name(self.mode)})"
        elif self.mode == MODE_LOITER and not self.gps_enabled:
            why = "PreArm: Need Position Estimate"  # ArduPilot won't arm in LOITER without a position
        elif self.mode in (MODE_ALT_HOLD, MODE_LOITER) and self.climb_command() > 0:
            why = "Arm: Throttle too high"
        elif self.mode == MODE_STABILIZE and not self.throttle_low():
            why = "Arm: Throttle too high"
        elif any(abs(self.pilot_channels()[ch - 1] - self.params[f"RC{ch}_TRIM"]) > self.params[f"RC{ch}_DZ"]
                 for ch in (1, 2, 4)):
            ch = next(c for c in (1, 2, 4) if abs(self.pilot_channels()[c - 1] - self.params[f"RC{c}_TRIM"])
                      > self.params[f"RC{c}_DZ"])
            why = f"Arm: {dict([(1, 'Roll'), (2, 'Pitch'), (4, 'Yaw')])[ch]} (RC{ch}) is not neutral"
        elif not self.baro_ok:
            why = "PreArm: Baro not healthy"
        elif self.params.get("BATT_ARM_VOLT", 0) > 0 and self.volts < self.params["BATT_ARM_VOLT"]:
            why = "PreArm: Battery 1 below minimum arming voltage"
        elif (self.params.get("BATT_ARM_MAH", 0) > 0
              and self.params["BATT_CAPACITY"] - self.mah_used < self.params["BATT_ARM_MAH"]):
            why = "PreArm: Battery 1 below minimum arming capacity"
        elif self._battery_failsafe_level(0.0):
            why = f"PreArm: Battery 1 {self._battery_failsafe_level(0.0)} failsafe"
        if why:
            self.log(why)
            return False
        self.armed = True
        self.ground_idle_low_for = 0.0
        self.gcs_failsafe = self.radio_failsafe = self.battery_failsafe = self.fence_breached = False
        self.log(f"Arming motors ({source})")
        return True

    def disarm(self, why: str) -> None:
        if self.armed:
            self.armed = False
            self.log(f"Disarming: {why}")

    def _send_param(self, name: str) -> None:
        if name in self.params:
            self.mav.param_value_send(name.encode()[:16], float(self.params[name]), mavlink.MAV_PARAM_TYPE_REAL32,
                                      len(self.params), list(self.params).index(name))

    # ================================================================ simulation
    def step(self, dt: float) -> None:
        """Advance the vehicle by dt (the caller has already advanced the clock)."""
        self._receive()
        self._run_pilot_events()
        self._mode_switch()
        self._failsafes(dt)
        self._physics(dt)
        self._sensors(dt)
        self._battery(dt)
        self._send_telemetry()

    def _run_pilot_events(self) -> None:
        while self.pilot.events and self.pilot.events[0][0] <= self.now():
            _, what, change = self.pilot.events.pop(0)
            change(self.pilot)
            self.log(f"pilot: {what}", statustext=False)
        if not self.pilot.authority:
            self.overrides.clear()  # A27: switching RC Override Enable low drops overrides at once
        p = self.pilot
        if p.correct_drift and not self.landed:
            # The pilot steers back over the spot (a stand-in for eyes and thumbs).
            for axis, pos, vel_wind in (("pitch", self.x, self.wind[0]), ("roll", self.y, self.wind[1])):
                want = -0.8 * pos - vel_wind
                pwm = int(max(1100, min(1900, 1500 + want / 5.0 * 500)))
                setattr(p, axis, pwm)
        elif p.correct_drift:
            p.roll = p.pitch = 1500
        if p.lower_throttle_on_touchdown and self.armed and self.landed and self.landed_for > 0.5 \
                and self.mode == MODE_LAND:
            p.throttle = 1000

    def _mode_switch(self) -> None:
        """The pilot's mode switch: a change of switch position changes mode."""
        if self.pilot.radio_ok and self.pilot.mode != self._last_pilot_mode:
            self._last_pilot_mode = self.pilot.mode
            self.set_mode(self.pilot.mode, "pilot mode switch")

    def _failsafes(self, dt: float) -> None:
        now = self.now()
        # EKF failsafe: LOITER without a position estimate (GPS lost) -> FS_EKF_ACTION 1 = LAND
        if self.armed and not self.landed and self.mode == MODE_LOITER and not self.gps_enabled:
            self.log("EKF Failsafe: changed to LAND Mode")
            self.set_mode(MODE_LAND, "EKF failsafe")
        # GCS failsafe: https://ardupilot.org/copter/docs/gcs-failsafe.html (A7)
        if (self.params["FS_GCS_ENABLE"] and self.armed and self.last_gcs_heartbeat is not None
                and not self.gcs_failsafe and now - self.last_gcs_heartbeat > self.params["FS_GCS_TIMEOUT"]):
            self.gcs_failsafe = True
            self.log("GCS Failsafe")
            if self.landed or (self.mode == MODE_STABILIZE and self.throttle_low()):
                self.disarm("GCS failsafe while landed")
            elif int(self.params.get("FS_OPTIONS", 16)) & 16 and self.mode in (MODE_STABILIZE, MODE_ALT_HOLD, MODE_LOITER):
                # events.cpp: FS_OPTIONS bit 4 (the 4.7.3 default, 16) = "Continuing Pilot Control" in
                # pilot-controlled modes. Found in SITL: with it set, nothing lands the drone.
                self.log("GCS Failsafe - Continuing Pilot Control")
            elif self.params["FS_GCS_ENABLE"] == 5:
                self.set_mode(MODE_LAND, "GCS failsafe")
        # Radio failsafe: https://ardupilot.org/copter/docs/radio-failsafe.html (A21, A25), as
        # Copter::read_radio and set_throttle_and_failsafe (radio.cpp, 4.7.3). "New input" is a receiver
        # frame OR any accepted override message, so steady overrides hide a dead receiver (found in SITL).
        # No new input for RC_FS_TIMEOUT -> failsafe; the next new input with throttle >= FS_THR_VALUE clears it.
        if self.pilot.radio_ok:
            self.last_receiver_at = now
        inputs = [x for x in (self.last_receiver_at, self.last_override_msg_at) if x is not None]
        last_input = max(inputs) if inputs else None
        if self.radio_failsafe:
            if (last_input is not None and last_input > self.radio_failsafe_at
                    and self._radio_in(3) >= self.params["FS_THR_VALUE"]):
                self.radio_failsafe, self.radio_failsafe_at = False, None
                self.log("Radio Failsafe Cleared")
        elif (self.params["FS_THR_ENABLE"] and last_input is not None
                and now - last_input > self.params["RC_FS_TIMEOUT"]):
            self.radio_failsafe, self.radio_failsafe_at = True, now
            self.log("Radio Failsafe")
            if self.armed and self.landed:
                self.disarm("radio failsafe while landed")
            elif self.armed and self.params["FS_THR_ENABLE"] == 3:
                self.set_mode(MODE_LAND, "radio failsafe")
        # Battery failsafe: https://ardupilot.org/copter/docs/failsafe-battery.html (A21, A30), as in
        # AP_BattMonitor_Backend::update_failsafes: voltage needs LOW_TIMER, capacity is immediate.
        level = self._battery_failsafe_level(dt)
        if level and self.armed and (not self.battery_failsafe or (level == "critical"
                                                                  and self.battery_failsafe_level == "low")):
            self.battery_failsafe, self.battery_failsafe_level = True, level
            self.log(f"Battery 1 is {level}")
            act = self.params["BATT_FS_CRT_ACT" if level == "critical" else "BATT_FS_LOW_ACT"]
            if act == 1 and not self.landed and self.mode != MODE_LAND:
                self.set_mode(MODE_LAND, f"battery failsafe ({level})")
        # Altitude fence: https://ardupilot.org/copter/docs/common-ac2_simple_geofence.html (A20)
        if (self.params["FENCE_ENABLE"] and int(self.params["FENCE_TYPE"]) & 1 and self.armed
                and not self.fence_breached and self.ekf_alt > self.params["FENCE_ALT_MAX"]):
            self.fence_breached = True
            self.log("Fence breached: altitude")
            if self.params["FENCE_ACTION"] == 2:
                self.set_mode(MODE_LAND, "fence")

    def _physics(self, dt: float) -> None:
        """Vertical speed follows the commanded rate with a 0.3 s lag; no aerodynamics."""
        motors = self.armed and not self.pilot.kill
        if not motors:
            if self.z > 0.0 or self.vz > 0:  # disarmed or killed in the air: it falls
                self.vz -= G * dt
            target = None
        elif self.mode in (MODE_ALT_HOLD, MODE_LOITER):
            # AltHold (and LOITER, which climbs the same way) holds the *estimated* height; the true height absorbs baro drift
            target = self.climb_command() - (self.baro_drift_rate if not self.landed else 0.0)
            if self.baro_stuck() and not self.landed:
                # D-baro-1 (SITL): the estimate doesn't rise, so AltHold's height error grows and it climbs harder
                if self.stuck_target is None:
                    self.stuck_target = self.ekf_alt
                self.stuck_target += self.climb_command() * dt
                target = min(self.params["PILOT_SPEED_UP"] / 100.0, target + 0.5 * (self.stuck_target - self.ekf_alt))
        elif self.mode == MODE_LAND:
            # https://ardupilot.org/copter/docs/land-mode.html (A12)
            target = -self.params["LAND_SPEED"] / 100.0
        else:  # STABILIZE: throttle is thrust; centre stick is roughly hover here
            target = (self.effective(3) - 1500) / 500.0 * 3.0
        if target is not None:
            if self.landed and target <= 0:
                target = 0.0
            self.vz += (target - self.vz) * min(1.0, dt / 0.3)
        # the true vertical speed, updraft included (the EKF and VFR_HUD.climb see the real motion)
        self.true_vz = self.vz + (self.updraft_mps if motors and not self.landed else 0.0)
        self.z += self.true_vz * dt
        if self.z <= 0.0:
            if self.vz < -0.05 and not self.landed:
                self.impact_speeds.append(-self.vz)
            self.z, self.vz, self.true_vz = 0.0, 0.0, 0.0
            if not self.landed:
                self.landed, self.landed_for = True, 0.0
                self.log("touchdown", statustext=False)
            else:
                self.landed_for += dt
        elif self.z > 0.02:
            self.landed = False
        self.max_z = max(self.max_z, self.z)
        # horizontal: the pilot's sticks (LAND_REPOSITION lets them steer in LAND) plus wind when airborne
        if motors and not self.landed:
            # sticks in the body frame: forward (pitch, with RC2_REVERSED: 1 = above trim is forward) and right (roll)
            fwd = self._stick(2) * (1 if int(self.params.get("RC2_REVERSED", 1)) else -1)
            right = self._stick(1)
            c, s_ = math.cos(self.yaw_rad), math.sin(self.yaw_rad)
            vx = (fwd * c - right * s_) * 5.0 + self.wind[0]
            vy = (fwd * s_ + right * c) * 5.0 + self.wind[1]
            if self.mode in (MODE_LOITER, MODE_LAND) and self.gps_enabled:
                # LOITER, and LAND with a position estimate, hold position on GPS: lean into the wind and pull
                # back to the spot. Stick outside its deadzone: LOITER flies at up to LOIT_SPEED and its target
                # moves with it (mode_loiter.cpp), so releasing the stick brakes and holds where it is then.
                speed = self.params.get("LOIT_SPEED", 300) / 100.0
                dz = self.params.get("RC2_DZ", 20) / 500.0
                f = math.copysign(max(0.0, abs(fwd) - dz) / (1 - dz), fwd) if fwd else 0.0
                r = math.copysign(max(0.0, abs(right) - dz) / (1 - dz), right) if right else 0.0
                if f or r:
                    self.loiter_x, self.loiter_y = self.x, self.y
                vx = (f * c - r * s_) * speed - 0.8 * (self.x - self.loiter_x)
                vy = (f * s_ + r * c) * speed - 0.8 * (self.y - self.loiter_y)
            self.x += vx * dt
            self.y += vy * dt
            self.pitch = math.radians((self.effective(2) - 1500) / 500.0 * 20.0)
            self.roll = math.radians((self.effective(1) - 1500) / 500.0 * 20.0)
        else:
            self.roll = self.pitch = 0.0
        self._land_and_disarm(dt)

    def _stick(self, ch: int) -> float:
        """-1..1 deflection of a stick channel from 1500 (no reversal applied)."""
        return max(-1.0, min(1.0, (self.effective(ch) - 1500) / 500.0))

    def _land_and_disarm(self, dt: float) -> None:
        if not self.armed:
            return
        if self.mode == MODE_LAND and self.landed and self.landed_for >= 1.0:
            # A12: the docs say disarm on touchdown "if the pilot's throttle is at minimum"; SITL (probes.py a12)
            # disarmed 0.4 s after touchdown with the stick centred, as mode_land.cpp reads. Default follows SITL.
            if not self.land_disarm_needs_min_throttle or self.throttle_low():
                self.disarm("landed")
                return
        # Auto-disarm after DISARM_DELAY on the ground with throttle low (any mode)
        if self.landed and self.throttle_low():
            self.ground_idle_low_for += dt
            if self.ground_idle_low_for >= self.params["DISARM_DELAY"]:
                self.disarm("auto-disarm (DISARM_DELAY)")
        else:
            self.ground_idle_low_for = 0.0

    def _battery_failsafe_level(self, dt: float) -> str:
        p = self.params
        v = self.resting_estimate() if p.get("BATT_FS_VOLTSRC", 0) == 1 else self.volts
        remaining = p["BATT_CAPACITY"] - self.mah_used
        crt_v = p["BATT_CRT_VOLT"] > 0 and v < p["BATT_CRT_VOLT"]
        low_v = p["BATT_LOW_VOLT"] > 0 and v < p["BATT_LOW_VOLT"]
        self.batt_crt_for = self.batt_crt_for + dt if crt_v else 0.0
        self.batt_low_for = self.batt_low_for + dt if low_v else 0.0
        timer = p["BATT_LOW_TIMER"]
        if (timer > 0 and self.batt_crt_for > timer) or (p.get("BATT_CRT_MAH", 0) > 0 and remaining < p["BATT_CRT_MAH"]):
            return "critical"
        if (timer > 0 and self.batt_low_for > timer) or (p.get("BATT_LOW_MAH", 0) > 0 and remaining < p["BATT_LOW_MAH"]):
            return "low"
        return ""

    def motor_outputs(self) -> List[int]:
        """PWM per motor: idle disarmed or killed; hover 0.45 (SITL model) a bit more climbing; a weak motor is
        driven harder to make the same thrust, up to MOT_SPIN_MAX 0.95 (1950 us)."""
        if not self.armed or self.pilot.kill:
            return [1000] * 4
        base = 0.0 if self.landed else 0.45 + (0.05 if self.true_vz > 0.1 else 0.0)
        return [int(1000 + 1000 * min(0.95, base / max(mul, 1e-3))) for mul in self.motor_mul]

    def baro_stuck(self) -> bool:
        return self.baro_frozen or not self.baro_ok

    def _sensors(self, dt: float) -> None:
        self.baro_dead_for = 0.0 if self.baro_ok else self.baro_dead_for + dt
        if self.baro_stuck():
            # SITL (D-baro-1): SCALED_PRESSURE and the EKF height both stay where they were. The vertical speed
            # (VFR_HUD.climb) still follows the real motion.
            return
        self.stuck_target = None
        self.baro_drift += self.baro_drift_rate * dt
        measured = self.z + self.baro_drift + self.rng.gauss(0.0, self.baro_noise)
        self.baro_alt = measured
        a = min(1.0, dt / 0.2)
        self.ekf_alt += (measured - self.ekf_alt) * a

    def _battery(self, dt: float) -> None:
        if not self.armed:
            amps = 0.5
        elif self.landed or self.pilot.kill:
            amps = 3.0
        else:
            amps = 45.0 * (1.1 if self.vz > 0.1 else 1.0)  # hover estimate with the 5200 pack (~0.8 kg)
        self.amps = amps
        self.mah_used += amps * dt / 3.6
        self.soc -= amps * dt / 3.6 / self.capacity
        self.volts = self._ocv() - amps * self.r_internal

    # ================================================================ MAVLink out
    def _due(self, name: str) -> bool:
        rate = self.rates.get(name, 0.0)
        if rate <= 0:
            return False
        now = self.now()
        if now + 1e-9 >= self._next_send[name]:
            self._next_send[name] = max(self._next_send[name] + 1.0 / rate, now)
            return True
        return False

    def _send_telemetry(self) -> None:
        if not self.telemetry_enabled:
            return
        m, now = self.mav, self.now()
        boot_ms = int(now * 1000) & 0xFFFFFFFF
        if self._due("HEARTBEAT"):
            base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            state = mavlink.MAV_STATE_ACTIVE if self.armed else mavlink.MAV_STATE_STANDBY
            m.heartbeat_send(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, base, self.mode, state)
        if self._due("ATTITUDE"):
            m.attitude_send(boot_ms, self.roll, self.pitch, self.yaw_rad + self.compass_error_rad, 0.0, 0.0, 0.0)
        if self._due("GLOBAL_POSITION_INT"):
            lat, lon = self._latlon() if self.gps_enabled else (0, 0)
            m.global_position_int_send(boot_ms, lat, lon, 0, int(self.ekf_alt * 1000), 0, 0, int(-self.true_vz * 100), 0)
        if self._due("VFR_HUD"):
            m.vfr_hud_send(0.0, 0.0, 0, int((self.effective(3) - 1000) / 10), 30.0 + self.ekf_alt, self.true_vz)
        if self._due("SCALED_PRESSURE"):
            press = self.p0_hpa * (1 - self.baro_alt / 44330.0) ** 5.255
            m.scaled_pressure_send(boot_ms, press, 0.0, 2000)
        if self._due("SYS_STATUS"):
            baro = mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
            rc = mavlink.MAV_SYS_STATUS_SENSOR_RC_RECEIVER
            gps = mavlink.MAV_SYS_STATUS_SENSOR_GPS if self.gps_enabled else 0
            present = baro | rc | gps
            health = (baro if self.baro_ok else 0) | (0 if self.radio_failsafe else rc) | gps  # GCS.cpp: !in_rc_failsafe()
            m.sys_status_send(present, present, health, 300, int(self.volts * 1000), int(self.amps * 100),
                              int(max(0.0, self.soc) * 100), 0, 0, 0, 0, 0, 0)
        if self._due("BATTERY_STATUS"):
            m.battery_status_send(0, 0, 0, 2500, [65535] * 10, int(self.amps * 100), int(self.mah_used), -1,
                                  int(max(0.0, self.soc) * 100))
        if self._due("RC_CHANNELS"):
            # Sent with or without a receiver (GCS_Common send_rc_channels); a lost radio shows held values.
            # A26 (SITL): get_radio_in reports the overridden value on an overridden channel.
            n = len(self.pilot_channels())
            ch = [self._radio_in(i) for i in range(1, n + 1)] + [0] * (18 - n)
            m.rc_channels_send(boot_ms, n, *ch, 200)
        if self._due("SERVO_OUTPUT_RAW"):
            m.servo_output_raw_send(int(now * 1e6) & 0xFFFFFFFF, 0, *self.motor_outputs(), *([0] * 4))
        if self._due("EKF_STATUS_REPORT"):
            # SITL: with the baro dead, EKF3 kept its vertical flags for 5.0 s (SYS_STATUS said unhealthy at once)
            vert_ok = self.baro_ok or self.baro_dead_for < 5.0
            flags = EKF_ATTITUDE | ((EKF_VELOCITY_VERT | EKF_POS_VERT_ABS) if vert_ok else 0)
            if self.gps_enabled:
                flags |= EKF_VELOCITY_HORIZ | EKF_POS_HORIZ_REL | EKF_POS_HORIZ_ABS
            m.ekf_status_report_send(flags, 0.1, 0.1, 0.1, 0.0, 0.0)
        if self._due("GPS_RAW_INT"):
            if self.gps_enabled:
                lat, lon = self._latlon()
                m.gps_raw_int_send(int(now * 1e6), 3, lat, lon, 30000, 90, 120, 0, 0, 12)
            else:
                m.gps_raw_int_send(int(now * 1e6), 0, 0, 0, 0, 65535, 65535, 0, 0, 0)
        if self._due("EXTENDED_SYS_STATE"):
            state = (LANDED_ON_GROUND if self.landed or not self.armed
                     else LANDED_LANDING if self.mode == MODE_LAND else LANDED_IN_AIR)
            m.extended_sys_state_send(0, state)

    def _latlon(self) -> Tuple[int, int]:
        lat = HOME[0] + self.x / 111_195.0
        lon = HOME[1] + self.y / (111_195.0 * math.cos(math.radians(HOME[0])))
        return int(lat * 1e7), int(lon * 1e7)

    # ================================================================ test conveniences
    def overrides_seen(self) -> List[Tuple[float, int]]:
        """(time, ch3 value) of every RC_CHANNELS_OVERRIDE received."""
        return [(t, m.chan3_raw) for t, m in self.received if m.get_type() == "RC_CHANNELS_OVERRIDE"]

    def overrides_on_other_channels(self) -> List[Tuple[float, int, int]]:
        """Any override message that tried to *hold* a channel other than 3 (non-zero on 1-8)."""
        out = []
        for t, m in self.received:
            if m.get_type() == "RC_CHANNELS_OVERRIDE":
                for i in (1, 2, 4, 5, 6, 7, 8):
                    v = getattr(m, f"chan{i}_raw")
                    if v not in (0, 65535):
                        out.append((t, i, v))
        return out

    def distance_from_takeoff(self) -> float:
        return math.hypot(self.x, self.y)
