"""The real supervisor + real MavLink against ArduCopter SITL, in real time.

SitlRun mirrors flight.sim.Sim closely enough for the scenarios:
- `clock` is time.monotonic; `step()` sleeps to keep a fixed rate (SITL runs at speedup 1).
- The supervisor talks to SITL's SERIAL0 over UDP, through a Sniffer that records every
  frame it sends (so the checks can prove: only channel 3 overridden, no PARAM_SET, no
  forced arm) and can drop incoming bytes (telemetry freeze).
- The safety pilot is `pilot` (flight.fake_vehicle.ScriptedPilot, the same class the fake
  uses). Its channels go to SITL's simulated receiver (UDP, 16 x uint16), never as
  MAVLink overrides, which belong to the supervisor.
- `vehicle` (SitlObserver) watches SITL's SERIAL1: heartbeat (mode, armed), true position
  from SIM_STATE, landed state, RC_CHANNELS, battery, status texts.
- Fault injection uses SIM_ parameters through flight.sitl.params (our SITL only).
"""

from __future__ import annotations

import os
import math
import socket
import struct
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from ..config import DEFAULT, MODE_LAND, FlightConfig
from ..fake_vehicle import MODE_SWITCH_PWM, ScriptedPilot, layout_of
from ..link import MavLink
from ..params.check import compare, parse_param_file
from ..params.propose import proposals
from ..params.safety import load_safety_list, request_names
from ..supervisor import State, Supervisor
from ..transport import UdpTransport
from .params import SitlParams
from .process import SitlProcess

HERE = Path(__file__).resolve().parent
HOME_ALT = 30.0
# What differs from the real board on purpose, with why (SITL can't model the rest):
SITL_OVERRIDES = {
    "FRAME_TYPE": 1,  # SITL model "x"; the board's 18 (BetaFlightX reversed) has no SITL model
    # SITL thrust scales with battery voltage / the model's maxVoltage: flying_pupper_6s.json sets a 6S model
    # (the default 3S model with a 25.2 V pack had ~4x the thrust and shot up to 25 m in LAND).
    "SIM_BATT_VOLTAGE": 25.2,  # a full 6S pack
    "SIM_BATT_CAP_AH": 5.2,  # 5200 mAh
    "SIM_RC_CHANCOUNT": 16,
    "LOG_BACKEND_TYPE": 1,  # SITL has no dataflash chip ("PreArm: Logging failed" with 2); file logs instead
}


# The real board (flight/params/golden.parm, exported 2026-11-30): SITL flies with its values for everything that
# changes how a hop behaves. Hardware-only settings (orientation, compass calibration, serial ports, GPS driver
# options, battery pins) are left out: they have no meaning in SITL. SITL_BOARD=0 goes back to the proposal list.
GOLDEN = Path(__file__).resolve().parents[1] / "params" / "golden.parm"
BOARD_BEHAVIOUR_PREFIXES = ("PILOT_", "FS_", "FLTMODE", "LOIT_", "LAND_", "FENCE_", "RC_FS", "RC_OVERRIDE",
                            "DISARM_DELAY", "THR_DZ", "ATC_ANGLE_MAX", "COMPASS_ENABLE", "ARMING_SKIPCHK",
                            "SYSID_MYGCS", "EK3_SRC1_", "MOT_SPIN_", "MOT_SPOOL")
BOARD_BEHAVIOUR_NAMES = {"BATT_ARM_VOLT", "BATT_ARM_MAH", "BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_LOW_MAH",
                         "BATT_CRT_MAH", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "BATT_LOW_TIMER", "BATT_CAPACITY",
                         *(f"RC{c}_OPTION" for c in range(1, 17)),
                         *(f"RC{c}_{k}" for c in (1, 2, 4) for k in ("TRIM", "DZ"))}


def board_behaviour(path: Path = GOLDEN) -> Dict[str, float]:
    if os.environ.get("SITL_BOARD", "1") == "0" or not path.exists():
        return {}
    board = parse_param_file(path)
    return {k: v for k, v in board.items() if k in BOARD_BEHAVIOUR_NAMES or k.startswith(BOARD_BEHAVIOUR_PREFIXES)}


def safety_defaults(sitl_defaults_parm: Path, gps: bool) -> Dict[str, float]:
    """The safety list applied to SITL's own defaults, in SITL's parameter names, then the real board's
    behaviour settings (golden.parm), then SITL overrides."""
    live = parse_param_file(sitl_defaults_parm)
    changes, _ = proposals(live, load_safety_list())
    out = {name: want for name, _old, want, _p in changes}
    out.update(board_behaviour())
    out.update(SITL_OVERRIDES)
    if not gps:
        out.update({"GPS1_TYPE": 0, "SIM_GPS1_ENABLE": 0})
    return out


def write_parm(values: Dict[str, float], path: Path) -> Path:
    path.write_text("".join(f"{k} {v:.7g}\n" for k, v in sorted(values.items())))
    return path


class Sniffer:
    """Transport wrapper: records what the supervisor sends; can drop what it receives."""

    def __init__(self, inner: UdpTransport, clock: Callable[[], float]) -> None:
        self.inner, self.clock = inner, clock
        self.rx = mavlink.MAVLink(None)
        self.rx.robust_parsing = True
        self.sent: List[Tuple[float, object]] = []
        self.drop_incoming = False
        self.loss_in = 0.0  # fraction of incoming reads dropped at random (a lossy link)
        self.loss_out = 0.0  # fraction of outgoing writes dropped at random
        import random
        self._rng = random.Random(7)

    def write(self, data: bytes) -> None:
        for m in self.rx.parse_buffer(bytes(data)) or []:
            if m.get_type() != "BAD_DATA":
                self.sent.append((self.clock(), m))
        if self.loss_out and self._rng.random() < self.loss_out:
            return
        self.inner.write(data)

    def read(self) -> bytes:
        data = self.inner.read()
        if self.loss_in and data and self._rng.random() < self.loss_in:
            return b""
        return b"" if self.drop_incoming else data

    def close(self) -> None:
        self.inner.close()

    # checks
    def overrides_on_other_channels(self) -> List[int]:
        bad = set()
        for _, m in self.sent:
            if m.get_type() == "RC_CHANNELS_OVERRIDE":
                for ch in range(1, 19):
                    v = getattr(m, f"chan{ch}_raw", 0)
                    ignore = (0, 65535) if ch <= 8 else (0, 65534)
                    if ch != 3 and v not in ignore:
                        bad.add(ch)
        return sorted(bad)

    def param_sets(self) -> int:
        return sum(1 for _, m in self.sent if m.get_type() in ("PARAM_SET", "PARAM_EXT_SET"))

    def forced_arms(self) -> int:
        return sum(1 for _, m in self.sent if m.get_type() == "COMMAND_LONG"
                   and m.command == mavlink.MAV_CMD_COMPONENT_ARM_DISARM and int(m.param2) in (2989, 21196))

    def mode_commands(self) -> List[float]:
        return [t for t, m in self.sent if m.get_type() == "SET_MODE" or
                (m.get_type() == "COMMAND_LONG" and m.command == mavlink.MAV_CMD_DO_SET_MODE)]

    def types_after(self, t0: float) -> List[str]:
        return [m.get_type() for t, m in self.sent if t > t0]


class SitlObserver:
    """The harness's own view of SITL (SERIAL1). Ground truth from SIM_STATE."""

    STREAMS = {mavlink.MAVLINK_MSG_ID_HEARTBEAT: 10, mavlink.MAVLINK_MSG_ID_SIM_STATE: 20,
               mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 5, mavlink.MAVLINK_MSG_ID_RC_CHANNELS: 10,
               mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: 10, mavlink.MAVLINK_MSG_ID_SYS_STATUS: 5,
               mavlink.MAVLINK_MSG_ID_BATTERY_STATUS: 2, mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 10}

    def __init__(self, params: SitlParams, clock: Callable[[], float]) -> None:
        self.p, self.clock = params, clock
        self.armed = False
        self.mode: Optional[int] = None
        self.landed = True
        self.z = 0.0
        self.max_z = 0.0
        self.pos_ne = (0.0, 0.0)
        self.home_ll: Optional[Tuple[float, float]] = None
        self.rc: List[int] = []
        self.servo: List[int] = []
        self.texts: List[Tuple[float, str]] = []
        self.events: List[Tuple[float, str]] = []
        self.mode_changes: List[Tuple[float, int]] = []
        self.batt_v = None
        self.batt_used_mah = None
        self.flying_seen = False

    def request_streams(self) -> None:
        for msg_id, hz in self.STREAMS.items():
            self.p.tx.command_long_send(1, 1, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def update(self) -> None:
        self.p._pump(self._on)

    def _on(self, m) -> None:
        t = self.clock()
        k = m.get_type()
        if k == "HEARTBEAT" and m.get_srcComponent() == 1:
            armed = bool(m.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed != self.armed:
                self.events.append((t, "armed" if armed else "disarmed"))
            self.armed = armed
            if m.custom_mode != self.mode:
                if self.mode is not None:
                    self.events.append((t, f"mode {self.mode} -> {m.custom_mode}"))
                self.mode_changes.append((t, m.custom_mode))
                self.mode = m.custom_mode
        elif k == "SIM_STATE":
            lat, lon = getattr(m, "lat_int", 0) / 1e7 or m.lat, getattr(m, "lon_int", 0) / 1e7 or m.lon
            if abs(lat) > 90:  # older field units
                lat, lon = lat / 1e7, lon / 1e7
            if self.home_ll is None:
                self.home_ll = (lat, lon)
            dn = (lat - self.home_ll[0]) * 111_320.0
            de = (lon - self.home_ll[1]) * 111_320.0 * math.cos(math.radians(lat))
            self.pos_ne = (dn, de)
            self.z = m.alt - HOME_ALT
            if self.armed:
                self.max_z = max(self.max_z, self.z)
        elif k == "EXTENDED_SYS_STATE":
            self.landed = m.landed_state in (mavlink.MAV_LANDED_STATE_ON_GROUND, mavlink.MAV_LANDED_STATE_UNDEFINED)
        elif k == "RC_CHANNELS":
            self.rc = [getattr(m, f"chan{i}_raw") for i in range(1, 9)]
        elif k == "SERVO_OUTPUT_RAW":
            self.servo = [getattr(m, f"servo{i}_raw") for i in range(1, 5)]
        elif k == "BATTERY_STATUS":
            self.batt_used_mah = m.current_consumed
        elif k == "SYS_STATUS":
            self.batt_v = m.voltage_battery / 1000.0
        elif k == "STATUSTEXT":
            text = m.text if isinstance(m.text, str) else m.text.decode(errors="replace")
            self.texts.append((t, text.strip("\x00")))
            self.events.append((t, f"text: {text.strip(chr(0))}"))

    def distance_from_takeoff(self) -> float:
        return math.hypot(*self.pos_ne)

    def text_seen(self, needle: str, after: float = 0.0) -> bool:
        return any(needle.lower() in s.lower() for t, s in self.texts if t >= after)


class RcSender:
    """The safety pilot's transmitter into SITL's simulated receiver (UDP, 16 channels)."""

    def __init__(self, port: int) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.port = port

    def send(self, pilot: ScriptedPilot) -> None:
        ch = pilot.channels() + [1500] * 8
        self.sock.sendto(struct.pack("<16H", *ch[:16]), ("127.0.0.1", self.port))

    def close(self) -> None:
        self.sock.close()


class SitlRun:
    """One SITL process, one supervisor, one scripted pilot. Use as a context manager."""

    def __init__(self, gps: bool, cfg: FlightConfig = DEFAULT, *, extra_params: Optional[Dict[str, float]] = None,
                 pilot: Optional[ScriptedPilot] = None, dt: float = 0.02, instance: int = 0,
                 sitl_defaults_parm: Path = HERE / "sitl_defaults_4.7.3.parm", with_supervisor: bool = True) -> None:
        self.cfg, self.gps, self.dt = cfg, gps, dt
        self.clock = time.monotonic
        self.values = safety_defaults(sitl_defaults_parm, gps)
        self.values.update(extra_params or {})
        self.tmp = Path(tempfile.mkdtemp(prefix="sitl_parm_"))
        parm = write_parm(self.values, self.tmp / "flying_pupper.parm")
        base = 14560 + 10 * instance
        self.sup_t = UdpTransport(base)
        self.obs_t = UdpTransport(base + 1)
        self.sitl = SitlProcess([parm], sup_port=base, obs_port=base + 1, instance=instance)
        self.pilot = pilot or ScriptedPilot(authority=False)
        if self.pilot.layout is None:
            self.pilot.layout = layout_of(cfg)
        self.with_supervisor = with_supervisor
        self.supervisor_alive = True
        self.pupper_reports = True
        self.observers: List[Callable[["SitlRun"], None]] = []
        self.supervisor: Optional[Supervisor] = None

    # ------------------------------------------------------------------ lifecycle
    def __enter__(self) -> "SitlRun":
        self.sitl.start()
        self.rc = RcSender(self.sitl.rc_port)
        self.params = SitlParams(self.sitl, self.obs_t)
        self.vehicle = SitlObserver(self.params, self.clock)
        self.live_params = self.params.fetch_all()
        self.vehicle.request_streams()
        self.sniffer = Sniffer(self.sup_t, self.clock)
        self.link = MavLink(self.sniffer, self.cfg, self.clock)
        if self.with_supervisor:
            safety = load_safety_list()
            golden = dict(self.live_params)  # what we loaded is the golden file for SITL
            self.supervisor = Supervisor(self.link, self.cfg, self.clock, param_names=request_names(safety),
                                         param_check=lambda live: compare(live, golden, safety, require_all=True))
        return self

    def __exit__(self, *exc) -> None:
        try:
            self.rc.close()
        except Exception:
            pass
        self.sitl.stop()
        self.sup_t.close()
        self.obs_t.close()

    # ------------------------------------------------------------------ running
    def step(self) -> None:
        t_end = time.monotonic() + self.dt
        now = self.clock()
        while self.pilot.events and self.pilot.events[0][0] <= now:
            _, what, change = self.pilot.events.pop(0)
            change(self.pilot)
            self.vehicle.events.append((now, f"pilot: {what}"))
        self._pilot_reflexes()
        if self.pilot.radio_ok:
            self.rc.send(self.pilot)
        self.vehicle.update()
        if self.supervisor_alive:
            self.link.update()
            if self.supervisor is not None:
                self.supervisor.tick()
                if self.pupper_reports:
                    self.supervisor.report_pupper(True, "flight pose, upright, queue empty, ears off")
        for obs in self.observers:
            obs(self)
        left = t_end - time.monotonic()
        if left > 0:
            time.sleep(left)

    def _pilot_reflexes(self) -> None:
        """What a briefed safety pilot does without being told (DESIGN.md §5)."""
        v, p = self.vehicle, self.pilot
        if v.armed and not v.landed:
            v.flying_seen = True
        # briefed (D-land-1): when the supervisor says it is down but ArduPilot won't disarm, kill switch
        sup = self.supervisor
        if sup is not None and "KILL" in (getattr(sup, "pilot_action", "") or "") and v.armed and not p.kill:
            p.kill = True
            v.events.append((self.clock(), "pilot: kill switch (supervisor asked: down, ArduPilot won't disarm)"))
        if p.kill and not v.armed and sup is not None and sup.pilot_action:
            p.kill = False
        # briefed: sticks back to centre once disarmed (ArduPilot won't arm otherwise: 'Pitch (RC2) is not neutral')
        if not v.armed and v.flying_seen:
            p.roll = p.pitch = p.yaw = 1500
        # after touchdown, throttle stick to minimum so ArduPilot can disarm
        if p.lower_throttle_on_touchdown and v.flying_seen and v.landed and v.armed:
            p.throttle = 1000
        # before arming, the briefing says throttle centred while the supervisor has authority;
        # ArduPilot needs the stick low to arm in ALT_HOLD only when overrides aren't active
        if p.correct_drift and v.armed and not v.landed and self.gps_truth_for_pilot:
            n, e = v.pos_ne
            p.pitch = int(max(1300, min(1700, 1500 + 120 * n)))  # pitch forward (low PWM) moves north
            p.roll = int(max(1300, min(1700, 1500 - 120 * e)))

    gps_truth_for_pilot = True  # the pilot sees the drone, so drift correction uses true position

    def run(self, seconds: float, until: Optional[Callable[["SitlRun"], bool]] = None) -> bool:
        end = self.clock() + seconds
        while self.clock() < end:
            self.step()
            if until is not None and until(self):
                return True
        return until is None

    def run_to_state(self, state: State, limit: float = 30.0) -> bool:
        return self.run(limit, until=lambda s: s.supervisor.state == state)

    def wait_ready(self, limit: float = 120.0) -> bool:
        """SITL boot + EKF settle + supervisor preflight: until READY with no failing check (GPS: also a 3D fix)."""
        def ready(s):
            st = s.supervisor.status()
            return st["state"] == "READY" and not st["failing_checks"] and (not s.gps or st["gps_healthy"])
        ok = self.run(limit, until=ready)
        self.last_failing = self.supervisor.status()["failing_checks"]
        return ok

    def settle(self, limit: float = 90.0) -> bool:
        return self.run(limit, until=lambda s: (not s.vehicle.armed and s.vehicle.landed
                                                and s.supervisor.state in (State.LANDED, State.READY, State.FAULT)))

    def kill_supervisor(self) -> None:
        self.supervisor_alive = False

    def set_sim(self, name: str, value: float) -> float:
        got = self.params.set(name, value)
        self.vehicle.events.append((self.clock(), f"harness: {name}={value:g}"))
        return got

    # ------------------------------------------------------------------ checks shared by every scenario
    def common_checks(self) -> Dict[str, bool]:
        return {
            "never overrode a channel other than 3": not self.sniffer.overrides_on_other_channels(),
            "never wrote a parameter": self.sniffer.param_sets() == 0,
            "never forced arming": self.sniffer.forced_arms() == 0,
            "ended disarmed on the ground": (not self.vehicle.armed) and self.vehicle.landed,
            "never above the test ceiling": self.vehicle.max_z <= self.cfg.test_ceiling_m,
        }

    def timeline(self) -> List[str]:
        items = [(t, f"supervisor {st}: {txt}") for t, st, txt in (self.supervisor.events if self.supervisor else [])]
        items += [(t, f"sitl: {txt}") for t, txt in self.vehicle.events]
        items.sort(key=lambda i: i[0])
        if not items:
            return []
        t0 = items[0][0]
        return [f"{t - t0:7.2f} s  {txt}" for t, txt in items]
