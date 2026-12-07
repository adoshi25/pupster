"""Read-only inventory of the flight controller: firmware, version, board, sensors, receiver.

    python -m flight.hw.inventory --port /dev/ttyACM0 --props-off-battery-unplugged

Run it ONLY with the student's explicit OK, flight controller on USB, props OFF,
drone battery unplugged (CONTEXT.md safety rule 2). It never lists or scans
ports: you name the port.

How it stays read-only: every byte goes through `guarded_write()`, which
decodes the frame it is handed and refuses it before writing unless it is one
of a few whitelisted read requests:
- MSP v1 (Betaflight): requests with no payload for API/variant/version/board/
  build info, status, RC channels and RX config. No MSP_SET_*, no EEPROM write.
- MAVLink v2 (ArduPilot): COMMAND_LONG MAV_CMD_REQUEST_MESSAGE for a few
  telemetry messages, and PARAM_REQUEST_READ. No heartbeat is sent (so
  ArduPilot's GCS failsafe never starts watching it), no commands, no params set.

The rest of this module is parsing. Tests use a fake serial object.
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Protocol

from pymavlink.dialects.v20 import ardupilotmega as mavlink

# ---------------------------------------------------------------- MSP (Betaflight)
MSP_API_VERSION, MSP_FC_VARIANT, MSP_FC_VERSION, MSP_BOARD_INFO, MSP_BUILD_INFO = 1, 2, 3, 4, 5
MSP_RX_CONFIG, MSP_STATUS, MSP_RC, MSP_STATUS_EX = 44, 101, 105, 150
MSP_READ_WHITELIST = {MSP_API_VERSION, MSP_FC_VARIANT, MSP_FC_VERSION, MSP_BOARD_INFO, MSP_BUILD_INFO,
                      MSP_RX_CONFIG, MSP_STATUS, MSP_RC, MSP_STATUS_EX}
MSP_SENSOR_BITS = {"accelerometer": 0, "barometer": 1, "compass": 2, "gps": 3, "rangefinder": 4, "gyro": 5}

# ---------------------------------------------------------------- MAVLink (ArduPilot)
MAV_REQUEST_WHITELIST = {mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, mavlink.MAVLINK_MSG_ID_SYS_STATUS,
                         mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, mavlink.MAVLINK_MSG_ID_RC_CHANNELS}
MAV_SENSOR_BITS = {"gyro": mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO, "accelerometer": mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL,
                   "compass": mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG,
                   "barometer": mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE,
                   "gps": mavlink.MAV_SYS_STATUS_SENSOR_GPS, "rc receiver": mavlink.MAV_SYS_STATUS_SENSOR_RC_RECEIVER}
_sleep = time.sleep  # replaced by tests
INVENTORY_SYSID = 254  # not the GCS sysid (255): ArduPilot's GCS failsafe never watches this tool


class SerialLike(Protocol):
    def write(self, data: bytes) -> int: ...
    def read(self, n: int) -> bytes: ...


class WriteRefused(PermissionError):
    """A frame that isn't a whitelisted read request. Nothing was written."""


def msp_request(cmd: int) -> bytes:
    """An MSP v1 request frame with no payload: $M< size cmd checksum."""
    size = 0
    return b"$M<" + bytes([size, cmd, size ^ cmd])


def _check_msp(frame: bytes) -> str:
    if len(frame) != 6 or frame[:3] != b"$M<":
        raise WriteRefused("MSP frame must be exactly one request with no payload ($M< 0 cmd crc)")
    size, cmd, crc = frame[3], frame[4], frame[5]
    if size != 0:
        raise WriteRefused(f"MSP command {cmd} carries a payload ({size} bytes): only empty read requests allowed")
    if crc != size ^ cmd:
        raise WriteRefused("MSP checksum wrong")
    if cmd not in MSP_READ_WHITELIST:
        raise WriteRefused(f"MSP command {cmd} is not a whitelisted read request ({sorted(MSP_READ_WHITELIST)})")
    return f"MSP read {cmd}"


def _check_mavlink(frame: bytes) -> str:
    parser = mavlink.MAVLink(None)
    try:
        msgs = parser.parse_buffer(frame) or []
    except mavlink.MAVError as e:
        raise WriteRefused(f"not a valid MAVLink frame: {e}") from None
    if len(msgs) != 1 or len(msgs[0].get_msgbuf()) != len(frame):
        raise WriteRefused("exactly one MAVLink message per write")
    m = msgs[0]
    kind = m.get_type()
    if kind == "COMMAND_LONG" and m.command == mavlink.MAV_CMD_REQUEST_MESSAGE:
        if int(m.param1) in MAV_REQUEST_WHITELIST:
            return f"MAVLink request message {int(m.param1)}"
        raise WriteRefused(f"REQUEST_MESSAGE for message {int(m.param1)} is not whitelisted")
    if kind == "PARAM_REQUEST_READ":
        return "MAVLink param read"
    raise WriteRefused(f"MAVLink {kind} is not a whitelisted read request")


def guarded_write(port: SerialLike, frame: bytes, log: Optional[List[str]] = None) -> None:
    """The ONLY function in this module that writes to the port. Refuses before writing."""
    frame = bytes(frame)
    if frame[:3] == b"$M<":
        what = _check_msp(frame)
    elif frame[:1] in (b"\xfd", b"\xfe"):
        what = _check_mavlink(frame)
    else:
        raise WriteRefused("unknown protocol: only MSP v1 and MAVLink read requests are allowed")
    port.write(frame)
    if log is not None:
        log.append(what)


# ================================================================ the report
@dataclass
class Inventory:
    firmware: str = "unknown"  # "Betaflight", "ArduPilot", or "unknown"
    version: str = "unknown"
    board: str = "unknown"
    sensors: Dict[str, bool] = field(default_factory=dict)
    receiver: str = "unknown"
    gps: str = "unknown"
    notes: List[str] = field(default_factory=list)

    def text(self) -> str:
        found = ", ".join(k for k, v in self.sensors.items() if v) or "none reported"
        missing = ", ".join(k for k, v in self.sensors.items() if not v) or "none"
        lines = [f"firmware:  {self.firmware} {self.version}", f"board:     {self.board}",
                 f"sensors:   found {found}; not found {missing}", f"GPS:       {self.gps}",
                 f"receiver:  {self.receiver}"]
        lines += [f"note:      {n}" for n in self.notes]
        return "\n".join(lines)


# ================================================================ reading
class _Reader:
    def __init__(self, port: SerialLike, clock: Callable[[], float], timeout_s: float) -> None:
        self.port, self.clock, self.timeout_s = port, clock, timeout_s
        self.buf = b""

    def fill(self) -> None:
        data = self.port.read(512)
        if data:
            self.buf += data

    def msp_reply(self, cmd: int) -> Optional[bytes]:
        deadline = self.clock() + self.timeout_s
        while self.clock() < deadline:
            self.fill()
            i = self.buf.find(b"$M>")
            while i >= 0 and len(self.buf) >= i + 6:
                size, c = self.buf[i + 3], self.buf[i + 4]
                if len(self.buf) < i + 6 + size:
                    break
                payload = self.buf[i + 5:i + 5 + size]
                crc = self.buf[i + 5 + size]
                self.buf = self.buf[i + 6 + size:]
                chk = size ^ c
                for b in payload:
                    chk ^= b
                if c == cmd and chk == crc:
                    return payload
                i = self.buf.find(b"$M>")
            if not self.port_has_more():
                _sleep(0.01)
        return None

    def port_has_more(self) -> bool:
        return bool(getattr(self.port, "in_waiting", 0))


def detect_mavlink(port: SerialLike, clock: Callable[[], float], listen_s: float) -> List[object]:
    """Listen (without writing anything) for MAVLink messages; ArduPilot heartbeats unprompted."""
    parser = mavlink.MAVLink(None)
    parser.robust_parsing = True
    msgs: List[object] = []
    deadline = clock() + listen_s
    while clock() < deadline:
        data = port.read(512)
        if data:
            msgs += [m for m in parser.parse_buffer(data) or [] if m.get_type() != "BAD_DATA"]
            if any(m.get_type() == "HEARTBEAT" for m in msgs):
                break
        else:
            _sleep(0.01)
    return msgs


def inventory_mavlink(port: SerialLike, first: List[object], clock: Callable[[], float],
                      timeout_s: float, log: Optional[List[str]] = None) -> Inventory:
    inv = Inventory(firmware="ArduPilot")
    hb = next(m for m in first if m.get_type() == "HEARTBEAT")
    if hb.autopilot != mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
        inv.firmware = f"MAVLink autopilot {hb.autopilot} (not ArduPilot)"
    sysid = hb.get_srcSystem()

    class _W:
        def __init__(self):
            self.frames: List[bytes] = []

        def write(self, b):
            self.frames.append(bytes(b))

    w = _W()
    enc = mavlink.MAVLink(w, srcSystem=INVENTORY_SYSID, srcComponent=mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
    for msg_id in sorted(MAV_REQUEST_WHITELIST):
        enc.command_long_send(sysid, 1, mavlink.MAV_CMD_REQUEST_MESSAGE, 0, msg_id, 0, 0, 0, 0, 0, 0)
    for frame in w.frames:
        guarded_write(port, frame, log)
    parser = mavlink.MAVLink(None)
    parser.robust_parsing = True
    got: Dict[str, object] = {}
    deadline = clock() + timeout_s
    while clock() < deadline and not {"AUTOPILOT_VERSION", "SYS_STATUS", "RC_CHANNELS", "GPS_RAW_INT"} <= set(got):
        data = port.read(512)
        if data:
            for m in parser.parse_buffer(data) or []:
                if m.get_type() != "BAD_DATA":
                    got[m.get_type()] = m
        else:
            _sleep(0.01)
    av = got.get("AUTOPILOT_VERSION")
    if av is not None:
        v = av.flight_sw_version
        inv.version = f"{(v >> 24) & 0xFF}.{(v >> 16) & 0xFF}.{(v >> 8) & 0xFF}"
        inv.board = f"board id {av.board_version >> 16} (ArduPilot APJ id; RadiolinkF405 expected)"
    for t in (s for s in first if s.get_type() == "STATUSTEXT"):
        text = t.text if isinstance(t.text, str) else t.text.decode(errors="replace")
        if "F405" in text or "Radiolink" in text:
            inv.board = text.strip("\x00")
    ss = got.get("SYS_STATUS")
    if ss is not None:
        inv.sensors = {name: bool(ss.onboard_control_sensors_present & bit) for name, bit in MAV_SENSOR_BITS.items()}
    else:
        inv.notes.append("no SYS_STATUS reply: sensors unknown")
    gps = got.get("GPS_RAW_INT")
    if gps is not None:
        inv.gps = ("not detected (fix type 0, NO_GPS)" if gps.fix_type == 0 else
                   f"detected, fix type {gps.fix_type}, {gps.satellites_visible} satellites")
    rc = got.get("RC_CHANNELS")
    if rc is not None:
        live = [getattr(rc, f"chan{i}_raw") for i in range(1, 19)][: rc.chancount]
        inv.receiver = (f"{rc.chancount} channels, rssi {rc.rssi}: {live[:8]}" if rc.chancount else
                        "no RC channels (receiver not bound / not connected?)")
    return inv


def inventory_msp(port: SerialLike, clock: Callable[[], float], timeout_s: float,
                  log: Optional[List[str]] = None) -> Optional[Inventory]:
    r = _Reader(port, clock, timeout_s)

    def ask(cmd: int) -> Optional[bytes]:
        guarded_write(port, msp_request(cmd), log)
        return r.msp_reply(cmd)

    api = ask(MSP_API_VERSION)
    if api is None:
        return None
    inv = Inventory()
    variant = ask(MSP_FC_VARIANT)
    inv.firmware = {"BTFL": "Betaflight", "INAV": "INAV"}.get((variant or b"").decode(errors="replace"),
                                                             f"MSP firmware {variant!r}")
    ver = ask(MSP_FC_VERSION)
    if ver and len(ver) >= 3:
        inv.version = f"{ver[0]}.{ver[1]}.{ver[2]}"
    board = ask(MSP_BOARD_INFO)
    if board and len(board) >= 4:
        inv.board = board[:4].decode(errors="replace")
        if len(board) >= 9:
            n = board[8]
            if len(board) >= 9 + n and n:
                inv.board += f" ({board[9:9 + n].decode(errors='replace')})"
    status = ask(MSP_STATUS)
    if status and len(status) >= 6:
        sensors = struct.unpack_from("<H", status, 4)[0]
        inv.sensors = {name: bool(sensors & (1 << bit)) for name, bit in MSP_SENSOR_BITS.items()}
        inv.gps = "detected" if inv.sensors.get("gps") else "not detected"
    rc = ask(MSP_RC)
    if rc and len(rc) >= 2:
        chans = list(struct.unpack_from(f"<{len(rc) // 2}H", rc))
        plausible = [c for c in chans if 885 <= c <= 2115]
        inv.receiver = (f"{len(chans)} channels: {chans[:8]}" + ("" if len(plausible) >= 4 else
                        " (values look idle: receiver bound and transmitter on?)"))
    return inv


def take_inventory(port: SerialLike, clock: Callable[[], float] = time.monotonic, listen_s: float = 2.0,
                   timeout_s: float = 2.0, log: Optional[List[str]] = None) -> Inventory:
    """Listen for ArduPilot first (no writes); if silent, ask over MSP (Betaflight)."""
    first = detect_mavlink(port, clock, listen_s)
    if any(m.get_type() == "HEARTBEAT" for m in first):
        return inventory_mavlink(port, first, clock, timeout_s, log)
    inv = inventory_msp(port, clock, timeout_s, log)
    if inv is None:
        return Inventory(notes=["no MAVLink heartbeat and no MSP reply: wrong port or baud, or the board is in DFU mode"])
    return inv


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Read-only flight controller inventory. Props OFF, battery unplugged.")
    ap.add_argument("--port", required=True, help="serial port, e.g. /dev/ttyACM0 or COM5 (never auto-detected)")
    ap.add_argument("--baud", type=int, default=115200)
    bench = ap.add_mutually_exclusive_group()
    bench.add_argument("--props-off-battery-unplugged", action="store_true",
                       help="confirms the props are off and the drone battery is unplugged")
    bench.add_argument("--props-off-battery-in", action="store_true",
                       help="confirms the props are off with the drone battery IN (to see a GPS/receiver fed from it)")
    args = ap.parse_args(argv)
    if not (args.props_off_battery_unplugged or args.props_off_battery_in):
        print("refused: pass --props-off-battery-unplugged (or --props-off-battery-in) once the props are OFF")
        return 2
    try:
        import serial  # noqa: F401  (pyserial)
    except ImportError:
        print("pyserial is not installed: .venv/bin/pip install pyserial")
        return 2
    from .serial_transport import BENCH, BENCH_POWERED, open_serial

    mode = BENCH_POWERED if args.props_off_battery_in else BENCH
    with open_serial(args.port, args.baud, hardware=mode, timeout=0.05) as port:
        log: List[str] = []
        inv = take_inventory(port, log=log)
    print(inv.text())
    print(f"(sent {len(log)} whitelisted read requests: {', '.join(sorted(set(log)))})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
