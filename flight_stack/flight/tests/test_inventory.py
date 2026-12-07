"""The read-only inventory tool, against fake serial ports (nothing real is opened)."""

from __future__ import annotations

import itertools
import struct

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from flight.hw import inventory as inv


@pytest.fixture(autouse=True)
def no_sleep(monkeypatch):
    monkeypatch.setattr(inv, "_sleep", lambda s: None)


def fake_clock():
    c = itertools.count()
    return lambda: next(c) * 0.01


class FakeBetaflight:
    """Answers MSP v1 requests like Betaflight 4.5 on a Radiolink F405 (no GPS)."""

    def __init__(self):
        self.written = []
        self.out = b""

    def write(self, data):
        self.written.append(bytes(data))
        cmd = data[4]
        payload = {
            inv.MSP_API_VERSION: bytes([0, 1, 46]),
            inv.MSP_FC_VARIANT: b"BTFL",
            inv.MSP_FC_VERSION: bytes([4, 5, 1]),
            inv.MSP_BOARD_INFO: b"RLF4" + struct.pack("<HBB", 0, 0, 0) + bytes([13]) + b"RADIOLINKF405",
            inv.MSP_STATUS: struct.pack("<HHHI", 125, 0, 0b100011, 0) + b"\x00",  # acc, baro, gyro
            inv.MSP_RC: struct.pack("<8H", 1500, 1500, 1000, 1500, 1000, 1000, 1000, 1500),
        }.get(cmd, b"")
        size = len(payload)
        crc = size ^ cmd
        for b in payload:
            crc ^= b
        self.out += b"$M>" + bytes([size, cmd]) + payload + bytes([crc])
        return len(data)

    def read(self, n):
        data, self.out = self.out[:n], self.out[n:]
        return data


class _Buf:
    def __init__(self):
        self.b = b""

    def write(self, d):
        self.b += d


class FakeArduPilot:
    """Heartbeats unprompted; answers whitelisted REQUEST_MESSAGE like ArduCopter 4.6 with no GPS."""

    def __init__(self, gps=False):
        self.buf = _Buf()
        self.mav = mavlink.MAVLink(self.buf, srcSystem=1, srcComponent=1)
        self.mav.heartbeat_send(2, 3, 0, 2, 3)
        self.mav.statustext_send(6, b"RadiolinkF405 0033001E 3133510F")
        self.written = []
        self.gps = gps
        self.rx = mavlink.MAVLink(None)

    def write(self, data):
        self.written.append(bytes(data))
        for m in self.rx.parse_buffer(data) or []:
            if m.get_type() == "COMMAND_LONG" and m.command == mavlink.MAV_CMD_REQUEST_MESSAGE:
                i = int(m.param1)
                if i == mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                    self.mav.autopilot_version_send(0, (4 << 24) | (6 << 16) | (2 << 8), 0, 0, 1422 << 16,
                                                    [0] * 8, [0] * 8, [0] * 8, 0, 0, 0)
                elif i == mavlink.MAVLINK_MSG_ID_SYS_STATUS:
                    present = 1 | 2 | 8 | 65536 | (32 if self.gps else 0)
                    self.mav.sys_status_send(present, present, present, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
                elif i == mavlink.MAVLINK_MSG_ID_GPS_RAW_INT:
                    self.mav.gps_raw_int_send(0, 3 if self.gps else 0, 0, 0, 0, 0, 0, 0, 0, 10 if self.gps else 0)
                elif i == mavlink.MAVLINK_MSG_ID_RC_CHANNELS:
                    self.mav.rc_channels_send(0, 8, *([1500] * 8), *([0] * 10), 200)
        return len(data)

    def read(self, n):
        data, self.buf.b = self.buf.b[:n], self.buf.b[n:]
        return data


def test_betaflight_inventory():
    port = FakeBetaflight()
    log = []
    r = inv.take_inventory(port, clock=fake_clock(), log=log)
    assert r.firmware == "Betaflight" and r.version == "4.5.1" and r.board.startswith("RLF4")
    assert "RADIOLINKF405" in r.board
    assert r.sensors == {"accelerometer": True, "barometer": True, "compass": False, "gps": False,
                         "rangefinder": False, "gyro": True}
    assert r.gps == "not detected" and "8 channels" in r.receiver
    assert all(f[:3] == b"$M<" and f[3] == 0 for f in port.written)  # only empty MSP read requests
    assert "firmware:  Betaflight 4.5.1" in r.text()


@pytest.mark.parametrize("gps", [False, True])
def test_ardupilot_inventory(gps):
    port = FakeArduPilot(gps=gps)
    r = inv.take_inventory(port, clock=fake_clock())
    assert r.firmware == "ArduPilot" and r.version == "4.6.2"
    assert "RadiolinkF405" in r.board
    assert r.sensors["gyro"] and r.sensors["barometer"] and not r.sensors["compass"]
    assert r.sensors["gps"] == gps
    assert ("not detected" in r.gps) != gps
    assert "8 channels" in r.receiver
    kinds = []
    for f in port.written:
        (m,) = mavlink.MAVLink(None).parse_buffer(f)
        kinds.append((m.get_type(), m.get_srcSystem()))
    assert {k for k, _ in kinds} == {"COMMAND_LONG"} and {s for _, s in kinds} == {254}  # never as GCS 255


def test_silent_port():
    class Silent:
        written = []

        def write(self, d):
            self.written.append(d)
            return len(d)

        def read(self, n):
            return b""
    r = inv.take_inventory(Silent(), clock=fake_clock())
    assert r.firmware == "unknown" and "wrong port" in r.notes[0]


# ------------------------------------------------------------------ the whitelist
class Recorder:
    def __init__(self):
        self.written = []

    def write(self, d):
        self.written.append(d)
        return len(d)


def _mav(build):
    b = _Buf()
    build(mavlink.MAVLink(b, srcSystem=254, srcComponent=191))
    return b.b


@pytest.mark.parametrize("frame, words", [
    (b"$M<" + bytes([0, 200, 200]), "not a whitelisted"),            # MSP_SET_RAW_RC
    (b"$M<" + bytes([0, 214, 214]), "not a whitelisted"),            # MSP_SET_MOTOR
    (b"$M<" + bytes([0, 250, 250]), "not a whitelisted"),            # MSP_EEPROM_WRITE
    (b"$M<" + bytes([2, 101, 2 ^ 101 ^ 1 ^ 2, 1, 2]), "exactly one request"),
    (b"$M<" + bytes([0, 101, 0]), "checksum"),
    (inv.msp_request(101) + inv.msp_request(101), "exactly one request"),
    (b"#", "unknown protocol"),
    (b"set motor 0 1500\n", "unknown protocol"),
])
def test_msp_and_garbage_refused_before_writing(frame, words):
    port = Recorder()
    with pytest.raises(inv.WriteRefused, match=words):
        inv.guarded_write(port, frame)
    assert port.written == []


@pytest.mark.parametrize("build, words", [
    (lambda m: m.command_long_send(1, 1, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0), "COMMAND_LONG"),
    (lambda m: m.command_long_send(1, 1, mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 22, 0, 0, 0, 0, 0, 0), "message 22"),
    (lambda m: m.param_set_send(1, 1, b"FS_GCS_ENABLE", 0, 9), "PARAM_SET"),
    (lambda m: m.rc_channels_override_send(1, 1, *([1500] * 8)), "RC_CHANNELS_OVERRIDE"),
    (lambda m: m.heartbeat_send(6, 8, 0, 0, 4), "HEARTBEAT"),
    (lambda m: m.set_mode_send(1, 1, 9), "SET_MODE"),
])
def test_mavlink_writes_refused_before_writing(build, words):
    port = Recorder()
    with pytest.raises(inv.WriteRefused, match=words):
        inv.guarded_write(port, _mav(build))
    assert port.written == []


def test_two_mavlink_messages_in_one_write_refused():
    ok = _mav(lambda m: m.command_long_send(1, 1, mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 1, 0, 0, 0, 0, 0, 0))
    bad = _mav(lambda m: m.command_long_send(1, 1, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0))
    port = Recorder()
    with pytest.raises(inv.WriteRefused, match="exactly one"):
        inv.guarded_write(port, ok + bad)
    assert port.written == []


def test_whitelisted_reads_pass():
    port = Recorder()
    inv.guarded_write(port, inv.msp_request(inv.MSP_STATUS))
    inv.guarded_write(port, _mav(lambda m: m.param_request_read_send(1, 1, b"FS_GCS_ENABLE", -1)))
    inv.guarded_write(port, _mav(lambda m: m.command_long_send(1, 1, mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148,
                                                               0, 0, 0, 0, 0, 0)))
    assert len(port.written) == 3


def test_only_one_function_writes():
    import inspect
    src = inspect.getsource(inv)
    assert src.count("port.write(") == 1 and "def guarded_write" in src


def test_cli_refuses_without_confirmation(capsys):
    assert inv.main(["--port", "/dev/null-not-opened"]) == 2
    assert "refused" in capsys.readouterr().out
