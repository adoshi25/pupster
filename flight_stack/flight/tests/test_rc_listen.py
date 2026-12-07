"""The read-only RC listener, against a fake ArduPilot that answers RC_CHANNELS requests."""

from __future__ import annotations

import itertools

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from flight.hw import inventory as inv
from flight.hw import rc_listen


@pytest.fixture(autouse=True)
def no_sleep(monkeypatch):
    monkeypatch.setattr(inv, "_sleep", lambda s: None)


class _Buf:
    def __init__(self):
        self.b = b""

    def write(self, d):
        self.b += d


class FakeRC:
    """Heartbeats once; answers each RC_CHANNELS request with channels from script(t)."""

    def __init__(self, clock, script, chancount=16, rssi=255):
        self.buf = _Buf()
        self.mav = mavlink.MAVLink(self.buf, srcSystem=1, srcComponent=1)
        self.mav.heartbeat_send(2, 3, 0, 2, 3)
        self.rx = mavlink.MAVLink(None)
        self.clock, self.script, self.chancount, self.rssi = clock, script, chancount, rssi
        self.written = []

    def write(self, data):
        self.written.append(bytes(data))
        for m in self.rx.parse_buffer(data) or []:
            if m.get_type() == "COMMAND_LONG" and int(m.param1) == mavlink.MAVLINK_MSG_ID_RC_CHANNELS:
                ch = list(self.script(self.clock.now)) + [0] * 18
                self.mav.rc_channels_send(0, self.chancount, *ch[:18], self.rssi)
        return len(data)

    def read(self, n):
        d, self.buf.b = self.buf.b[:n], self.buf.b[n:]
        return d


class Clock:
    def __init__(self):
        self.c = itertools.count()
        self.now = 0.0

    def __call__(self):
        self.now = next(self.c) * 0.01
        return self.now


BASE = [1519, 1511, 1031, 1512, 1025, 1025, 1515, 1515]


def script(t):
    ch = list(BASE)
    if 2 <= t < 4:  # ch6: 3-position switch, middle then high
        ch[5] = 1500
    elif t >= 4:
        ch[5] = 2000
    if t >= 6:  # ch7: 2-position switch
        ch[6] = 2000
    return ch


def run(script_fn=script, seconds=8.0, **kw):
    clock = Clock()
    port = FakeRC(clock, script_fn, **kw)
    lines = []
    res = rc_listen.listen(port, seconds, clock=clock, out=lines.append)
    return res, port, lines


def test_sends_only_rc_channel_requests():
    res, port, _ = run()
    rx = mavlink.MAVLink(None)
    for f in port.written:
        (m,) = rx.parse_buffer(f)
        assert m.get_type() == "COMMAND_LONG"
        assert m.command == mavlink.MAV_CMD_REQUEST_MESSAGE
        assert int(m.param1) == mavlink.MAVLINK_MSG_ID_RC_CHANNELS
        assert m.get_srcSystem() == inv.INVENTORY_SYSID
    assert set(res["sent"]) == {f"MAVLink request message {mavlink.MAVLINK_MSG_ID_RC_CHANNELS}"}


def test_finds_moved_switches_and_their_positions():
    res, _, lines = run()
    chans = res["channels"]
    assert chans[6].kind() == "3-position switch: 1025 / 1500 / 2000"
    assert chans[7].kind() == "2-position switch: 1515 / 2000"
    assert not chans[3].moved() and not chans[1].moved()
    assert any("ch6: 1025 -> 1500" in ln for ln in lines)
    text = rc_listen.summary(res)
    assert "ch6: 3-position" in text and "ch7: 2-position" in text and "ch3=1031" in text


def test_stick_sweep_is_called_a_stick():
    res, _, _ = run(lambda t: [1500, 1500, int(1000 + 125 * t)] + BASE[3:], seconds=8.0)
    assert res["channels"][3].kind().startswith("stick")


def test_no_heartbeat_is_reported():
    class Silent:
        written = []

        def write(self, d):
            self.written.append(d)

        def read(self, n):
            return b""

    res = rc_listen.listen(Silent(), 2, clock=Clock(), out=lambda s: None)
    assert res["error"] and Silent.written == []
    assert rc_listen.summary(res).startswith("error")


def test_zero_channels_means_receiver_not_linked():
    res, _, _ = run(chancount=0, seconds=2)
    assert "0 channels" in rc_listen.summary(res)


def test_guarded_write_still_refuses_other_frames():
    clock = Clock()
    port = FakeRC(clock, script)
    buf = _Buf()
    mavlink.MAVLink(buf, srcSystem=254, srcComponent=191).rc_channels_override_send(1, 1, *([1500] * 8))
    with pytest.raises(inv.WriteRefused):
        inv.guarded_write(port, buf.b)
    assert port.written == []


def test_cli_refuses_without_bench_flag(capsys):
    assert rc_listen.main(["--port", "/dev/null"]) == 2
    assert "refused" in capsys.readouterr().out
    assert rc_listen.main(["--port", "/dev/null", "--props-off-battery-in", "--seconds", "500"]) == 2


def test_statustexts_are_printed_and_a_radio_failsafe_is_noted():
    clock = Clock()

    class Talky(FakeRC):
        def write(self, data):
            n = super().write(data)
            if len(self.written) == 3:  # mid-run, as when the battery goes in or the transmitter goes off
                self.mav.statustext_send(4, b"RCInput: decoding SBUS(1)")
                self.mav.statustext_send(4, b"Radio Failsafe")
            return n

    fc = Talky(clock, lambda t: [1500] * 8)
    lines = []
    res = rc_listen.listen(fc, 2.0, clock=clock, out=lines.append)
    assert any("ArduPilot: Radio Failsafe" in l for l in lines)
    text = rc_listen.summary(res)
    assert "protocol: SBUS(1)" in text and "radio failsafe" in text
    for f in fc.written:
        (m,) = mavlink.MAVLink(None).parse_buffer(f)
        assert m.get_type() == "COMMAND_LONG" and m.command == mavlink.MAV_CMD_REQUEST_MESSAGE


def test_switch_order_suggests_a_layout():
    n = itertools.count()

    def flips(t):  # mode on ch6 (3-pos), then kill on ch8, then authority on ch7
        ch = list(BASE)
        ch[5] = 1025 if t < 1 else (1500 if t < 2 else 2000)
        ch[7] = 2000 if t >= 3 else 1000
        ch[6] = 2000 if t >= 5 else 1000
        ch[0] = 1519 + next(n) % 3  # a stick that jitters by a couple of microseconds
        return ch
    res, _, _ = run(flips, seconds=7.0)
    text = rc_listen.summary(res)
    assert "first moved: ch6 at" in text and text.index("ch6 at") < text.index("ch8 at") < text.index("ch7 at")
    assert "--set mode=6 kill=8 authority=7" in text
    assert "ch1 2" in text  # jitter of the first stick, held


def test_a_frozen_receiver_shows_as_a_long_frozen_stretch():
    n = itertools.count()

    def held(t):  # jitters while the transmitter is on, then every value frozen from t=4 (hold on link loss)
        ch = list(BASE)
        if t < 4:
            ch[0] = 1519 + next(n) % 2
        return ch
    res, _, _ = run(held, seconds=8.0)
    secs, start, _ = res["longest_frozen"]
    assert secs > 3.5 and 3.7 <= start <= 4.2  # starts at the last jittered sample (10 Hz polling)
    assert "exactly frozen: " in rc_listen.summary(res)
