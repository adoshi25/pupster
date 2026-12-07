"""MavLink against a fake peer (a bare pymavlink endpoint posing as the flight controller)."""

from __future__ import annotations

import inspect

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from flight.clock import SimClock
from flight.config import DEFAULT, MODE_ALT_HOLD, MODE_LAND
from flight.link import ALT_BARO, ALT_RELATIVE, MavLink, OverrideRefused, baro_height_m
from flight.transport import InProcessTransport, UdpTransport, require_loopback


class _W:
    def __init__(self, t):
        self.t = t

    def write(self, b):
        self.t.write(b)


class Peer:
    """Plays the flight controller: sends what a test asks, records what it receives."""

    def __init__(self, transport, sysid=1, compid=1):
        self.t = transport
        self.mav = mavlink.MAVLink(_W(transport), srcSystem=sysid, srcComponent=compid)
        self.rx = mavlink.MAVLink(None)
        self.rx.robust_parsing = True
        self.got = []

    def read(self):
        data = self.t.read()
        if data:
            self.got += [m for m in self.rx.parse_buffer(data) or [] if m.get_type() != "BAD_DATA"]
        return self.got

    def of(self, kind):
        return [m for m in self.read() if m.get_type() == kind]


@pytest.fixture
def rig():
    clock = SimClock()
    a, b = InProcessTransport.pair()
    link = MavLink(a, DEFAULT, clock)
    return link, Peer(b), clock, b


def test_heartbeat_rate_and_identity(rig):
    link, peer, clock, _ = rig
    for _ in range(100):  # 5 s at 20 Hz
        link.update()
        clock.advance(0.05)
    hbs = peer.of("HEARTBEAT")
    assert len(hbs) == 10  # 2 Hz
    assert all(h.get_srcSystem() == 255 and h.type == mavlink.MAV_TYPE_GCS for h in hbs)


def test_heartbeat_can_stop(rig):
    link, peer, clock, _ = rig
    link.heartbeat_enabled = False
    for _ in range(40):
        link.update()
        clock.advance(0.05)
    assert peer.of("HEARTBEAT") == []


def test_telemetry_cache_and_ages(rig):
    link, peer, clock, _ = rig
    peer.mav.heartbeat_send(2, 3, mavlink.MAV_MODE_FLAG_SAFETY_ARMED | 1, MODE_ALT_HOLD, 4)
    peer.mav.attitude_send(0, 0.1, -0.1, 0, 0, 0, 0)
    peer.mav.sys_status_send(0, 0, mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, 0, 24600, 0, 90, 0, 0, 0, 0, 0, 0)
    peer.mav.ekf_status_report_send(1 | 4 | 32, 0, 0, 0, 0, 0)
    peer.mav.rc_channels_send(0, 8, 1500, 1500, 1500, 1500, 1500, 1000, 2000, 1500, *([0] * 10), 255)
    peer.mav.gps_raw_int_send(0, 3, 374275000, -1221697000, 0, 90, 100, 0, 0, 12)
    peer.mav.extended_sys_state_send(0, 2)
    peer.mav.statustext_send(4, b"PreArm: hello")
    link.update()
    clock.advance(0.2)
    t = link.telemetry()
    assert t.armed and t.mode == MODE_ALT_HOLD and t.vehicle_type == 2 and t.autopilot == 3
    assert t.heartbeat_age == pytest.approx(0.2) and t.attitude_age == pytest.approx(0.2)
    assert t.battery_v == pytest.approx(24.6) and t.baro_healthy is True
    assert t.rc_receiver_healthy is None  # receiver bit not marked present: unknown, not "fine"
    assert t.rc(7) == 2000 and t.rc(6) == 1000 and len(t.rc_channels) == 8
    assert t.gps_fix_type == 3 and t.gps_satellites == 12 and t.gps_hdop == pytest.approx(0.9)
    assert t.gps_lat_deg == pytest.approx(37.4275)
    assert t.landed_state == 2 and "PreArm: hello" in t.status_texts
    assert t.ekf_flags == 37


def test_other_systems_are_ignored(rig):
    link, _, clock, b = rig
    stranger = Peer(b, sysid=42)
    stranger.mav.heartbeat_send(2, 3, 0, MODE_LAND, 4)
    link.update()
    assert link.telemetry().heartbeat_age is None


def test_altitude_prefers_relative_alt_and_falls_back_to_baro(rig):
    link, peer, clock, _ = rig
    peer.mav.heartbeat_send(2, 3, 0, MODE_ALT_HOLD, 4)  # disarmed: ground pressure tracks
    for _ in range(30):
        peer.mav.scaled_pressure_send(0, 1013.25, 0, 2000)
        link.update()
    peer.mav.global_position_int_send(0, 0, 0, 0, 1200, 0, 0, 0, 0)  # 1.2 m relative
    peer.mav.scaled_pressure_send(0, 1013.25 - 0.06, 0, 2000)  # ~0.5 m up
    link.update()
    t = link.telemetry()
    assert t.altitude.source == ALT_RELATIVE and t.altitude.value_m == pytest.approx(1.2)
    assert t.altitude_others and t.altitude_others[0].source == ALT_BARO
    assert t.altitude_others[0].value_m == pytest.approx(0.5, abs=0.1)
    # relative_alt stops arriving: the barometer takes over as the preferred source
    for _ in range(25):
        clock.advance(0.1)
        peer.mav.scaled_pressure_send(0, 1013.25 - 0.06, 0, 2000)
        link.update()
    t = link.telemetry()
    assert t.altitude.source == ALT_BARO and t.altitude.age_s < 0.2


def test_ground_pressure_freezes_when_armed(rig):
    link, peer, clock, _ = rig
    peer.mav.heartbeat_send(2, 3, 0, MODE_ALT_HOLD, 4)
    peer.mav.scaled_pressure_send(0, 1000.0, 0, 2000)
    link.update()
    peer.mav.heartbeat_send(2, 3, mavlink.MAV_MODE_FLAG_SAFETY_ARMED, MODE_ALT_HOLD, 4)
    link.update()
    for _ in range(20):
        peer.mav.scaled_pressure_send(0, 999.0, 0, 2000)
    link.update()
    assert link.ground_hpa == pytest.approx(1000.0)


def test_baro_formula():
    assert baro_height_m(1013.25, 1013.25) == 0
    assert baro_height_m(1013.25 - 0.12, 1013.25) == pytest.approx(1.0, abs=0.05)


def test_throttle_override_releases_every_other_channel(rig):
    link, peer, *_ = rig
    link.send_throttle(1660)
    (m,) = peer.of("RC_CHANNELS_OVERRIDE")
    assert m.chan3_raw == 1660
    assert [m.chan1_raw, m.chan2_raw, m.chan4_raw, m.chan5_raw, m.chan6_raw, m.chan7_raw, m.chan8_raw] == [0] * 7
    assert [getattr(m, f"chan{i}_raw") for i in range(9, 19)] == [0] * 10
    assert m.target_system == 1 and m.get_srcSystem() == 255


def test_overrides_are_spaced_but_release_never_waits(rig):
    """D-radio-1: no two override messages closer than override_min_gap_s, so ArduPilot's
    RC_FS_TIMEOUT can still see a dead receiver; a release always goes out at once."""
    link, peer, clock, *_ = rig
    gap = DEFAULT.override_min_gap_s
    assert link.send_throttle(1660) is True
    clock.advance(gap / 2)
    assert link.send_throttle(1500) is False  # too soon: nothing sent
    assert link.last_throttle == 1660
    link.release_overrides()  # never delayed
    clock.advance(gap - 0.01)
    assert link.send_throttle(1500) is False  # the release counts as an override message too
    clock.advance(0.02)
    assert link.send_throttle(1500) is True
    sent = peer.of("RC_CHANNELS_OVERRIDE")
    assert [m.chan3_raw for m in sent] == [1660, 0, 1500]


@pytest.mark.parametrize("channel", [1, 2, 4, 5, 6, 7, 8, 9])
def test_override_refuses_any_other_channel(rig, channel):
    link, peer, *_ = rig
    with pytest.raises(OverrideRefused, match="only \\[3\\]"):
        link.send_override({channel: 1500})
    with pytest.raises(OverrideRefused):
        link.send_override({3: 1500, channel: 1500})
    assert peer.of("RC_CHANNELS_OVERRIDE") == []  # nothing at all was sent


def test_yaw_only_with_the_flag():
    clock = SimClock()
    a, b = InProcessTransport.pair()
    link = MavLink(a, DEFAULT.with_(allow_yaw_override=True), clock)
    link.send_override({3: 1500, 4: 1600})
    (m,) = Peer(b).of("RC_CHANNELS_OVERRIDE")
    assert m.chan4_raw == 1600 and m.chan1_raw == 0
    with pytest.raises(OverrideRefused):
        link.send_override({1: 1500})


@pytest.mark.parametrize("pwm", [999, 2001, 0, 65535])
def test_override_refuses_out_of_range_pwm(rig, pwm):
    link, peer, *_ = rig
    with pytest.raises(OverrideRefused):
        link.send_throttle(pwm)
    assert peer.of("RC_CHANNELS_OVERRIDE") == []


def test_release(rig):
    link, peer, *_ = rig
    link.release_overrides()
    (m,) = peer.of("RC_CHANNELS_OVERRIDE")
    assert all(getattr(m, f"chan{i}_raw") == 0 for i in range(1, 19))


def test_commands(rig):
    link, peer, *_ = rig
    link.set_mode(MODE_LAND)
    link.arm()
    link.disarm()
    cmds = peer.of("COMMAND_LONG")
    assert cmds[0].command == mavlink.MAV_CMD_DO_SET_MODE and cmds[0].param2 == MODE_LAND
    assert cmds[1].command == mavlink.MAV_CMD_COMPONENT_ARM_DISARM and cmds[1].param1 == 1
    assert cmds[2].param1 == 0
    assert all(c.param2 not in (21196, 2989) for c in cmds[1:])  # never forced


def test_flight_termination_is_never_default(rig):
    link, peer, *_ = rig
    with pytest.raises(PermissionError):
        link.flight_termination()
    with pytest.raises(PermissionError):
        link.flight_termination(i_understand_the_drone_will_fall=1)  # must be exactly True
    assert peer.of("COMMAND_LONG") == []
    link.flight_termination(i_understand_the_drone_will_fall=True)
    assert peer.of("COMMAND_LONG")[0].command == mavlink.MAV_CMD_DO_FLIGHTTERMINATION


def test_link_has_no_parameter_write():
    names = [n.lower() for n, _ in inspect.getmembers(MavLink)]
    assert not [n for n in names if "param" in n and ("set" in n or "write" in n or "save" in n)]
    src = inspect.getsource(MavLink)
    assert "param_set_send" not in src and "PARAM_SET" not in src


def test_param_read(rig):
    link, peer, *_ = rig
    link.request_params(["FS_GCS_ENABLE"])
    (req,) = peer.of("PARAM_REQUEST_READ")
    name = req.param_id if isinstance(req.param_id, str) else req.param_id.decode()
    assert name == "FS_GCS_ENABLE"
    peer.mav.param_value_send(b"FS_GCS_ENABLE", 5.0, mavlink.MAV_PARAM_TYPE_INT8, 1, 0)
    link.update()
    assert link.params["FS_GCS_ENABLE"] == 5.0


def test_autopilot_version(rig):
    link, peer, *_ = rig
    link.request_autopilot_version()
    assert peer.of("COMMAND_LONG")[0].param1 == mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION
    peer.mav.autopilot_version_send(0, (4 << 24) | (6 << 16) | (2 << 8) | 255, 0, 0, 0, [0] * 8, [0] * 8, [0] * 8, 0, 0, 0)
    link.update()
    assert link.telemetry().firmware == (4, 6, 2)


def test_stream_requests_are_message_intervals(rig):
    link, peer, *_ = rig
    link.request_streams()
    cmds = peer.of("COMMAND_LONG")
    assert cmds and all(c.command == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL for c in cmds)
    assert any(c.param1 == mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE for c in cmds)


def test_udp_is_loopback_only():
    with pytest.raises(ValueError, match="non-loopback"):
        require_loopback("192.168.1.10")
    with pytest.raises(ValueError):
        UdpTransport(0, ("10.0.0.1", 14550))
    assert require_loopback("localhost") == "127.0.0.1"


def test_udp_round_trip():
    a = UdpTransport(0)
    b = UdpTransport(0, ("127.0.0.1", a.port))
    try:
        b.write(b"hello")
        import time
        deadline = time.monotonic() + 2
        got = b""
        while not got and time.monotonic() < deadline:
            got = a.read()
        assert got == b"hello"
        a.write(b"back")  # a learned b's address from the first packet
        deadline = time.monotonic() + 2
        got = b""
        while not got and time.monotonic() < deadline:
            got = b.read()
        assert got == b"back"
    finally:
        a.close()
        b.close()
