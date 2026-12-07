"""N4: the serial transport. pyserial's loop:// URL and fakes only; no real port is ever opened."""

from __future__ import annotations

import pytest

from flight import scenarios
from flight.clock import SimClock
from flight.config import DEFAULT
from flight.fake_vehicle import FakeVehicle
from flight.hw import inventory
from flight.hw.serial_transport import (BENCH, SUPERVISED_FLIGHT_TEST, HardwareNotConfirmed, SerialTransport,
                                        checklist, open_serial)
from flight.link import MavLink
from flight import service


def never_open(*a, **kw):
    raise AssertionError("a port was opened")


@pytest.mark.parametrize("hardware", [None, "", "yes", True])
def test_refuses_without_explicit_hardware_mode(hardware):
    with pytest.raises(HardwareNotConfirmed):
        SerialTransport("/dev/ttyACM0", hardware=hardware, serial_for_url=never_open, out=lambda s: None)


@pytest.mark.parametrize("port", ["", "socket://127.0.0.1:5760", "rfc2217://host:1", "hwgrep://.*"])
def test_refuses_unnamed_or_network_ports(port):
    with pytest.raises(ValueError):
        open_serial(port, hardware=BENCH, serial_for_url=never_open, out=lambda s: None)


@pytest.mark.parametrize("mode, words", [(BENCH, "props are OFF"), (SUPERVISED_FLIGHT_TEST, "tether set")])
def test_prints_checklist_and_opens_exclusive(mode, words):
    printed, opened = [], {}

    def fake_open(port, **kw):
        opened.update(kw, port=port)

        class S:
            in_waiting = 0

            def close(self):
                pass
        return S()

    SerialTransport("/dev/ttyACM0", hardware=mode, serial_for_url=fake_open, out=printed.append)
    assert words in printed[0] and "HARDWARE" in printed[0]
    assert opened["port"] == "/dev/ttyACM0" and opened["exclusive"] is True and opened["timeout"] == 0.0


def test_loopback_round_trip_never_blocks():
    t = SerialTransport("loop://", hardware=BENCH, out=lambda s: None)
    assert t.read() == b""
    t.write(b"\xfd\x01\x02")
    assert t.read() == b"\xfd\x01\x02"
    t.close()


def test_mavlink_over_loop_url():
    """A heartbeat from system 1 written into loop:// is parsed by MavLink as the flight controller's."""
    from pymavlink.dialects.v20 import ardupilotmega as mavlink

    clock = SimClock()
    t = SerialTransport("loop://", hardware=BENCH, out=lambda s: None)
    link = MavLink(t, DEFAULT, clock)
    link.heartbeat_enabled = False

    class W:
        def write(self, b):
            t.write(b)
    fc = mavlink.MAVLink(W(), srcSystem=1, srcComponent=1)
    fc.heartbeat_send(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 2, mavlink.MAV_STATE_STANDBY)
    clock.advance(0.05)
    link.update()
    tel = link.telemetry()
    assert tel.mode == 2 and tel.vehicle_type == mavlink.MAV_TYPE_QUADROTOR
    t.close()


def test_checklists_differ():
    assert "UNPLUGGED" in checklist(BENCH) and "UNPLUGGED" not in checklist(SUPERVISED_FLIGHT_TEST)


def test_inventory_cli_refuses_without_flag(capsys, monkeypatch):
    monkeypatch.setattr("flight.hw.serial_transport.open_serial", never_open)
    assert inventory.main(["--port", "/dev/ttyACM0"]) == 2
    assert "refused" in capsys.readouterr().out


def test_inventory_cli_uses_open_serial_in_bench_mode(monkeypatch, capsys):
    seen = {}

    class Port:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    def fake_open(port, baud, hardware=None, timeout=0.0, **kw):
        seen.update(port=port, hardware=hardware)
        return Port()

    monkeypatch.setattr("flight.hw.serial_transport.open_serial", fake_open)
    monkeypatch.setattr(inventory, "take_inventory", lambda port, log: inventory.Inventory(notes=["fake"]))
    assert inventory.main(["--port", "/dev/ttyACM0", "--props-off-battery-unplugged"]) == 0
    assert seen == {"port": "/dev/ttyACM0", "hardware": BENCH}


def test_service_cli_serial_needs_a_hardware_flag(capsys):
    with pytest.raises(SystemExit):
        service.main(["--serial", "/dev/ttyACM0"])
    assert "--props-off-battery-unplugged" in capsys.readouterr().err


def test_inventory_cli_battery_in_mode(monkeypatch):
    from flight.hw.serial_transport import BENCH_POWERED
    seen = {}

    class Port:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    def fake_open(port, baud, hardware=None, timeout=0.0, **kw):
        seen["hardware"] = hardware
        return Port()

    monkeypatch.setattr("flight.hw.serial_transport.open_serial", fake_open)
    monkeypatch.setattr(inventory, "take_inventory", lambda port, log: inventory.Inventory(notes=["fake"]))
    assert inventory.main(["--port", "/dev/ttyACM0", "--props-off-battery-in"]) == 0
    assert seen["hardware"] == BENCH_POWERED
    assert "props are OFF" in checklist(BENCH_POWERED) and "battery IN" in checklist(BENCH_POWERED)
