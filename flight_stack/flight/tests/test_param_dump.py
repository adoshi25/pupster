"""The read-only parameter dump, against the fake vehicle (no hardware)."""

from __future__ import annotations

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from flight.clock import SimClock
from flight.fake_vehicle import FakeVehicle
from flight.hw import param_dump
from flight.params.check import parse_param_text
from flight.transport import InProcessTransport


class Port:
    """A pyserial-like port whose far end is the fake vehicle; each read steps simulated time."""

    def __init__(self):
        self.clock = SimClock()
        self.a, b = InProcessTransport.pair()
        self.vehicle = FakeVehicle(b, self.clock)

    def write(self, data):
        self.a.write(data)

    def read(self, n):
        self.clock.advance(0.02)
        self.vehicle.step(0.02)
        return self.a.read()


def test_dumps_every_parameter_and_writes_nothing():
    port = Port()
    res = param_dump.dump_params(port, clock=port.clock, timeout_s=10.0)
    assert res["count"] == len(port.vehicle.params) and not res["missing"]
    assert res["params"]["BATT_CAPACITY"] == 5200
    assert set(res["sent"]) <= {"PARAM_REQUEST_LIST", "PARAM_REQUEST_READ"}
    assert not port.vehicle.param_set_attempts and not port.vehicle.armed
    assert parse_param_text(param_dump.to_parm(res["params"]))["BATT_CAPACITY"] == 5200


@pytest.mark.parametrize("send", [
    lambda m: m.param_set_send(1, 1, b"BATT_CAPACITY", 1.0, 9),
    lambda m: m.command_long_send(1, 1, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0),
    lambda m: m.heartbeat_send(6, 8, 0, 0, 0),
    lambda m: m.rc_channels_override_send(1, 1, 1500, 0, 0, 0, 0, 0, 0, 0),
])
def test_guarded_writer_refuses_anything_but_param_reads(send):
    sent = []

    class Sink:
        def write(self, b):
            sent.append(b)
    m = mavlink.MAVLink(param_dump.GuardedWriter(Sink()), srcSystem=254, srcComponent=190)
    with pytest.raises(PermissionError):
        send(m)
    assert not sent


def test_cli_refuses_without_flag(capsys):
    assert param_dump.main(["--port", "/dev/ttyACM0", "--out", "x.parm"]) == 2
    assert "refused" in capsys.readouterr().out
