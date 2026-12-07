"""End-to-end: supervisor + real link + fake vehicle, GPS off and on (DESIGN.md §9).

Simulated time in one thread for all scenarios, plus three smoke tests over real
UDP sockets on 127.0.0.1.
"""

from __future__ import annotations

import threading
import time

import pytest

from flight import scenarios
from flight.clock import monotonic
from flight.config import DEFAULT
from flight.fake_vehicle import FakeVehicle, ScriptedPilot
from flight.link import MavLink
from flight.supervisor import State, Supervisor
from flight.transport import UdpTransport


@pytest.mark.parametrize("gps", [False, True], ids=["gps_off", "gps_on"])
@pytest.mark.parametrize("scenario", scenarios.SCENARIOS, ids=lambda s: s.__name__)
def test_scenario(scenario, gps):
    out = scenario(gps)
    failed = [k for k, v in out.checks.items() if not v]
    assert out.passed, f"{out.name}: failed {failed}\n{out.summary}\n" + "\n".join(out.timeline[-40:])


@pytest.mark.parametrize("gps", [False, True], ids=["gps_off", "gps_on"])
@pytest.mark.parametrize("scenario", scenarios.SCENARIOS, ids=lambda s: s.__name__)
def test_scenario_heartbeat_1hz(scenario, gps, monkeypatch):
    """N3 / A28: the same scenarios when ArduPilot ignores the 4 Hz heartbeat request and stays at 1 Hz."""
    monkeypatch.setattr(scenarios, "VEHICLE_DEFAULTS", {"honor_heartbeat_interval": False})
    out = scenario(gps)
    assert out.sim.vehicle.rates["HEARTBEAT"] == 1.0
    failed = [k for k, v in out.checks.items() if not v]
    assert out.passed, f"{out.name} @1 Hz: failed {failed}\n{out.summary}\n" + "\n".join(out.timeline[-40:])


# ------------------------------------------------------------------ UDP loopback smoke tests
def test_udp_full_hop_simulated_time():
    sim = scenarios.build(False, udp=True)
    try:
        scenarios.request_hop_and_hand_over(sim)
        scenarios.settle(sim)
        assert sim.supervisor.state == State.LANDED and "landed and disarmed" in sim.supervisor.last_outcome
        assert sim.vehicle.max_z >= 0.45
    finally:
        sim.close()


def test_udp_authority_off_simulated_time():
    out = None
    sim = scenarios.build(True, udp=True)
    try:
        scenarios.request_hop_and_hand_over(sim)
        scenarios.run_to_state(sim, State.HOLD)
        sim.pilot.authority = False
        scenarios.run_to_state(sim, State.PASSIVE, 1.0)
        assert sim.supervisor.state == State.PASSIVE
    finally:
        sim.close()


def test_udp_real_time_connects_and_reports():
    """Real clock, real sockets, two threads: the supervisor connects and sees a healthy drone."""
    v_end = UdpTransport(0)
    l_end = UdpTransport(0, ("127.0.0.1", v_end.port))
    vehicle = FakeVehicle(v_end, monotonic, pilot=ScriptedPilot())
    link = MavLink(l_end, DEFAULT, monotonic)
    sup = Supervisor(link, DEFAULT, monotonic, param_check=lambda p: [])
    stop = threading.Event()

    def run_vehicle():
        last = monotonic()
        while not stop.is_set():
            now = monotonic()
            vehicle.step(now - last)
            last = now
            stop.wait(0.01)

    th = threading.Thread(target=run_vehicle, daemon=True)
    th.start()
    try:
        deadline = monotonic() + 5.0
        while monotonic() < deadline and sup.state != State.READY:
            link.update()
            sup.tick()
            time.sleep(0.02)
        assert sup.state == State.READY, sup.status()
        assert vehicle.last_gcs_heartbeat is not None
        assert sup.status()["mode"] == "ALT_HOLD"
    finally:
        stop.set()
        th.join(1.0)
        v_end.close()
        l_end.close()
