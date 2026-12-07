"""D-baro-4: while READY, disarmed and on the ground, a wandering barometer zero is re-zeroed by the supervisor."""

from flight import scenarios as S
from flight.config import DEFAULT
from flight.supervisor import State


def test_wandered_zero_is_reset_on_the_ground_and_a_hop_is_accepted():
    sim = S.build(False)
    sim.vehicle.baro_drift = 0.7  # the zero wandered 0.7 m since power-up (sun, warm-up)
    sim.run(1.0)
    assert sim.supervisor.status()["failing_checks"], "the offset should block a hop at first"
    sim.run(15.0)
    assert getattr(sim.vehicle, "rezero_count", 0) >= 1
    assert any("re-zeroed" in e[2] for e in sim.supervisor.events)
    reply = sim.supervisor.request_hop(0.5, 3)
    assert reply.ok, reply.message


def test_no_rezero_when_disabled_or_within_limit():
    sim = S.build(False, cfg=DEFAULT.with_(auto_rezero=False))
    sim.vehicle.baro_drift = 0.7
    sim.run(15.0)
    assert getattr(sim.vehicle, "rezero_count", 0) == 0
    sim = S.build(False)
    sim.vehicle.baro_drift = 0.1  # within auto_rezero_above_m: leave it
    sim.vehicle.baro_drift_rate = 0.0
    sim.run(15.0)
    assert getattr(sim.vehicle, "rezero_count", 0) == 0


def test_never_rezeroes_once_a_hop_is_under_way():
    sim = S.build(False)
    assert sim.supervisor.request_hop(0.5, 3).ok
    sim.pilot.at(sim.clock() + 1.0, "authority ON", lambda p: setattr(p, "authority", True))
    assert S.run_to_state(sim, State.HOLD), sim.supervisor.status()
    before = getattr(sim.vehicle, "rezero_count", 0)
    sim.vehicle.baro_drift += 0.7
    sim.run(5.0)
    assert getattr(sim.vehicle, "rezero_count", 0) == before
