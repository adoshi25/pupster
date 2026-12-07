"""N2 battery rules end to end: fake 5200 mAh 100C 6S pack, real link, real supervisor (simulated time)."""

from __future__ import annotations

import pytest

from flight import scenarios as S
from flight.supervisor import State


@pytest.mark.parametrize("gps", [False, True])
def test_fresh_pack_full_hop_no_battery_landing(gps):
    sim = S.build(gps, battery_soc=1.0)  # healthy pack, r_internal 0.025
    S.request_hop_and_hand_over(sim, 0.5, 3.0)
    S.settle(sim)
    sup = sim.supervisor
    assert sup.land_reason == "hold of 3 s done", sup.land_reason
    assert not sim.vehicle.battery_failsafe
    used = sup.pack().used_mah
    assert 40 < used < 200, used  # well under the 200 mAh hop reserve


@pytest.mark.parametrize("gps", [False, True])
def test_crossing_mah_mark_lands(gps):
    sim = S.build(gps, battery_soc=1.0)
    sim.supervisor.new_pack()
    sim.vehicle.mah_used += 3435.0  # as if 3435 mAh had gone already (just fits the 200 mAh reserve)
    sim.run(0.5)
    S.request_hop_and_hand_over(sim, 0.5, 5.0)
    assert S.run_to_state(sim, State.HOLD, 30.0)
    sim.vehicle.mah_used += 250.0  # draining faster than predicted (heavier, colder or older than assumed)
    S.run_to_state(sim, State.LANDING, 5.0)
    assert "3640 mAh" in sim.supervisor.land_reason, sim.supervisor.land_reason
    S.settle(sim)
    assert not sim.vehicle.armed


@pytest.mark.parametrize("gps", [False, True])
def test_deep_sag_lands(gps):
    sim = S.build(gps, battery_soc=0.95)
    sim.vehicle.r_internal = 0.12  # tired pack
    S.request_hop_and_hand_over(sim, 0.5, 5.0)
    S.run_to_state(sim, State.LANDING, 30.0)
    assert "V/cell" in sim.supervisor.land_reason, sim.supervisor.land_reason
    S.settle(sim)


@pytest.mark.parametrize("gps", [False, True])
def test_arming_refused_on_tired_pack(gps):
    sim = S.build(gps, battery_soc=0.5)  # rests at ~3.84 V/cell
    r = sim.supervisor.request_hop(0.5, 3.0)
    assert not r.ok and "4 V/cell" in r.message
    assert not sim.vehicle.armed
