#!/usr/bin/env python3
"""Demo: fake vehicle + supervisor + local service; the client asks for a hop.

    python demo.py                    # a normal hop: 0.5 m, hold 3 s, land, disarm
    python demo.py --authority-off    # the safety pilot switches authority off mid-hold
    python demo.py --gps              # the same with a (fake) healthy GPS
    python demo.py --real-time        # pace it like the real thing (default: simulated time, instant)

Nothing here touches hardware: the "drone" is flight/fake_vehicle.py, a
behavioural stand-in for ArduCopter (not a simulator, not SITL).
"""

from __future__ import annotations

import argparse
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from flight import scenarios  # noqa: E402
from flight.config import DEFAULT, MODE_LAND, mode_name  # noqa: E402
from flight.service import FlightClient, FlightService  # noqa: E402
from flight.supervisor import State  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--authority-off", action="store_true", help="the pilot switches authority off mid-hold")
    ap.add_argument("--gps", action="store_true", help="the fake vehicle has a healthy GPS")
    ap.add_argument("--real-time", action="store_true", help="run at wall-clock speed")
    args = ap.parse_args(argv)

    print("FAKE VEHICLE: a behavioural stand-in for ArduCopter. Nothing here touches hardware.\n")
    sim = scenarios.build(args.gps)  # fake vehicle + real MAVLink link + supervisor, connected, READY
    state_file = Path(tempfile.mkdtemp()) / "service.json"
    service = FlightService(sim.supervisor, sim.link, DEFAULT, state_file=state_file, clock=sim.clock,
                            run_loop=False).start()
    client = FlightClient(state_file)
    t0 = sim.clock()
    seen_sup, seen_veh = len(sim.supervisor.events), len(sim.vehicle.events)

    def stamp() -> str:
        return f"{sim.clock() - t0:6.2f} s"

    def news() -> None:
        nonlocal seen_sup, seen_veh
        for t, state, text in list(sim.supervisor.events)[seen_sup:]:
            print(f"{t - t0:6.2f} s  >> supervisor: {text}")
        for t, text in sim.vehicle.events[seen_veh:]:
            print(f"{t - t0:6.2f} s  -- drone/pilot: {text}")
        seen_sup, seen_veh = len(sim.supervisor.events), len(sim.vehicle.events)

    try:
        print(f"{stamp()}  client.status() -> state {client.status()['state']}")
        reply = client.hop(0.5, 3.0)
        print(f"{stamp()}  client.hop(0.5, 3.0) -> {reply['message']}")
        if not reply["ok"]:
            return 1
        sim.pilot.at(sim.clock() + 2.0, "safety pilot switches authority ON", lambda p: setattr(p, "authority", True))
        print(f"\n{'time':>8}  {'state':<15}{'mode':<10}{'alt m':>6}  {'throttle':>8}  armed")
        next_row = sim.clock()
        authority_cut = False
        while sim.clock() - t0 < 60:
            sim.step()
            if args.real_time:
                time.sleep(sim.dt)
            sup, veh = sim.supervisor, sim.vehicle
            if args.authority_off and not authority_cut and sup.state == State.HOLD and sim.clock() - sup.state_since > 1.0:
                authority_cut = True
                sim.pilot.authority = False
                sim.vehicle.log("pilot: safety pilot switches authority OFF", statustext=False)
                sim.pilot.at(sim.clock() + 2.0, "safety pilot flips the mode switch to LAND",
                             lambda p: setattr(p, "mode", MODE_LAND))
            news()
            if sim.clock() >= next_row:
                next_row += 0.5
                t = sim.link.telemetry()
                alt = "  -" if t.altitude is None else f"{t.altitude.value_m:6.2f}"
                thr = sim.link.last_throttle if sup.state.value in ("ARMING", "CLIMB", "HOLD", "LANDING") else None
                print(f"{stamp()}  {sup.state.value:<15}{mode_name(t.mode):<10}{alt}  "
                      f"{thr if thr else '-':>8}  {'yes' if t.armed else 'no'}")
            if not veh.armed and veh.landed and sup.state in (State.LANDED, State.FAULT):
                break
        news()
        s = client.status()
        print(f"\n{stamp()}  client.status() -> state {s['state']}, armed {s['armed']}, mode {s['mode']}")
        print(f"          last outcome: {s['last_outcome']}")
        print(f"          max height {sim.vehicle.max_z:.2f} m; drone {'disarmed' if not sim.vehicle.armed else 'ARMED'}")
        return 0
    finally:
        service.stop()


if __name__ == "__main__":
    sys.exit(main())
