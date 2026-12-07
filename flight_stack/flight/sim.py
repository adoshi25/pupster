"""Wiring for simulated runs: SimClock + fake vehicle + real link (+ supervisor).

Used by the tests and the demos. Everything runs in one thread on simulated
time, so a 30 s flight takes milliseconds and every run is repeatable.
"""

from __future__ import annotations

from typing import Callable, List, Optional, Tuple

from .clock import SimClock
from .config import DEFAULT, FlightConfig
from .fake_vehicle import FakeVehicle, ScriptedPilot, layout_of, layout_params
from .link import MavLink
from .transport import InProcessTransport, UdpTransport


class Sim:
    """One fake vehicle and one real MavLink, connected in memory."""

    def __init__(self, cfg: FlightConfig = DEFAULT, *, dt: float = 0.02, gps: bool = False,
                 wind_mps: Tuple[float, float] = (0.0, 0.0), pilot: Optional[ScriptedPilot] = None, seed: int = 1,
                 udp: bool = False, **vehicle_kw) -> None:
        self.cfg, self.dt = cfg, dt
        self.clock = SimClock()
        if udp:  # real sockets on 127.0.0.1, still simulated time
            self.vehicle_end = UdpTransport(0)
            self.link_end = UdpTransport(0, ("127.0.0.1", self.vehicle_end.port))
        else:
            self.link_end, self.vehicle_end = InProcessTransport.pair()
        params_default = vehicle_kw.get("params") is None
        self.vehicle = FakeVehicle(self.vehicle_end, self.clock, gps=gps, wind_mps=wind_mps, pilot=pilot, seed=seed,
                                   **vehicle_kw)
        if self.vehicle.pilot.layout is None:
            self.vehicle.pilot.layout = layout_of(cfg)
        if params_default:
            self.vehicle.params.update(layout_params(cfg))
        self.link = MavLink(self.link_end, cfg, self.clock)
        self.supervisor = None  # set by the caller (flight.supervisor.Supervisor)
        self.supervisor_alive = True  # False: the supervisor process "died" (no ticks, no heartbeats)
        self.observers: List[Callable[["Sim"], None]] = []

    @property
    def pilot(self) -> ScriptedPilot:
        return self.vehicle.pilot

    def step(self) -> None:
        self.clock.advance(self.dt)
        self.vehicle.step(self.dt)
        if self.supervisor_alive:
            self.link.update()
            if self.supervisor is not None:
                self.supervisor.tick()
        for obs in self.observers:
            obs(self)

    def run(self, seconds: float, until: Optional[Callable[["Sim"], bool]] = None) -> bool:
        """Step for up to `seconds`; stop early (returning True) once `until` is true."""
        steps = int(round(seconds / self.dt))
        for _ in range(steps):
            self.step()
            if until is not None and until(self):
                return True
        return until is None

    def close(self) -> None:
        for end in (self.link_end, self.vehicle_end):
            end.close()

    def kill_supervisor(self) -> None:
        """The supervisor process dies: no more heartbeats, overrides or commands."""
        self.supervisor_alive = False
