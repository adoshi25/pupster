"""Clocks: a real monotonic clock and a simulated one for deterministic tests."""

from __future__ import annotations

import time
from typing import Callable

Clock = Callable[[], float]
"""Anything that returns seconds on a clock that only goes forward."""


def monotonic() -> float:
    """The real clock (time.monotonic)."""
    return time.monotonic()


class SimClock:
    """A clock that only moves when told to. Call it to read the time."""

    def __init__(self, start: float = 1000.0) -> None:
        self.now = float(start)

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        if seconds < 0:
            raise ValueError("a clock only goes forward")
        self.now += seconds
