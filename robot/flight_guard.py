#!/usr/bin/env python3
"""Run by stop.sh before it relaxes the legs: land the drone first, or refuse while it is armed.

Stopping the robot stack relaxes Pupper's legs. With the drone armed or flying,
that must not happen. So:
- no flight service running (no state file): nothing can be flying, go ahead (exit 0);
- service running and the drone disarmed with no hop under way: go ahead (exit 0);
- a hop under way: ask the supervisor to land, then wait (default 60 s) until the
  drone reports disarmed; go ahead only then;
- the pilot has control (PASSIVE) and it is armed: wait for the pilot to land;
- the service file exists but the service doesn't answer: assume it is flying and refuse;
- still armed (or unknown) after the wait: refuse (exit 1). stop.sh then does nothing.

`--drone-is-disarmed` skips the check, for a person who can see the drone is on
the ground and disarmed (e.g. the flight service is hung). Standard library only,
so it runs with whatever python3 stop.sh finds.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import os
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Callable, Optional

HOP_STATES = {"WAIT_AUTHORITY", "ARMING", "CLIMB", "CRUISE", "HOLD", "LANDING", "ARM_TEST"}  # same as lab/part7_flight.py
HERE = Path(__file__).resolve().parent


def candidate_state_files() -> list:
    env = os.environ.get("FLIGHT_SERVICE_FILE")
    if env:
        return [Path(env)]
    dirs = [os.environ.get("FLIGHT_STACK_DIR"), HERE.parent / "flight_stack", HERE.parent.parent / "flight_stack",
            Path.home() / "flight_stack"]
    return [Path(d) / "run" / "service.json" for d in dirs if d]


class Unavailable(RuntimeError):
    pass


class Client:
    """Minimal client for flight.service (same state file format: host, port, token)."""

    def __init__(self, state_file: Path, timeout_s: float = 2.0) -> None:
        self.state_file, self.timeout_s = state_file, timeout_s

    def _call(self, method: str, path: str) -> dict:
        try:
            info = json.loads(self.state_file.read_text())
            host, port, token = info["host"], int(info["port"]), info["token"]
        except (OSError, ValueError, KeyError) as e:
            raise Unavailable(f"can't read {self.state_file}: {e}") from None
        if not ipaddress.ip_address(host).is_loopback:
            raise Unavailable(f"refusing non-loopback address {host}")
        req = urllib.request.Request(f"http://{host}:{port}{path}", method=method,
                                     data=b"{}" if method == "POST" else None,
                                     headers={"Authorization": f"Bearer {token}", "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
                return json.loads(r.read())
        except urllib.error.HTTPError as e:
            try:
                return json.loads(e.read())
            except ValueError:
                raise Unavailable(f"HTTP {e.code}") from None
        except (urllib.error.URLError, OSError, ValueError) as e:
            raise Unavailable(str(e)) from None

    def status(self) -> dict:
        return self._call("GET", "/status")

    def land(self) -> dict:
        return self._call("POST", "/land")


def safe_to_stop(s: dict) -> bool:
    """Only an explicit armed=False with no hop under way counts (unknown counts as armed)."""
    return s.get("armed") is False and s.get("state") not in HOP_STATES


def guard(client: Optional[Client], *, wait_s: float = 60.0, out: Callable[[str], None] = print,
          clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep) -> int:
    if client is None:
        out("flight guard: no flight service running; OK to stop")
        return 0
    try:
        s = client.status()
    except Unavailable as e:
        out(f"flight guard: REFUSED. The flight service file exists but the service isn't answering ({e}). "
            "Assuming the drone may be flying. Land it with the transmitter, then run "
            "stop.sh --drone-is-disarmed once you can see it is disarmed.")
        return 1
    if safe_to_stop(s):
        out(f"flight guard: drone disarmed ({s.get('state')}); OK to stop")
        return 0
    if s.get("state") in HOP_STATES:
        try:
            out(f"flight guard: hop under way ({s.get('state')}); asking the supervisor to land: "
                f"{client.land().get('message')}")
        except Unavailable as e:
            out(f"flight guard: land request failed ({e})")
    else:
        out(f"flight guard: drone armed or unknown ({s.get('state')}, armed={s.get('armed')}); "
            "waiting for the safety pilot to land and disarm")
    deadline = clock() + wait_s
    while clock() < deadline:
        sleep(0.5)
        try:
            s = client.status()
        except Unavailable:
            continue
        if safe_to_stop(s):
            out(f"flight guard: drone disarmed ({s.get('state')}); OK to stop")
            return 0
    out(f"flight guard: REFUSED. After {wait_s:.0f} s the drone is still {s.get('state')} "
        f"(armed={s.get('armed')}). Pupper's legs stay as they are. Land and disarm with the transmitter, "
        "then run stop.sh again.")
    return 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Land the drone (or refuse) before stopping the robot.")
    ap.add_argument("--drone-is-disarmed", action="store_true",
                    help="skip the check: a person can see the drone is on the ground and disarmed")
    ap.add_argument("--wait", type=float, default=60.0, help="seconds to wait for disarm (default 60)")
    args = ap.parse_args(argv)
    if args.drone_is_disarmed:
        print("flight guard: skipped (--drone-is-disarmed: a person confirmed the drone is disarmed)")
        return 0
    state_file = next((p for p in candidate_state_files() if p.exists()), None)
    return guard(Client(state_file) if state_file else None, wait_s=args.wait)


if __name__ == "__main__":
    sys.exit(main())
