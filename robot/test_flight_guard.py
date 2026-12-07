#!/usr/bin/env python3
"""Desk tests for robot/flight_guard.py (what stop.sh runs first). Nothing flies, nothing moves.

    python3 robot/test_flight_guard.py
"""

from __future__ import annotations

import json
import sys
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import flight_guard as G  # noqa: E402

PASS = FAIL = 0


def check(name, ok, why=""):
    global PASS, FAIL
    if ok:
        PASS += 1
        print(f"  ok    {name}")
    else:
        FAIL += 1
        print(f"  FAIL  {name}: {why}")


class FakeClient:
    """Plays back a list of status replies; land() records the call and can change the script."""

    def __init__(self, statuses, after_land=None, fail_status=False):
        self.statuses, self.after_land, self.fail_status = list(statuses), after_land, fail_status
        self.landed = 0

    def status(self):
        if self.fail_status:
            raise G.Unavailable("connection refused")
        return self.statuses.pop(0) if len(self.statuses) > 1 else self.statuses[0]

    def land(self):
        self.landed += 1
        if self.after_land is not None:
            self.statuses = list(self.after_land)
        return {"ok": True, "message": "landing now"}


def run(client, wait_s=5.0):
    t = [0.0]
    lines = []
    rc = G.guard(client, wait_s=wait_s, out=lines.append, clock=lambda: t[0],
                 sleep=lambda s: t.__setitem__(0, t[0] + s))
    return rc, " | ".join(lines)


def unit():
    print("flight_guard decisions")
    rc, txt = run(None)
    check("no flight service: OK to stop", rc == 0, txt)

    rc, txt = run(FakeClient([{"state": "READY", "armed": False}]))
    check("disarmed and READY: OK to stop", rc == 0, txt)

    c = FakeClient([{"state": "HOLD", "armed": True}],
                   after_land=[{"state": "LANDING", "armed": True}] * 4 + [{"state": "LANDED", "armed": False}])
    rc, txt = run(c)
    check("hop under way: asks to land, waits, then OK", rc == 0 and c.landed == 1 and "landing now" in txt, txt)

    c = FakeClient([{"state": "HOLD", "armed": True}], after_land=[{"state": "LANDING", "armed": True}])
    rc, txt = run(c, wait_s=3)
    check("still armed after the wait: REFUSED", rc == 1 and "REFUSED" in txt and "legs stay" in txt, txt)

    c = FakeClient([{"state": "PASSIVE", "armed": True}] * 3 + [{"state": "PASSIVE", "armed": False}])
    rc, txt = run(c)
    check("pilot has control: no land request, waits for disarm", rc == 0 and c.landed == 0, txt)

    rc, txt = run(FakeClient([{"state": "READY", "armed": None}]), wait_s=2)
    check("armed unknown counts as armed: REFUSED", rc == 1, txt)

    c = FakeClient([{"state": "WAIT_AUTHORITY", "armed": False}], after_land=[{"state": "READY", "armed": False}])
    rc, txt = run(c)
    check("hop waiting for the pilot: cancelled, then OK", rc == 0 and c.landed == 1, txt)

    rc, txt = run(FakeClient([], fail_status=True))
    check("service file exists but no answer: REFUSED (assume flying)",
          rc == 1 and "REFUSED" in txt and "--drone-is-disarmed" in txt, txt)

    check("escape hatch: --drone-is-disarmed skips the check", G.main(["--drone-is-disarmed"]) == 0)


def over_http():
    """The real Client against a tiny local server that speaks like flight.service."""
    print("flight_guard client over HTTP (127.0.0.1)")
    state = {"state": "HOLD", "armed": True}
    seen = []

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _reply(self, code, body):
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _authed(self):
            if self.headers.get("Authorization") != "Bearer tok":
                self._reply(401, {"ok": False, "message": "bad token"})
                return False
            return True

        def do_GET(self):
            seen.append(("GET", self.path))
            if self._authed():
                self._reply(200, state)

        def do_POST(self):
            seen.append(("POST", self.path))
            self.rfile.read(int(self.headers.get("Content-Length", 0)))
            if self._authed():
                state.update({"state": "LANDED", "armed": False})
                self._reply(200, {"ok": True, "message": "landing now"})

    srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "service.json"
            f.write_text(json.dumps({"host": "127.0.0.1", "port": srv.server_address[1], "token": "tok"}))
            rc, txt = run(G.Client(f))
            check("lands through POST /land, then sees disarmed", rc == 0 and ("POST", "/land") in seen, txt)
            f.write_text(json.dumps({"host": "10.0.0.5", "port": 1, "token": "tok"}))
            rc, txt = run(G.Client(f))
            check("non-loopback address refused (treated as not answering)", rc == 1, txt)
    finally:
        srv.shutdown()


def stop_sh():
    print("stop.sh")
    text = (Path(__file__).resolve().parent / "stop.sh").read_text()
    lines = [ln for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    guard_i = next((i for i, ln in enumerate(lines) if "flight_guard.py" in ln), None)
    first_action = next(i for i, ln in enumerate(lines) if "curl" in ln or "pkill" in ln)
    check("stop.sh runs flight_guard.py before anything else", guard_i is not None and guard_i < first_action,
          f"guard line {guard_i}, first action {first_action}")
    check("stop.sh exits if the guard refuses", guard_i is not None and "exit 1" in lines[guard_i])


def main():
    unit()
    print()
    over_http()
    print()
    stop_sh()
    print()
    if FAIL:
        print(f"{FAIL} check(s) failed, {PASS} passed.")
        raise SystemExit(1)
    print(f"All {PASS} flight guard checks passed. (Desk tests only: nothing has flown.)")


if __name__ == "__main__":
    main()
