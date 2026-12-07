"""Local JSON API for the supervisor, on 127.0.0.1 only, protected by a random token.

    GET  /status                       -> the supervisor's status dict
    POST /hop    {"height_m", "hold_s"} -> {"ok", "message"} at once (accepted or refused)
    POST /cross  {"distance_m", "height_m"} -> {"ok", "message"} at once (only with --cross; D-cross-1)
    POST /land                          -> {"ok", "message"}
    POST /pupper {"ok", "reason"}       -> the robot side reports Pupper's readiness or a fault
    POST /reset_fault                   -> for a person at the drone (no Gemini tool calls this)
    POST /new_pack                      -> a person fitted a fresh pack: count mAh and armed time from zero

Every request needs `Authorization: Bearer <token>`. The token and port are
written to a JSON file (default `flight_stack/run/service.json`, mode 0600)
that only local processes of the same user can read. Uses only the standard
library (http.server, urllib), so it runs the same on macOS, Linux and Windows.

DESIGN.md mentions a Unix socket; START_HERE asks for something that also works
on Windows, so this is HTTP on the loopback interface instead (DECISIONS.md).

Run it against the fake vehicle:   python -m flight.service --fake
Or against SITL:                   python -m flight.service --udp 14550
Real flight controller (HARDWARE):  python -m flight.service --serial /dev/ttyACM0 --props-off-battery-unplugged
                                    (or --supervised-flight-test, only when the student says one is under way)
(Real hardware needs a serial transport in flight/hw, which isn't written yet.)
"""

from __future__ import annotations

import argparse
import hmac
import ipaddress
import json
import logging
import os
import secrets
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Callable, Optional

from .clock import Clock, monotonic
from .config import DEFAULT, FlightConfig
from .supervisor import Supervisor

log = logging.getLogger("flight.service")

DEFAULT_STATE_FILE = Path(__file__).resolve().parent.parent / "run" / "service.json"
MAX_BODY = 4096


class FlightService:
    """The supervisor's loop plus the HTTP API.

    `step_extra(dt)` runs first in every loop (the demo steps the fake vehicle
    there). With `run_loop=False` nothing ticks by itself: tests call `step()`.
    """

    def __init__(self, supervisor: Supervisor, link, cfg: FlightConfig = DEFAULT, *,
                 state_file: Path = DEFAULT_STATE_FILE, clock: Clock = monotonic,
                 step_extra: Optional[Callable[[float], None]] = None, run_loop: bool = True) -> None:
        cfg.validate()
        self.sup, self.link, self.cfg, self.clock = supervisor, link, cfg, clock
        self.state_file = Path(state_file)
        self.step_extra = step_extra
        self.run_loop = run_loop
        self.token = secrets.token_urlsafe(32)
        self._stop = threading.Event()
        self._threads: list = []
        self.httpd: Optional[ThreadingHTTPServer] = None
        self._last_step: Optional[float] = None

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> "FlightService":
        handler = _make_handler(self)
        self.httpd = ThreadingHTTPServer((self.cfg.service_host, self.cfg.service_port), handler)
        self.httpd.daemon_threads = True
        self._write_state_file()
        t = threading.Thread(target=self.httpd.serve_forever, name="flight-http", daemon=True)
        t.start()
        self._threads.append(t)
        if self.run_loop:
            t = threading.Thread(target=self._loop, name="flight-loop", daemon=True)
            t.start()
            self._threads.append(t)
        log.info("flight service on http://%s:%d (token in %s)", *self.address, self.state_file)
        return self

    def stop(self) -> None:
        self._stop.set()
        if self.httpd:
            self.httpd.shutdown()
            self.httpd.server_close()
        for t in self._threads:
            t.join(2.0)
        try:
            self.state_file.unlink()
        except FileNotFoundError:
            pass

    @property
    def address(self):
        assert self.httpd is not None
        return self.httpd.server_address[:2]

    def _write_state_file(self) -> None:
        self.state_file.parent.mkdir(parents=True, exist_ok=True)
        host, port = self.address
        tmp = self.state_file.with_suffix(".tmp")
        fd = os.open(str(tmp), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, "w") as f:
            json.dump({"host": host, "port": port, "token": self.token, "pid": os.getpid()}, f)
        try:
            os.chmod(tmp, 0o600)  # best effort on Windows
        except OSError:
            pass
        os.replace(tmp, self.state_file)

    # ---------------------------------------------------------------- the loop
    def step(self) -> None:
        """One loop iteration: extra stepping, read the link, tick the supervisor."""
        now = self.clock()
        dt = 0.0 if self._last_step is None else now - self._last_step
        self._last_step = now
        with self.sup.lock:  # every use of the link happens under this one lock
            if self.step_extra is not None:
                self.step_extra(dt)
            self.link.update()
            self.sup.tick()

    def _loop(self) -> None:
        period = 1.0 / self.cfg.loop_hz
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                self.step()
            except Exception:  # the supervisor handles its own errors; this is a last resort
                log.exception("flight loop step failed")
            next_t += period
            delay = next_t - time.monotonic()
            if delay < 0:
                next_t = time.monotonic()  # overran: don't try to catch up (the supervisor sees the gap)
                delay = 0
            self._stop.wait(delay)

    # ---------------------------------------------------------------- requests
    def handle(self, method: str, path: str, body: dict) -> tuple:
        """(http status, response dict). Called from HTTP threads."""
        if method == "GET" and path == "/status":
            return 200, self.sup.status()
        if method == "POST" and path == "/hop":
            try:
                height, hold = float(body["height_m"]), float(body["hold_s"])
            except (KeyError, TypeError, ValueError):
                return 400, {"ok": False, "message": 'hop needs {"height_m": number, "hold_s": number}'}
            return 200, self.sup.request_hop(height, hold).as_dict()
        if method == "POST" and path == "/cross":
            try:
                distance, height = float(body["distance_m"]), float(body["height_m"])
            except (KeyError, TypeError, ValueError):
                return 400, {"ok": False, "message": 'cross needs {"distance_m": number, "height_m": number}'}
            return 200, self.sup.request_cross(distance, height).as_dict()
        if method == "POST" and path == "/land":
            return 200, self.sup.request_land().as_dict()
        if method == "POST" and path == "/pupper":
            if not isinstance(body.get("ok"), bool):
                return 400, {"ok": False, "message": 'pupper needs {"ok": true|false, "reason": "..."}'}
            self.sup.report_pupper(body["ok"], str(body.get("reason", "")))
            return 200, {"ok": True, "message": "noted"}
        if method == "POST" and path == "/reset_fault":
            return 200, self.sup.reset_fault().as_dict()
        if method == "POST" and path == "/new_pack":
            return 200, self.sup.new_pack().as_dict()
        return 404, {"ok": False, "message": f"no such endpoint {method} {path}"}


def _make_handler(service: FlightService):
    class Handler(BaseHTTPRequestHandler):
        server_version = "FlyingPupper/1"

        def log_message(self, fmt, *args):  # quiet; the supervisor logs what matters
            log.debug("http %s", fmt % args)

        def _reply(self, status: int, payload: dict) -> None:
            data = json.dumps(payload).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _authorised(self) -> bool:
            if not ipaddress.ip_address(self.client_address[0]).is_loopback:
                return False
            got = self.headers.get("Authorization", "")
            want = f"Bearer {service.token}"
            return hmac.compare_digest(got.encode(), want.encode())

        def _serve(self, method: str) -> None:
            if not self._authorised():
                self._reply(401, {"ok": False, "message": "missing or wrong token"})
                return
            body: dict = {}
            if method == "POST":
                n = int(self.headers.get("Content-Length") or 0)
                if n > MAX_BODY:
                    self._reply(413, {"ok": False, "message": "request too large"})
                    return
                raw = self.rfile.read(n) if n else b"{}"
                try:
                    body = json.loads(raw or b"{}")
                    if not isinstance(body, dict):
                        raise ValueError
                except ValueError:
                    self._reply(400, {"ok": False, "message": "body must be a JSON object"})
                    return
            try:
                status, payload = service.handle(method, self.path.split("?")[0], body)
            except Exception as e:
                log.exception("request failed")
                status, payload = 500, {"ok": False, "message": f"service error: {type(e).__name__}: {e}"}
            self._reply(status, payload)

        def do_GET(self):
            self._serve("GET")

        def do_POST(self):
            self._serve("POST")

    return Handler


# ==================================================================== client
class FlightServiceUnavailable(RuntimeError):
    """The flight service isn't running or can't be reached."""


class FlightClient:
    """Talks to a FlightService. Finds the port and token in the state file."""

    def __init__(self, state_file: Path = DEFAULT_STATE_FILE, timeout_s: float = 2.0) -> None:
        self.state_file = Path(os.environ.get("FLIGHT_SERVICE_FILE", state_file))
        self.timeout_s = timeout_s

    def _endpoint(self) -> tuple:
        try:
            info = json.loads(self.state_file.read_text())
            return info["host"], int(info["port"]), info["token"]
        except FileNotFoundError:
            raise FlightServiceUnavailable(f"the flight service is not running (no {self.state_file})") from None
        except (ValueError, KeyError) as e:
            raise FlightServiceUnavailable(f"the flight service file {self.state_file} is unreadable: {e}") from None

    def _call(self, method: str, path: str, body: Optional[dict] = None) -> dict:
        host, port, token = self._endpoint()
        if not ipaddress.ip_address(host).is_loopback:
            raise FlightServiceUnavailable(f"refusing non-loopback flight service address {host}")
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(f"http://{host}:{port}{path}", data=data, method=method,
                                     headers={"Authorization": f"Bearer {token}", "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                return json.loads(resp.read())
        except urllib.error.HTTPError as e:
            try:
                return json.loads(e.read())
            except ValueError:
                raise FlightServiceUnavailable(f"flight service answered HTTP {e.code}") from None
        except (urllib.error.URLError, OSError, TimeoutError) as e:
            raise FlightServiceUnavailable(f"the flight service is not answering ({e})") from None

    def status(self) -> dict:
        return self._call("GET", "/status")

    def hop(self, height_m: float, hold_s: float) -> dict:
        return self._call("POST", "/hop", {"height_m": height_m, "hold_s": hold_s})

    def cross(self, distance_m: float, height_m: float) -> dict:
        return self._call("POST", "/cross", {"distance_m": distance_m, "height_m": height_m})

    def land(self) -> dict:
        return self._call("POST", "/land", {})

    def new_pack(self) -> dict:
        """For a person at the drone after fitting a fresh pack (no Gemini tool calls this)."""
        return self._call("POST", "/new_pack", {})

    def report_pupper(self, ok: bool, reason: str = "") -> dict:
        return self._call("POST", "/pupper", {"ok": ok, "reason": reason})


# ==================================================================== command line
def main(argv=None) -> None:
    p = argparse.ArgumentParser(description="Run the flight supervisor service (localhost only).")
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--fake", action="store_true", help="drive the fake vehicle in this process (no hardware)")
    src.add_argument("--udp", type=int, metavar="PORT", help="listen for MAVLink on 127.0.0.1:PORT (e.g. SITL)")
    src.add_argument("--serial", metavar="DEVICE", help="HARDWARE: the flight controller's USB serial port (named, never scanned)")
    hw = p.add_mutually_exclusive_group()
    hw.add_argument("--props-off-battery-unplugged", action="store_true", help="with --serial: bench mode")
    hw.add_argument("--supervised-flight-test", action="store_true",
                    help="with --serial: only when the student says a supervised flight test is under way")
    hw.add_argument("--props-off-arm-test", action="store_true",
                    help="with --serial: PROPS OFF. A hop request only arms, idles the motors a few seconds and "
                         "disarms; it never climbs (the student asked for it)")
    p.add_argument("--cross", action="store_true",
                   help="allow crosses (D-cross-1): fly forward in the pilot's LOITER over an obstacle; adds the pitch "
                        "channel to the override whitelist (used only in CRUISE)")
    p.add_argument("--baud", type=int, default=115200, help="with --serial")
    p.add_argument("--gps", action="store_true", help="fake vehicle: with a GPS")
    p.add_argument("--state-file", type=Path, default=DEFAULT_STATE_FILE)
    args = p.parse_args(argv)
    if args.serial and not (args.props_off_battery_unplugged or args.supervised_flight_test or args.props_off_arm_test):
        p.error("--serial needs --props-off-battery-unplugged (bench), --props-off-arm-test or --supervised-flight-test")
    if args.props_off_arm_test and not args.serial:
        p.error("--props-off-arm-test goes with --serial")
    cfg = DEFAULT.with_(arm_test_s=5.0) if args.props_off_arm_test else DEFAULT
    if args.cross:
        if args.props_off_arm_test:
            p.error("--cross can't go with --props-off-arm-test")
        cfg = cfg.with_(cross_enabled=True)
        print("CROSS enabled: a cross request flies forward in LOITER (GPS) after the pilot's authority switch.")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")

    from .link import MavLink
    from .params.safety import load_safety_list, request_names
    from .transport import InProcessTransport, UdpTransport

    step_extra = None
    safety = load_safety_list()
    if args.fake:
        from .fake_vehicle import FakeVehicle
        a, b = InProcessTransport.pair()
        vehicle = FakeVehicle(b, monotonic, gps=args.gps)
        step_extra = vehicle.step
        golden = dict(vehicle.params)
        transport = a
        print("FAKE VEHICLE: nothing here touches hardware.")
    else:
        if args.serial:
            from .hw.serial_transport import BENCH, SUPERVISED_FLIGHT_TEST, SerialTransport
            armed_mode = args.supervised_flight_test or args.props_off_arm_test  # both can arm the motors
            transport = SerialTransport(args.serial, args.baud, hardware=SUPERVISED_FLIGHT_TEST if armed_mode else BENCH)
            if args.props_off_arm_test:
                print("PROPS-OFF ARM TEST: a hop request arms, idles the motors 5 s and disarms. Props OFF.")
        else:
            transport = UdpTransport(args.udp)
        golden = {}  # no golden file loaded: preflight will refuse ("not in the golden file")
        golden_file = Path(__file__).resolve().parent / "params" / "golden.parm"
        if golden_file.exists():
            from .params.check import parse_param_file
            golden = parse_param_file(golden_file)
    from .params.check import compare
    link = MavLink(transport, cfg, monotonic)
    sup = Supervisor(link, cfg, monotonic, param_names=request_names(safety),
                     param_check=lambda live: compare(live, golden, safety))
    svc = FlightService(sup, link, cfg, state_file=args.state_file, step_extra=step_extra).start()
    print(f"flight service on http://{svc.address[0]}:{svc.address[1]}  (token in {svc.state_file})")
    import signal

    def _terminate(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)  # `kill` / stop.sh: shut down cleanly, remove the token file
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        svc.stop()


if __name__ == "__main__":
    main()
