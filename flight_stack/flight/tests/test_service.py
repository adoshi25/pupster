"""The local JSON service and its client."""

from __future__ import annotations

import json
import os
import stat
import sys
import time
import urllib.error
import urllib.request

import pytest

from flight import scenarios
from flight.clock import monotonic
from flight.config import DEFAULT
from flight.fake_vehicle import FakeVehicle
from flight.link import MavLink
from flight.service import FlightClient, FlightService, FlightServiceUnavailable
from flight.supervisor import State, Supervisor
from flight.transport import InProcessTransport


@pytest.fixture
def svc(tmp_path):
    sim = scenarios.build(False)
    service = FlightService(sim.supervisor, sim.link, DEFAULT, state_file=tmp_path / "service.json",
                            clock=sim.clock, run_loop=False).start()
    yield sim, service, FlightClient(tmp_path / "service.json")
    service.stop()


def raw(service, method, path, token=None, body=None):
    host, port = service.address
    req = urllib.request.Request(f"http://{host}:{port}{path}", method=method,
                                 data=None if body is None else body,
                                 headers={"Authorization": f"Bearer {token}"} if token else {})
    try:
        with urllib.request.urlopen(req, timeout=2) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_binds_localhost_and_writes_private_token_file(svc, tmp_path):
    sim, service, client = svc
    assert service.address[0] == "127.0.0.1"
    info = json.loads((tmp_path / "service.json").read_text())
    assert info["port"] == service.address[1] and len(info["token"]) >= 32
    if sys.platform != "win32":
        assert stat.S_IMODE(os.stat(tmp_path / "service.json").st_mode) == 0o600


def test_token_required(svc):
    sim, service, client = svc
    assert raw(service, "GET", "/status")[0] == 401
    assert raw(service, "GET", "/status", token="wrong")[0] == 401
    assert raw(service, "POST", "/land", token="wrong", body=b"{}")[0] == 401
    assert raw(service, "GET", "/status", token=service.token)[0] == 200


def test_bad_requests(svc):
    sim, service, client = svc
    assert raw(service, "POST", "/hop", service.token, b"not json")[0] == 400
    assert raw(service, "POST", "/hop", service.token, b'{"height_m": 0.5}')[0] == 400
    assert raw(service, "POST", "/pupper", service.token, b'{"ok": "yes"}')[0] == 400
    assert raw(service, "GET", "/nope", service.token)[0] == 404
    assert raw(service, "POST", "/hop", service.token, b"x" * 5000)[0] == 413


def test_status_and_refusal(svc):
    sim, service, client = svc
    s = client.status()
    assert s["state"] == "READY" and s["mode"] == "ALT_HOLD" and s["failing_checks"] == []
    r = client.hop(2.0, 3)
    assert not r["ok"] and "allowed heights" in r["message"]


def test_full_hop_through_the_client(svc):
    sim, service, client = svc
    r = client.hop(0.5, 3)
    assert r["ok"] and "waiting for the safety pilot" in r["message"]
    sim.pilot.at(sim.clock() + 1.0, "authority ON", lambda p: setattr(p, "authority", True))
    scenarios.settle(sim)
    s = client.status()
    assert s["state"] == "LANDED" and "landed and disarmed" in s["last_outcome"] and s["armed"] is False


def test_land_is_idempotent_and_pupper_reports(svc):
    sim, service, client = svc
    assert client.land()["ok"]
    assert client.land()["ok"]
    assert client.report_pupper(False, "legs relaxed")["ok"]
    sim.run(0.0)
    assert "Pupper not ready: legs relaxed" in " ".join(client.status()["failing_checks"])


def test_client_without_service(tmp_path):
    c = FlightClient(tmp_path / "missing.json")
    with pytest.raises(FlightServiceUnavailable, match="not running"):
        c.status()


def test_client_with_dead_service(tmp_path):
    f = tmp_path / "service.json"
    f.write_text(json.dumps({"host": "127.0.0.1", "port": 1, "token": "x"}))
    with pytest.raises(FlightServiceUnavailable, match="not answering"):
        FlightClient(f, timeout_s=0.5).status()


def test_client_refuses_remote_address(tmp_path):
    f = tmp_path / "service.json"
    f.write_text(json.dumps({"host": "10.1.2.3", "port": 80, "token": "x"}))
    with pytest.raises(FlightServiceUnavailable, match="non-loopback"):
        FlightClient(f).status()


def test_service_refuses_non_localhost_config(tmp_path):
    sim = scenarios.build(False)
    with pytest.raises(ValueError, match="localhost"):
        FlightService(sim.supervisor, sim.link, DEFAULT.with_(service_host="0.0.0.0"), state_file=tmp_path / "s.json")


def test_real_time_loop_connects(tmp_path):
    a, b = InProcessTransport.pair()
    vehicle = FakeVehicle(b, monotonic)
    link = MavLink(a, DEFAULT, monotonic)
    sup = Supervisor(link, DEFAULT, monotonic, param_check=lambda p: [])
    service = FlightService(sup, link, DEFAULT, state_file=tmp_path / "s.json", step_extra=vehicle.step).start()
    try:
        client = FlightClient(tmp_path / "s.json")
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and client.status()["state"] != "READY":
            time.sleep(0.05)
        assert client.status()["state"] == "READY"
    finally:
        service.stop()
    assert not (tmp_path / "s.json").exists()  # removed on stop


def test_new_pack_through_the_client(svc):
    sim, _service, client = svc
    sim.vehicle.mah_used = 700.0
    sim.run(1.0)
    assert client.status()["pack"]["used_mah"] == 700
    r = client.new_pack()
    assert r["ok"] and "resting" in r["message"]
    sim.run(0.2)
    s = client.status()
    assert s["pack"]["used_mah"] == 0 and s["pack"]["land_mark_mah"] == 3640
