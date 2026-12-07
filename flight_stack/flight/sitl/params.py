"""Parameter reads and writes for a SITL process this code started. The ONLY param-write code in the stack.

Night-2 hard rule: parameter writes go only to a SITL process we started, through
flight/sitl/ code that checks it. So `SitlParams` refuses to be built unless:
- it is handed the SitlProcess object that started the simulator, and that process is still running;
- the transport is a UdpTransport bound to 127.0.0.1 on that process's observer port,
  sending to a loopback address;
- the replies come from the simulator (SITL heartbeats name the autopilot ArduPilot and
  the parameter list contains SIM_ parameters, which real flight controllers don't have).
It checks the process is still alive before every write. The production MavLink class
(flight/link.py) still has no parameter-write function.
"""

from __future__ import annotations

import ipaddress
import time
from typing import Dict, Optional

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from ..transport import UdpTransport
from .process import SitlProcess


class NotOurSitl(PermissionError):
    pass


class _W:
    def __init__(self, t):
        self.t = t

    def write(self, b):
        self.t.write(b)


class SitlParams:
    def __init__(self, sitl: SitlProcess, transport: UdpTransport) -> None:
        if not isinstance(sitl, SitlProcess) or not sitl.owns():
            raise NotOurSitl("parameter writes only go to a SITL process this code started and that is running")
        if not isinstance(transport, UdpTransport):
            raise NotOurSitl("SITL params only over a UdpTransport on 127.0.0.1")
        host, port = transport.sock.getsockname()
        if not ipaddress.ip_address(host).is_loopback or port != sitl.obs_port:
            raise NotOurSitl(f"transport is {host}:{port}, not 127.0.0.1:{sitl.obs_port} (this SITL's SERIAL1)")
        self.sitl, self.t = sitl, transport
        self.tx = mavlink.MAVLink(_W(transport), srcSystem=245, srcComponent=190)
        self.rx = mavlink.MAVLink(None)
        self.rx.robust_parsing = True
        self.values: Dict[str, float] = {}
        self.verified_sitl = False

    def _pump(self, on_msg=None) -> None:
        data = self.t.read()
        if not data:
            return
        if self.t.remote is not None and not ipaddress.ip_address(self.t.remote[0]).is_loopback:
            raise NotOurSitl("peer is not on loopback")
        for m in self.rx.parse_buffer(data) or []:
            if m.get_type() == "PARAM_VALUE":
                self.values[m.param_id] = float(m.param_value)
            if on_msg:
                on_msg(m)

    def wait_heartbeat(self, timeout_s: float = 20.0) -> None:
        got = []
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and not got:
            self._pump(lambda m: got.append(m) if m.get_type() == "HEARTBEAT"
                       and m.autopilot == mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA else None)
            time.sleep(0.01)
        if not got:
            raise TimeoutError(f"no heartbeat from SITL on 127.0.0.1:{self.sitl.obs_port}\n{self.sitl.log_tail()}")

    def fetch_all(self, timeout_s: float = 30.0) -> Dict[str, float]:
        self.wait_heartbeat()
        self.tx.param_request_list_send(1, 1)
        count: Optional[int] = None
        seen = set()
        end = time.monotonic() + timeout_s
        last = time.monotonic()
        retries = 0

        def on(m):
            nonlocal count, last
            if m.get_type() == "PARAM_VALUE":
                count = m.param_count
                seen.add(m.param_index)
                last = time.monotonic()

        while time.monotonic() < end:
            self._pump(on)
            if count is not None and len(seen) >= count:
                break
            if count is not None and time.monotonic() - last > 1.0 and retries < 5:
                retries += 1
                for i in sorted(set(range(count)) - seen)[:100]:
                    self.tx.param_request_read_send(1, 1, b"", i)
                last = time.monotonic()
            time.sleep(0.005)
        self.verified_sitl = any(k.startswith("SIM_") for k in self.values)
        if not self.verified_sitl:
            raise NotOurSitl("no SIM_ parameters: this is not a simulator, refusing to touch it")
        return dict(self.values)

    def get(self, name: str, timeout_s: float = 3.0) -> float:
        self.values.pop(name, None)
        self.tx.param_request_read_send(1, 1, name.encode(), -1)
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and name not in self.values:
            self._pump()
            time.sleep(0.005)
        if name not in self.values:
            raise TimeoutError(f"SITL didn't report {name}")
        return self.values[name]

    def set(self, name: str, value: float, timeout_s: float = 3.0) -> float:
        """PARAM_SET on our SITL only; returns the value SITL reports back."""
        if not self.sitl.owns():
            raise NotOurSitl("the SITL process is gone; refusing to send PARAM_SET")
        if not self.verified_sitl:
            raise NotOurSitl("call fetch_all() first (it checks this is a simulator)")
        self.values.pop(name, None)
        self.tx.param_set_send(1, 1, name.encode(), float(value), mavlink.MAV_PARAM_TYPE_REAL32)
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and name not in self.values:
            self._pump()
            time.sleep(0.005)
        if name not in self.values:
            raise TimeoutError(f"SITL didn't confirm {name}")
        return self.values[name]
