"""Read-only parameter dump from a real ArduPilot flight controller. HARDWARE: CONTEXT.md rule 2.

    python -m flight.hw.param_dump --port /dev/serial/by-id/... --props-off-battery-unplugged --out live.parm

Sends only PARAM_REQUEST_LIST and PARAM_REQUEST_READ (the guarded writer refuses
everything else before a byte goes out), as sysid 254 with no heartbeat, so the
flight controller never sees a ground station. It writes nothing to the board.
Output: a Mission Planner style "NAME,VALUE" file that flight.params.check reads.
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import Callable, Dict, List, Optional

from pymavlink.dialects.v20 import ardupilotmega as mavlink

ALLOWED = {mavlink.MAVLINK_MSG_ID_PARAM_REQUEST_LIST, mavlink.MAVLINK_MSG_ID_PARAM_REQUEST_READ}


class GuardedWriter:
    """The only path to the port: decodes each frame and refuses anything but parameter reads."""

    def __init__(self, port) -> None:
        self.port = port
        self.sent: List[str] = []
        self._check = mavlink.MAVLink(None)

    def write(self, frame: bytes) -> None:
        msgs = self._check.parse_buffer(bytes(frame)) or []
        if len(msgs) != 1 or msgs[0].get_msgId() not in ALLOWED:
            raise PermissionError(f"param_dump refuses to send {[m.get_type() for m in msgs] or 'an undecodable frame'}")
        self.sent.append(msgs[0].get_type())
        self.port.write(frame)


def dump_params(port, *, timeout_s: float = 60.0, clock: Callable[[], float] = time.monotonic,
                target_system: int = 1, target_component: int = 1) -> Dict[str, object]:
    """Ask for every parameter, then re-ask for missing indices. Returns {"params", "count", "missing", "sent"}."""
    w = GuardedWriter(port)
    tx = mavlink.MAVLink(w, srcSystem=254, srcComponent=190)
    rx = mavlink.MAVLink(None)
    rx.robust_parsing = True
    params: Dict[str, float] = {}
    seen_idx = set()
    count: Optional[int] = None
    tx.param_request_list_send(target_system, target_component)
    start = last_rx = clock()
    retries = 0
    while clock() - start < timeout_s:
        data = port.read(4096)
        for m in (rx.parse_buffer(data) or []) if data else []:
            if m.get_type() == "PARAM_VALUE" and m.get_srcSystem() == target_system:
                name = m.param_id.rstrip("\x00") if isinstance(m.param_id, str) else m.param_id
                params[name] = float(m.param_value)
                count = m.param_count
                if 0 <= m.param_index < 65535:
                    seen_idx.add(m.param_index)
                last_rx = clock()
        if count is not None and len(seen_idx) >= count:
            break
        if count is not None and clock() - last_rx > 1.0 and retries < 5:
            retries += 1
            for i in sorted(set(range(count)) - seen_idx)[:50]:
                tx.param_request_read_send(target_system, target_component, b"", i)
            last_rx = clock()
        if not data:
            time.sleep(0.01)
    missing = [] if count is None else sorted(set(range(count)) - seen_idx)
    return {"params": params, "count": count, "missing": missing, "sent": w.sent}


def to_parm(params: Dict[str, float]) -> str:
    return "".join(f"{k},{v:.7g}\n" for k, v in sorted(params.items()))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Read-only ArduPilot parameter dump. Writes nothing to the board.")
    ap.add_argument("--port", required=True, help="serial port (named, never auto-detected)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", required=True, help="output .parm file")
    bench = ap.add_mutually_exclusive_group()
    bench.add_argument("--props-off-battery-unplugged", action="store_true",
                       help="confirms the bench condition (no battery, nothing can spin)")
    bench.add_argument("--props-off-battery-in", action="store_true",
                       help="confirms the props are off with the drone battery IN (as inventory and rc_listen allow: "
                            "a parameter read sends nothing that can spin a motor)")
    args = ap.parse_args(argv)
    if not (args.props_off_battery_unplugged or args.props_off_battery_in):
        print("refused: pass --props-off-battery-unplugged (or --props-off-battery-in) once the props are OFF")
        return 2
    from .serial_transport import BENCH, BENCH_POWERED, open_serial

    mode = BENCH_POWERED if args.props_off_battery_in else BENCH
    with open_serial(args.port, args.baud, hardware=mode, timeout=0.05) as port:
        res = dump_params(port)
    with open(args.out, "w") as f:
        f.write(to_parm(res["params"]))
    kinds = sorted(set(res["sent"]))
    print(f"{len(res['params'])} parameters of {res['count']} written to {args.out}; missing {len(res['missing'])}")
    print(f"(sent {len(res['sent'])} requests, kinds: {', '.join(kinds)})")
    return 0 if res["count"] and not res["missing"] else 1


if __name__ == "__main__":
    sys.exit(main())
