"""Read-only RC channel listener, for mapping the transmitter's switches. HARDWARE: CONTEXT.md rule 2.

    python -m flight.hw.rc_listen --port /dev/cu.usbmodem101 --props-off-battery-in --seconds 30

Battery IN (the receiver is powered from it), props OFF, transmitter on. Flip one
switch at a time; every channel that moves is printed, and at the end each
channel that moved gets a summary (positions seen, so 2- or 3-position switch,
or a stick/knob).

It also prints ArduPilot's STATUSTEXT messages (it only listens to them). For the
receiver failsafe check (DECISIONS D-radio-2), switch the TRANSMITTER off during a
run: "Radio Failsafe" means the receiver stops or flags its frames on link loss,
which the supervisor's spaced overrides rely on. No such text within a few seconds
means it holds or sends set positions, and that has to be changed before flying.
Plug the battery in during a run to catch "RCInput: decoding <protocol>".

For the switch map, flip the switches in this order: MODE switch (through all its
positions), then the KILL switch, then the AUTHORITY switch. The summary lists
the channels from 5 up in the order they first moved and suggests the matching
`python -m flight.params.channels --set ...` line (check it before using it).

It also measures how much each channel jitters while held, and the longest
stretch with every channel exactly frozen. A receiver that holds its last values
when the transmitter goes off shows up as a long frozen stretch after the switch-off
(evidence for or against detecting that case from the Pi; DECISIONS D-radio-3).

How it stays read-only: it sends nothing but MAV_CMD_REQUEST_MESSAGE for
RC_CHANNELS, through inventory.guarded_write (which decodes every frame and
refuses anything that isn't a whitelisted read request before writing). No
heartbeat, as sysid 254, so ArduPilot never treats it as a ground station.
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from . import inventory
from .inventory import INVENTORY_SYSID, guarded_write

CLUSTER_US = 60  # values within this many microseconds count as one switch position
MOVE_US = 100  # a change this big from the last printed value gets printed


@dataclass
class Channel:
    first: int
    last_printed: int
    positions: List[List[int]] = field(default_factory=list)  # [centre, samples, lowest, highest]
    first_move_s: Optional[float] = None

    def add(self, v: int) -> None:
        for p in self.positions:
            if abs(p[0] - v) <= CLUSTER_US:
                p[1] += 1
                p[2], p[3] = min(p[2], v), max(p[3], v)
                return
        self.positions.append([v, 1, v, v])

    def jitter(self) -> int:
        """Largest spread of raw values inside one held position (microseconds)."""
        return max((p[3] - p[2] for p in self.positions if p[1] >= 3), default=0)

    def moved(self) -> bool:
        vals = [p[0] for p in self.positions]
        return max(vals) - min(vals) > MOVE_US

    def kind(self) -> str:
        held = sorted(p[0] for p in self.positions if p[1] >= 3)  # ignore values only passed through
        if len(self.positions) > 4 or len(held) > 3:
            return "stick or knob (many values)"
        if len(held) == 2:
            return f"2-position switch: {held[0]} / {held[1]}"
        if len(held) == 3:
            return f"3-position switch: {held[0]} / {held[1]} / {held[2]}"
        return "moved (positions: " + " / ".join(str(p[0]) for p in sorted(self.positions)) + ")"


def _request_rc(port, sysid: int, log: List[str]) -> None:
    frames: List[bytes] = []

    class _W:
        def write(self, b):
            frames.append(bytes(b))

    enc = mavlink.MAVLink(_W(), srcSystem=INVENTORY_SYSID, srcComponent=mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
    enc.command_long_send(sysid, 1, mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                          mavlink.MAVLINK_MSG_ID_RC_CHANNELS, 0, 0, 0, 0, 0, 0)
    for f in frames:
        guarded_write(port, f, log)


def listen(port, seconds: float = 30.0, *, clock: Callable[[], float] = time.monotonic,
           out: Callable[[str], None] = print, poll_hz: float = 10.0, listen_s: float = 3.0) -> Dict[str, object]:
    """Returns {"channels": {n: Channel}, "samples": int, "sent": [...], "error": str or None}."""
    log: List[str] = []
    first = inventory.detect_mavlink(port, clock, listen_s)
    hb = next((m for m in first if m.get_type() == "HEARTBEAT"), None)
    if hb is None:
        return {"channels": {}, "samples": 0, "sent": log, "error": "no MAVLink heartbeat: wrong port or baud?",
                "texts": []}
    sysid = hb.get_srcSystem()
    parser = mavlink.MAVLink(None)
    parser.robust_parsing = True
    chans: Dict[int, Channel] = {}
    texts: List[str] = []
    samples = 0
    last_frame: Optional[tuple] = None
    frozen_since: Optional[float] = None
    longest_frozen = (0.0, None, None)  # (seconds, start, end), relative to the start
    start = clock()
    next_req = start
    out(f"listening {seconds:.0f} s: flip ONE switch at a time (props off, nothing is sent but RC read requests)")
    while clock() - start < seconds:
        if clock() >= next_req:
            _request_rc(port, sysid, log)
            next_req = clock() + 1.0 / poll_hz
        data = port.read(512)
        if not data:
            inventory._sleep(0.01)
            continue
        for m in parser.parse_buffer(data) or []:
            if m.get_srcSystem() != sysid:
                continue
            if m.get_type() == "STATUSTEXT":
                text = m.text.decode(errors="replace") if isinstance(m.text, bytes) else m.text
                text = text.rstrip("\x00")
                texts.append(text)
                out(f"  t={clock() - start:5.1f}s  ArduPilot: {text}")
                continue
            if m.get_type() != "RC_CHANNELS":
                continue
            samples += 1
            if samples == 1:
                out(f"receiver: {m.chancount} channels, rssi {m.rssi}")
            now = clock() - start
            frame = tuple(getattr(m, f"chan{n}_raw") for n in range(1, min(m.chancount, 18) + 1))
            if frame != last_frame:
                frozen_since, last_frame = now, frame
            elif frozen_since is not None and now - frozen_since > longest_frozen[0]:
                longest_frozen = (now - frozen_since, frozen_since, now)
            for n in range(1, min(m.chancount, 18) + 1):
                v = getattr(m, f"chan{n}_raw")
                if v in (0, 65535):
                    continue
                c = chans.get(n)
                if c is None:
                    c = chans[n] = Channel(first=v, last_printed=v)
                c.add(v)
                if abs(v - c.last_printed) >= MOVE_US:
                    out(f"  t={clock() - start:5.1f}s  ch{n}: {c.last_printed} -> {v}")
                    c.last_printed = v
                    if c.first_move_s is None:
                        c.first_move_s = clock() - start
    return {"channels": chans, "samples": samples, "sent": log, "error": None, "texts": texts,
            "longest_frozen": longest_frozen}


def summary(res: Dict[str, object]) -> str:
    if res["error"]:
        return f"error: {res['error']}"
    if not res["samples"]:
        return "no RC_CHANNELS replies: is the battery in (the receiver needs it)?"
    chans: Dict[int, Channel] = res["channels"]  # type: ignore[assignment]
    if not chans:
        return "RC_CHANNELS arrived but with 0 channels: receiver not bound, or transmitter off"
    lines = [f"{res['samples']} RC samples. Channels that moved:"]
    moved = [n for n in sorted(chans) if chans[n].moved()]
    lines += [f"  ch{n}: {chans[n].kind()}" for n in moved] or ["  none (transmitter off or not linked?)"]
    still = [f"ch{n}={chans[n].first}" for n in sorted(chans) if n not in moved]
    if still:
        lines.append("unchanged: " + ", ".join(still))
    lines += switch_order(chans)
    lines.append("jitter while held (us): " + ", ".join(f"ch{n} {chans[n].jitter()}" for n in sorted(chans)))
    frozen = res.get("longest_frozen") or (0.0, None, None)
    if frozen[1] is not None:
        lines.append(f"longest stretch with every channel exactly frozen: {frozen[0]:.1f} s "
                     f"(t={frozen[1]:.1f} to {frozen[2]:.1f} s)")
    lines += receiver_notes(res.get("texts", []))
    return "\n".join(lines)


def switch_order(chans: Dict[int, Channel]) -> List[str]:
    """Channels 5 and up in the order they first moved; a --set suggestion if it fits mode, kill, authority."""
    order = sorted((c.first_move_s, n) for n, c in chans.items() if n >= 5 and c.moved() and c.first_move_s is not None)
    if not order:
        return []
    out = ["switches in the order they first moved: " + ", ".join(f"ch{n} at {t:.1f} s ({chans[n].kind()})"
                                                                for t, n in order)]
    if len(order) >= 3:
        mode, kill, authority = (n for _, n in order[:3])
        if chans[mode].kind().startswith("3-position") and not chans[kill].kind().startswith("stick"):
            out.append(f"if you flipped MODE, KILL, AUTHORITY in that order: python -m flight.params.channels "
                       f"--set mode={mode} kill={kill} authority={authority}")
    return out


def receiver_notes(texts: List[str]) -> List[str]:
    """What ArduPilot's messages say about the receiver (protocol, failsafe behaviour; D-radio-2)."""
    out = [f"protocol: {t.split('decoding', 1)[1].strip()}" for t in texts if "RCInput: decoding" in t][-1:]
    fs = any(t.startswith("Radio Failsafe") and "Cleared" not in t for t in texts)
    if fs:
        out.append("ArduPilot declared a radio failsafe during this run: if the transmitter was switched off, "
                   "the receiver stops or flags its frames on link loss (what D-radio-2 needs)")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Read-only RC channel listener for mapping switches.")
    ap.add_argument("--port", required=True, help="serial port (named, never auto-detected)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--props-off-battery-in", action="store_true",
                    help="required: props OFF, drone battery IN (the receiver is powered from it)")
    args = ap.parse_args(argv)
    if not args.props_off_battery_in:
        print("refused: pass --props-off-battery-in once the props are OFF (the receiver needs the battery)")
        return 2
    if not 1 <= args.seconds <= 120:
        print("refused: --seconds must be between 1 and 120")
        return 2
    from .serial_transport import BENCH_POWERED, open_serial

    with open_serial(args.port, args.baud, hardware=BENCH_POWERED, timeout=0.05) as port:
        res = listen(port, args.seconds)
    print(summary(res))
    kinds = sorted(set(res["sent"]))
    print(f"(sent {len(res['sent'])} requests, kinds: {', '.join(kinds) or 'none'})")
    return 0 if res["samples"] else 1


if __name__ == "__main__":
    sys.exit(main())
