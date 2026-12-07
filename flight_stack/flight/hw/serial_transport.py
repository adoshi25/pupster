"""Serial (USB) transport to the real flight controller. HARDWARE: read CONTEXT.md rule 2 first.

    from flight.hw.serial_transport import SerialTransport, BENCH
    t = SerialTransport("/dev/ttyACM0", hardware=BENCH)      # props off, drone battery unplugged

It implements the same Transport interface as flight.transport (write / read /
close), so MavLink runs over it unchanged. It refuses to open anything unless
the caller passes an explicit hardware mode, and prints the matching checklist
when it does open a port:

- BENCH: props OFF and the drone battery unplugged (inventory, parameter reads).
- SUPERVISED_FLIGHT_TEST: only when the student says a supervised flight test is
  under way (CONTEXT.md rule 2): props on, battery in, safety pilot ready.

It never lists or scans ports: the caller names one. Tests use pyserial's
`loop://` URL or a fake, never a real port.
"""

from __future__ import annotations

from typing import Callable, Optional

BENCH = "bench"
BENCH_POWERED = "bench-powered"  # props off, drone battery IN (ESCs, GPS and receiver powered)
SUPERVISED_FLIGHT_TEST = "supervised-flight-test"
MODES = (BENCH, BENCH_POWERED, SUPERVISED_FLIGHT_TEST)

CHECKLISTS = {
    BENCH: (
        "HARDWARE: opening a real flight-controller port (bench mode)",
        "  [ ] the student said OK to this, right now",
        "  [ ] props are OFF (all four)",
        "  [ ] the drone battery is UNPLUGGED (the FC runs from USB only)",
        "  [ ] nobody is running coding agents on Pupper's Pi with a drone battery connected",
    ),
    BENCH_POWERED: (
        "HARDWARE: opening a real flight-controller port (bench, drone battery IN, props OFF)",
        "  [ ] the student said OK to this, right now",
        "  [ ] props are OFF (all four), checked again since the battery went in",
        "  [ ] someone can pull the battery plug at once; kill switch in reach if the transmitter is on",
        "  [ ] this program only reads; nothing arms, tests motors or writes parameters",
    ),
    SUPERVISED_FLIGHT_TEST: (
        "HARDWARE: opening a real flight-controller port for a SUPERVISED FLIGHT TEST",
        "  [ ] the student said a supervised flight test is under way",
        "  [ ] tether set; area clear; spotter keeping people back",
        "  [ ] safety pilot on the transmitter: kill switch in RUN, authority switch OFF, throttle centred",
        "  [ ] failsafes tested this session; battery strapped; ears off; Pupper in flight pose",
        "  [ ] the test card for today's test is in hand (flight_stack/docs/TEST_CARD_*.md)",
    ),
}


class HardwareNotConfirmed(PermissionError):
    """Raised when a real port would be opened without an explicit hardware mode."""


def checklist(mode: str) -> str:
    return "\n".join(CHECKLISTS[mode])


def open_serial(port: str, baud: int = 115200, *, hardware: Optional[str] = None, timeout: float = 0.0,
                serial_for_url: Optional[Callable] = None, out: Callable[[str], None] = print):
    """Open one named port after the hardware check; returns the pyserial object."""
    if hardware not in MODES:
        raise HardwareNotConfirmed(
            f"refused to open {port!r}: pass hardware={BENCH!r} (props off, battery unplugged) or "
            f"{SUPERVISED_FLIGHT_TEST!r} (only during a supervised flight test). Nothing was opened.")
    if not port or not isinstance(port, str):
        raise ValueError("name the serial port explicitly (it is never auto-detected)")
    if port.startswith(("socket://", "rfc2217://", "spy://", "hwgrep://", "alt://", "cp2110://")):
        raise ValueError(f"refusing {port!r}: only a local serial device (or loop:// in tests) is allowed")
    if serial_for_url is None:
        import serial  # pyserial

        serial_for_url = serial.serial_for_url
    out(checklist(hardware))
    kw = dict(baudrate=baud, timeout=timeout, write_timeout=0.5)
    if not port.startswith("loop://"):
        kw["exclusive"] = True  # the supervisor is the only process that opens the FC port (D4)
    return serial_for_url(port, **kw)


class SerialTransport:
    """Transport over a named serial port. Never blocks on read."""

    def __init__(self, port: str, baud: int = 115200, *, hardware: Optional[str] = None,
                 serial_for_url: Optional[Callable] = None, out: Callable[[str], None] = print) -> None:
        self.port_name = port
        self.ser = open_serial(port, baud, hardware=hardware, timeout=0.0, serial_for_url=serial_for_url, out=out)

    def write(self, data: bytes) -> None:
        self.ser.write(bytes(data))

    def read(self) -> bytes:
        n = self.ser.in_waiting
        return self.ser.read(n) if n else b""

    def close(self) -> None:
        self.ser.close()
