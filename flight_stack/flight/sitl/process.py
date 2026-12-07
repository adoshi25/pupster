"""Start and stop an ArduCopter SITL process that this code owns (never anything else).

    with SitlProcess(defaults=[...], sup_port=14560, obs_port=14561) as sitl:
        ...

- The binary is ROOT/ardupilot/build/sitl/bin/arducopter (Copter-4.7.3), or $ARDUPILOT_SITL.
- It runs in a fresh temporary directory (its eeprom.bin and logs go there), with
  --wipe, so every run starts from the defaults files and nothing carries over.
- SERIAL0 is a UDP client to 127.0.0.1:sup_port (the supervisor's link);
  SERIAL1 is a UDP client to 127.0.0.1:obs_port (the harness: observation, SITL params).
  The simulated receiver listens on UDP 127.0.0.1:rc_port (16 x uint16 PWM, as
  Tools/autotest's rc_thread sends it).
- `owns(pid)` lets flight.sitl.params check a parameter write goes to this process only.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import tempfile
import time
from pathlib import Path
from typing import List, Optional, Sequence

ROOT = Path(__file__).resolve().parents[3]  # flying_pupper/
ARDUPILOT = ROOT / "ardupilot"
DEFAULT_BINARY = ARDUPILOT / "build" / "sitl" / "bin" / "arducopter"
COPTER_DEFAULTS = ARDUPILOT / "Tools" / "autotest" / "default_params" / "copter.parm"
HOME = "37.4275,-122.1697,30,0"  # an open field; only the EKF origin cares


def binary() -> Path:
    return Path(os.environ.get("ARDUPILOT_SITL", DEFAULT_BINARY))


def copter_defaults() -> Path:
    """ArduPilot's copter.parm in the tree the binary was built in (ardupilot/build/sitl/bin/arducopter), so
    $ARDUPILOT_SITL anywhere works; else ROOT/ardupilot as before."""
    tree = binary().resolve().parents[3] if len(binary().resolve().parents) > 3 else ARDUPILOT
    cand = tree / "Tools" / "autotest" / "default_params" / "copter.parm"
    return cand if cand.exists() else COPTER_DEFAULTS


def available() -> bool:
    return binary().exists() and copter_defaults().exists()


class SitlProcess:
    def __init__(self, defaults: Sequence[Path] = (), *, sup_port: int, obs_port: int, instance: int = 0,
                 model: str = "x:flying_pupper_6s.json", speedup: float = 1.0, home: str = HOME) -> None:
        self.defaults = [copter_defaults(), *map(Path, defaults)]
        self.sup_port, self.obs_port, self.instance = sup_port, obs_port, instance
        self.model, self.speedup, self.home = model, speedup, home
        self.rc_port = 5501 + 10 * instance
        self.proc: Optional[subprocess.Popen] = None
        self.dir: Optional[Path] = None

    def cmd(self) -> List[str]:
        return [str(binary()), "--model", self.model, "--speedup", f"{self.speedup:g}", "--wipe",
                "--instance", str(self.instance), "--home", self.home,
                "--defaults", ",".join(str(p) for p in self.defaults),
                "--serial0", f"udpclient:127.0.0.1:{self.sup_port}",
                "--serial1", f"udpclient:127.0.0.1:{self.obs_port}",
                "--rc-in-port", str(self.rc_port)]

    def start(self) -> "SitlProcess":
        if not available():
            missing = binary() if not binary().exists() else copter_defaults()
            raise FileNotFoundError(f"SITL file not found: {missing} (build it: ./waf configure --board sitl && ./waf copter)")
        self.dir = Path(tempfile.mkdtemp(prefix="sitl_"))
        # SITL loads a JSON frame model by a path relative to its working directory
        shutil.copy(Path(__file__).resolve().parent / "flying_pupper_6s.json", self.dir)
        self.log = open(self.dir / "sitl.log", "w")
        self.proc = subprocess.Popen(self.cmd(), cwd=self.dir, stdout=self.log, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True)
        time.sleep(0.3)
        if self.proc.poll() is not None:
            raise RuntimeError(f"SITL exited at once: {(self.dir / 'sitl.log').read_text()[-2000:]}")
        return self

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def owns(self, pid: Optional[int] = None) -> bool:
        """True if this object started a SITL process that is still running (and pid, if given, is it)."""
        return self.alive() and (pid is None or pid == self.proc.pid)

    def stop(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGTERM)
                self.proc.wait(timeout=5)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=5)
        if getattr(self, "log", None):
            self.log.close()
        if self.dir is not None and not os.environ.get("SITL_KEEP_DIR"):
            shutil.rmtree(self.dir, ignore_errors=True)

    def log_tail(self, n: int = 2000) -> str:
        try:
            return (self.dir / "sitl.log").read_text()[-n:]
        except (OSError, TypeError):
            return ""

    def __enter__(self) -> "SitlProcess":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()
