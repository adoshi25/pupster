"""Part 7 (final project): Flying Pupper. Gemini asks for a few bounded flight actions.

Same two halves as every lab/ file (basics.py):

  WHAT THE ROBOT DOES: flight_status, hop, land. They check what they can now,
  then ask the flight supervisor (flight/service.py, its own process) through
  FlightClient. The supervisor decides whether and when; ArduPilot flies; a
  human safety pilot confirms every hop with the authority switch and can take
  over at any time. Gemini is never in the control loop.

  WHAT GEMINI READS: the @tool descriptions below.

Why hop doesn't use robot.queue: the supervisor is the queue for flight. It owns
the timing (wait for the pilot, arm, climb, hold, land) and keeps going if this
server restarts (DESIGN.md §9). Its preflight also refuses unless Pupper's own
queue is empty, so a hop never runs behind a walk. Like a queued job, hop
replies as soon as the request is *accepted*; the outcome comes from flight_status.

Status: proposals for the student and the TAs. Nothing here has flown.
"""

from __future__ import annotations

import asyncio
import logging
import os
import re
import sys
from pathlib import Path

from robot_api import FELL_MESSAGE, FLIGHT_POSE, MOTORS_IDLE, Result, Robot, flight_armed  # noqa: F401
from tool_registry import Param, tool

# The heights the supervisor allows (its config: allowed_heights_m). Start with only 0.5 m.
FLIGHT_HEIGHTS = ["0.5", "1.0"]
MAX_HOLD_S = 5.0  # the supervisor's max_hold_s
# The cross (D-cross-1, flight.service --cross): fly forward over an obstacle, the way Pupper faces. The supervisor
# checks these again (cross_heights_m, cross_min/max_distance_m); these only shape what Gemini can ask for.
CROSS_HEIGHTS = ["1.0"]
CROSS_MIN_M, CROSS_MAX_M = 2.0, 12.0
# A fixed leg pose held by a simple position controller while armed (DESIGN.md §8). It
# doesn't exist yet: its name is a placeholder until the TAs pick or write one.
FLIGHT_POSE_CONTROLLER = "flight_pose_controller"
# flight_stack/ros/flight_pose_controller/config: transition_s 2.0, plus a little settling.
FLIGHT_POSE_READY_S = 2.3

_client = None  # set_flight_client() replaces it (the desk tests use a fake)
log = logging.getLogger("behaviors")
REPORT_EVERY_S = 0.5  # the supervisor needs a Pupper report younger than 2 s to arm
FLIGHT_STATES = {"WAIT_AUTHORITY", "ARMING", "CLIMB", "CRUISE", "HOLD", "LANDING", "ARM_TEST"}  # a hop, cross or arm test is under way
_reporter = None  # the task that keeps reporting Pupper's readiness during a hop

# Pupper's own battery, read the way robot/server.py's /system/status does: the monorepo script
# reads an ADC on the Pi's I2C bus and prints "Battery:\t<pct>%\t<volts>V" (flight_pose_options.md).
PUPPER_BATTERY_SCRIPT = Path("/home/pi/pupperv3-monorepo/robot/utils/check_batt_voltage.py")  # = server.BATTERY_SCRIPT
PUPPER_BATTERY_MIN_V = 17.5  # PROPOSAL (TA's call): 3.5 V/cell on the script's 5-cell pack, above its 16.5 V warning
PUPPER_BATTERY_TIMEOUT_S = 3.0  # the script imports Blinka, which is slow-ish


async def flight_pose(robot: Robot) -> Result:
    """Get ready for a hop: the flight pose controller takes the legs and holds them still.

    Now: refuse while fallen or following (a person must turn follow off, the same rule as hop's
    preflight), and say so if already in the pose. Later (the job): check for a fall again, switch to
    the controller, and wait while it moves the legs into the pose. Pupper then stays in FLIGHT_POSE
    until another motion takes the legs, which robot_api refuses while the drone is armed.
    """
    if robot.fallen:
        return Result(False, FELL_MESSAGE)
    if robot.following:
        return Result(False, "follow mode is on; turn it off first (follow with enabled false), then get into the flight pose")
    if robot.state_after_queue == FLIGHT_POSE:
        return Result(True, "already in the flight pose (or about to be); ready for a hop")

    async def job() -> Result:
        if robot.fallen:
            return Result(False, FELL_MESSAGE)
        res = await robot.switch_to(FLIGHT_POSE_CONTROLLER)
        if not res.ok:
            return Result(False, f"could not get into the flight pose: {res.message}")
        await robot.sleep(FLIGHT_POSE_READY_S)
        return Result(True, "Pupper holds its flight pose; ready for a hop")

    return await robot.queue("flight pose", job, FLIGHT_POSE_READY_S, then=FLIGHT_POSE)


async def _wait_for_flight_pose(robot: Robot) -> bool:
    """Until the flight pose job has run (queue empty) and its controller holds the legs, or a few seconds."""
    deadline = robot.now() + FLIGHT_POSE_READY_S + 3.0
    while robot.now() < deadline:
        st = robot.status()
        if not st["queued"] and not st["running"] and robot.state_now == FLIGHT_POSE \
                and await robot.is_active(FLIGHT_POSE_CONTROLLER):
            return True
        await robot.sleep(0.1)
    return False


async def read_pupper_battery_v() -> tuple:
    """(volts, "") or (None, why). Runs the monorepo script once, like server.py."""
    if not PUPPER_BATTERY_SCRIPT.exists():
        return None, f"can't read Pupper's battery ({PUPPER_BATTERY_SCRIPT} not found)"
    try:
        proc = await asyncio.create_subprocess_exec("python3", str(PUPPER_BATTERY_SCRIPT),
                                                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
        out, _ = await asyncio.wait_for(proc.communicate(), PUPPER_BATTERY_TIMEOUT_S)
    except (OSError, asyncio.TimeoutError) as e:
        return None, f"can't read Pupper's battery ({type(e).__name__})"
    m = re.search(r"(\d+(?:\.\d+)?)V", out.decode(errors="replace"))
    if proc.returncode != 0 or not m:
        return None, f"can't read Pupper's battery (script exit {proc.returncode})"
    return float(m.group(1)), ""


_battery_reader = read_pupper_battery_v  # set_pupper_battery_reader() replaces it (desk tests)


def set_pupper_battery_reader(reader) -> None:
    """Use this async () -> (volts or None, why) instead of the monorepo script."""
    global _battery_reader
    _battery_reader = reader


def set_flight_client(client) -> None:
    """Use this client (anything with status/hop/land/report_pupper) instead of the real one."""
    global _client
    _client = client


def flight_client():
    """The FlightClient for the local flight service, or None if the flight code isn't installed."""
    global _client
    if _client is None:
        try:
            from flight.service import FlightClient
        except ImportError:
            lab = Path(__file__).resolve().parent
            for cand in (os.environ.get("FLIGHT_STACK_DIR"), lab.parent, lab.parent.parent / "flight_stack"):
                if cand and (Path(cand) / "flight" / "service.py").exists():
                    sys.path.append(str(cand))
                    break
            try:
                from flight.service import FlightClient
            except ImportError:
                return None
        _client = FlightClient()
    return _client


def _unavailable(e: Exception) -> str:
    return f"the flight service is not available ({e}); nothing can fly"


# ============================================================ what the robot does
async def pupper_ready(robot: Robot, check_battery: bool = False) -> tuple[bool, str]:
    """Is Pupper ready to be lifted? Flight pose held, nothing queued, not following, upright and still,
    and (before a hop, check_battery=True) Pupper's battery above PUPPER_BATTERY_MIN_V.

    Not checked yet: ears off (no API in this repo; see flight_pose_options.md).
    """
    st = robot.status()
    if st["queued"] or st["running"]:
        return False, f"Pupper is busy ({st['queued']} queued, running: {st['running']}); its queue must be empty"
    if robot.following:
        return False, "follow mode is on; turn it off first"
    if robot.fallen:
        return False, "Pupper has fallen over"
    if not await robot.is_active(FLIGHT_POSE_CONTROLLER):
        return False, f"Pupper is not in its flight pose ({FLIGHT_POSE_CONTROLLER} is not active)"
    ok, why = robot.upright()
    if not ok:
        return False, why
    if check_battery:
        volts, why = await _battery_reader()
        if volts is None:
            return False, why
        if volts < 5.0:
            return False, f"Pupper's battery reads {volts:.2f} V (wall power or no battery); it must fly on its battery"
        if volts < PUPPER_BATTERY_MIN_V:
            return False, f"Pupper's battery {volts:.2f} V is under {PUPPER_BATTERY_MIN_V:g} V; charge it first"
        return True, f"flight pose, queue empty, upright and still, Pupper's battery {volts:.1f} V"
    return True, "flight pose, queue empty, upright and still"


def _status_words(s: dict) -> str:
    parts = [f"flight state {s.get('state')}", "armed" if s.get("armed") else "disarmed", f"mode {s.get('mode')}"]
    if s.get("altitude_m") is not None:
        parts.append(f"altitude {s['altitude_m']:.2f} m")
    if s.get("battery_v") is not None:
        parts.append(f"drone battery {s['battery_v']:.1f} V ({s.get('battery_v_per_cell')} V/cell)")
    pack = s.get("pack") or {}
    if pack.get("used_mah") is not None:
        parts.append(f"{pack['used_mah']} of {pack.get('land_mark_mah')} mAh used from this pack")
    hop = s.get("hop") or {}
    if hop.get("mission") == "cross":
        along = hop.get("along_m")
        parts.append(f"crossing {hop.get('distance_m'):g} m" + ("" if along is None else
                                                                 f", {along:g} m flown, {hop.get('off_line_m'):+g} m off the line"))
    if s.get("cooldown_s_left"):
        parts.append(f"cooling down, {s['cooldown_s_left']:.0f} s left")
    text = ", ".join(parts) + "."
    if s.get("pilot_action"):
        text += f" Safety pilot, act now: {s['pilot_action']}."
    if s.get("passive_reason"):
        text += f" The safety pilot has control: {s['passive_reason']}."
    if s.get("fault_reason"):
        text += f" FAULT: {s['fault_reason']} (a person must reset it on the ground)."
    if s.get("failing_checks"):
        text += " Can't hop yet: " + "; ".join(s["failing_checks"]) + "."
    text += f" Last outcome: {s.get('last_outcome')}."
    return text


async def flight_status(robot: Robot) -> Result:
    """Read-only: what the drone and the supervisor are doing, and what would stop a hop."""
    client = flight_client()
    if client is None:
        return Result(False, "the flight code is not installed on this robot (flight_stack not found); nothing can fly")
    try:
        return Result(True, _status_words(client.status()))
    except (RuntimeError, OSError, ValueError) as e:
        return Result(False, _unavailable(e))


async def hop(robot: Robot, height: str, hold_seconds: float) -> Result:
    """Ask for one pilot-supervised hop. Replies at once: accepted (waiting for the pilot) or refused."""
    # (1) NOW: the request itself
    if height not in FLIGHT_HEIGHTS:
        return Result(False, f"height {height!r} m not allowed; allowed heights: {FLIGHT_HEIGHTS} m")
    if not (0 <= hold_seconds <= MAX_HOLD_S):
        return Result(False, f"hold_seconds {hold_seconds:g} out of range: 0 to {MAX_HOLD_S:g} s")
    return await _ask_supervisor(robot, lambda client: client.hop(float(height), float(hold_seconds)))


async def cross(robot: Robot, distance_m: float, height: str) -> Result:
    """Ask for one pilot-supervised cross: climb, fly distance_m forward the way Pupper faces, land on the far side.
    Replies at once: accepted (waiting for the pilot) or refused."""
    if height not in CROSS_HEIGHTS:
        return Result(False, f"height {height!r} m not allowed for a cross; allowed: {CROSS_HEIGHTS} m")
    if not (CROSS_MIN_M <= distance_m <= CROSS_MAX_M):
        return Result(False, f"distance {distance_m:g} m out of range: {CROSS_MIN_M:g} to {CROSS_MAX_M:g} m")
    client = flight_client()
    if client is not None and not hasattr(client, "cross"):
        return Result(False, "this robot's flight code has no cross yet (update flight_stack)")
    return await _ask_supervisor(robot, lambda client: client.cross(float(distance_m), float(height)))


async def _ask_supervisor(robot: Robot, request) -> Result:
    """Shared by hop and cross: flight pose, Pupper's preflight, then the supervisor's word, reported verbatim."""
    client = flight_client()
    if client is None:
        return Result(False, "the flight code is not installed on this robot (flight_stack not found); nothing can fly")
    # (1b) "Pupper, hover" is one request: get into the flight pose first, unless already there. Ask the service
    #      first, so the legs don't move for a hop that can't happen anyway.
    note = ""
    st = robot.status()
    if st["queued"] or st["running"]:  # never queue the pose (or a hop) behind a walk or a trick
        return Result(False, f"refused: Pupper not ready: Pupper is busy ({st['queued']} queued, running: "
                             f"{st['running']}); its queue must be empty")
    if not (robot.state_after_queue == FLIGHT_POSE and await robot.is_active(FLIGHT_POSE_CONTROLLER)):
        try:
            client.status()
        except (RuntimeError, OSError, ValueError) as e:
            return Result(False, _unavailable(e))
        res = await flight_pose(robot)
        if not res.ok:
            return Result(False, f"refused: {res.message}")
        if not await _wait_for_flight_pose(robot):
            why = f"Pupper didn't get into its flight pose ({FLIGHT_POSE_CONTROLLER} is not active); check robot_status"
            try:
                client.report_pupper(False, why)
            except (RuntimeError, OSError, ValueError):
                pass
            return Result(False, f"refused: {why}")
        note = "Pupper got into its flight pose. "
    # (2) Pupper's side of the preflight, reported to the supervisor (it refuses without a fresh "ready")
    ok, why = await pupper_ready(robot, check_battery=True)  # the battery once, here; not in flight (a read error mustn't land it)
    try:
        client.report_pupper(ok, why)
        if not ok:
            return Result(False, f"{note}refused: Pupper not ready: {why}")
        # (3) the supervisor decides; Gemini hears its reply word for word
        reply = request(client)
    except (RuntimeError, OSError, ValueError) as e:
        return Result(False, _unavailable(e))
    if reply.get("ok"):
        _start_reporting(robot, client)
    return Result(bool(reply.get("ok")), note + str(reply.get("message")))


def _start_reporting(robot: Robot, client) -> None:
    """Keep telling the supervisor how Pupper is while the hop is under way. It needs a fresh
    "ready" when the pilot switches authority on, and lands if Pupper reports a fault in flight."""
    global _reporter
    if _reporter is not None and not _reporter.done():
        _reporter.cancel()  # one reporter at a time, for the newest hop

    async def report() -> None:
        while True:
            await robot.sleep(REPORT_EVERY_S)
            try:
                if client.status().get("state") not in FLIGHT_STATES:
                    return  # landed, cancelled, pilot took over, or fault: the hop is over
                client.report_pupper(*(await pupper_ready(robot)))
            except (RuntimeError, OSError, ValueError) as e:
                log.warning("flight: can't report Pupper's state: %s", e)
                return

    _reporter = asyncio.get_event_loop().create_task(report())


async def land(robot: Robot) -> Result:
    """Land now. Always asked, never checked first: it preempts everything and is safe to repeat."""
    client = flight_client()
    if client is None:
        return Result(False, "the flight code is not installed; if the drone is flying, the safety pilot must land it")
    try:
        reply = client.land()
    except (RuntimeError, OSError, ValueError) as e:
        return Result(False, _unavailable(e) + "; if the drone is flying, the safety pilot must land it")
    return Result(bool(reply.get("ok")), str(reply.get("message")))


# ============================================================ what Gemini reads
FLIGHT_RULES = (
    " Only fly when the user explicitly asks to fly or hop; never on your own idea. A human safety pilot"
    " must confirm with a switch on their transmitter and steers the drone, so say that."
)


@tool(
    "flight_status",
    "Check the flying drone that carries Pupper: whether it is armed or flying, its flight mode, altitude,"
    " battery, what the last hop did, and which checks would stop a hop right now. Read-only. Use it to"
    " find out how a hop went instead of assuming.",
)
async def flight_status_tool(robot: Robot) -> Result:
    return await flight_status(robot)


@tool(
    "flight_pose",
    "Get Pupper ready to fly: it stands still in its flight pose, legs held, which hop needs. Call it"
    " before hop, after telling the user. It takes about 2 seconds. Any later motion (move, a trick,"
    " stand_up) leaves the pose, but not while the drone is armed.",
)
async def flight_pose_tool(robot: Robot) -> Result:
    return await flight_pose(robot)


@tool(
    "hop",
    "Pupper is attached under a drone. Use this when the user asks Pupper to hover, fly, take off or hop:"
    " one short pilot-supervised hop, a low hover. Arm, climb gently to the height,"
    " hold, land, disarm. It gets Pupper into its flight pose first if needed (about 2 s). Before calling, tell the user what is about to happen, e.g. \"Asking the safety"
    " pilot for a half-metre hop for 3 seconds\"." + FLIGHT_RULES + " It replies at once: either accepted"
    " (waiting up to 20 s for the safety pilot) or refused with the reason. Never retry a refusal unless the"
    " user asks; tell them the reason. Call flight_status for the outcome.",
    height=Param("string", "Height in metres: 0.5 (default), or 1.0 if the user asks to go higher.", enum=FLIGHT_HEIGHTS),
    hold_seconds=Param("number", "How long to hover at the height, 0 to 5 seconds. Say 3 if the user doesn't."),
)
async def hop_tool(robot: Robot, height: str, hold_seconds: float) -> Result:
    return await hop(robot, height, hold_seconds)


@tool(
    "cross",
    "Pupper is attached under a drone. Use this when the user asks Pupper to fly over something, like the"
    " fountain: a pilot-supervised flight forward over an obstacle. Arm, climb to the height, fly the distance"
    " straight ahead (the way Pupper is facing now), settle, land on the far side, disarm. Pupper must already be"
    " facing the obstacle, close to it; use turn and move first. It gets Pupper into its flight pose first if"
    " needed (about 2 s). Before calling, tell the user what is about to happen, e.g. \"Asking the safety pilot"
    " to fly me 9 metres over the fountain\"." + FLIGHT_RULES + " The safety pilot must have selected LOITER and"
    " the GPS must be good, or it is refused. It replies at once: accepted (waiting up to 20 s for the safety"
    " pilot) or refused with the reason. Never retry a refusal unless the user asks; tell them the reason. Call"
    " flight_status for the outcome. After it has landed and disarmed, call stand_up before walking again.",
    distance_m=Param("number", f"How far to fly forward, in metres, {CROSS_MIN_M:g} to {CROSS_MAX_M:g}. The fountain"
                               " crossing is 9 unless the user says otherwise."),
    height=Param("string", "Cruise height in metres. Only 1.0 is allowed.", enum=CROSS_HEIGHTS),
)
async def cross_tool(robot: Robot, distance_m: float, height: str) -> Result:
    return await cross(robot, distance_m, height)


@tool(
    "land",
    "Land the drone now (use when the user says land, stop flying, come down, or anything urgent while"
    " flying). Always safe to call, even twice; it cancels a hop that hasn't started yet. If the safety"
    " pilot has taken over, landing is up to them and this says so.",
)
async def land_tool(robot: Robot) -> Result:
    return await land(robot)


# ============================================================ robot interlock (robot_api_interlock.patch, TA review)
class FlightInterlock:
    """What robot/robot_api.py asks before moving the legs: is a hop under way? And: land.

    "Under way" = armed, or a hop waiting for the pilot / arming / flying / landing, or
    the pilot flying it (PASSIVE). If the service's file exists but it doesn't answer,
    assume it is flying (fail safe). No flight code or no service running: not flying.
    """

    def armed(self) -> bool:
        client = flight_client()
        if client is None:
            return False
        try:
            s = client.status()
        except (RuntimeError, OSError, ValueError):
            state_file = getattr(client, "state_file", None)
            return state_file is None or Path(state_file).exists()
        return bool(s.get("armed")) or s.get("state") in FLIGHT_STATES | {"PASSIVE"}

    def land(self) -> str:
        client = flight_client()
        if client is None:
            return "no flight code installed"
        try:
            return str(client.land().get("message"))
        except (RuntimeError, OSError, ValueError) as e:
            return f"flight service not answering ({e}); the safety pilot must land it"


import robot_api as _robot_api  # noqa: E402

if hasattr(_robot_api, "FLIGHT_INTERLOCK"):  # only with the interlock patch applied
    _robot_api.FLIGHT_INTERLOCK = FlightInterlock()
