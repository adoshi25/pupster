#!/usr/bin/env python3
"""Desk tests for the flight tools (lab/part7_flight.py): fake robot, fake flight service.

    python3 robot/test_flight_tools.py

Uses the same fake robot as robot/test_tools.py (imported, not changed) and a
fake FlightClient, so nothing flies, nothing moves, and no service is needed.
"""

from __future__ import annotations

import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_tools as T  # noqa: E402  (installs the fake ROS and loads lab/, part7_flight included)
import part7_flight as flight  # noqa: E402

tools = T.tools

BATTERY = {"volts": 19.5, "why": "", "reads": 0}  # Pupper's battery as the fake reader reports it


async def fake_battery():
    BATTERY["reads"] += 1
    return (BATTERY["volts"], BATTERY["why"])


flight.set_pupper_battery_reader(fake_battery)


class FakeFlight:
    """Stands in for flight.service.FlightClient."""

    def __init__(self, hop_reply=None, up=True):
        self.calls = []
        self.up = up
        self.hop_reply = hop_reply or {"ok": True, "message": "accepted: waiting for the safety pilot to switch "
                                                               "authority ON (20 s). Then it arms, climbs ..."}
        self.state = {"state": "READY", "armed": False, "mode": "ALT_HOLD", "altitude_m": 0.01, "battery_v": 24.6,
                      "battery_v_per_cell": 4.1, "failing_checks": [], "last_outcome": "no hop yet",
                      "passive_reason": None, "fault_reason": None, "cooldown_s_left": 0.0}

    def _need_up(self):
        if not self.up:
            raise RuntimeError("the flight service is not running (no run/service.json)")

    def status(self):
        self._need_up()
        self.calls.append(("status",))
        return dict(self.state)

    def hop(self, h, hold):
        self._need_up()
        self.calls.append(("hop", h, hold))
        return self.hop_reply

    def cross(self, distance, height):
        self._need_up()
        self.calls.append(("cross", distance, height))
        return {"ok": True, "message": "accepted: waiting for the safety pilot to switch authority ON (20 s). Then it "
                                       f"arms, climbs to {height:g} m, flies {distance:g} m forward ..."}

    def land(self):
        self._need_up()
        self.calls.append(("land",))
        return {"ok": True, "message": "landing now (LAND mode, throttle at minimum)"}

    def report_pupper(self, ok, reason=""):
        self._need_up()
        self.calls.append(("pupper", ok, reason))
        return {"ok": True, "message": "noted"}


def Rig():
    """T.Rig, with the fake IMU streaming the way the real one does: every fake-time sleep keeps feeding
    samples at the last tilt set (hop now waits ~2 s for the flight pose; one burst of samples goes stale)."""
    rig = T.Rig()
    feed, sleep = rig.imu, rig.clock.sleep
    last = {"tilt": None, "spin": 0.0}

    def imu(tilt_deg, spin=0.0, seconds=1.5):
        last["tilt"], last["spin"] = tilt_deg, spin
        feed(tilt_deg, spin, seconds)

    async def streaming_sleep(seconds, result=None):
        seconds = max(0.0, float(seconds))
        if last["tilt"] is not None and seconds > 0:
            feed(last["tilt"], last["spin"], seconds=min(seconds, 2.0))  # advances the clock as it feeds
            seconds -= min(seconds, 2.0)
        return await sleep(seconds, result)

    rig.imu, rig.clock.sleep = imu, streaming_sleep
    return rig


def ready_rig():
    rig = Rig()
    rig.robot.controllers[flight.FLIGHT_POSE_CONTROLLER] = "active"
    rig.robot.controllers[T.LOCOMOTION_CONTROLLER] = "inactive"
    rig.imu(tilt_deg=2)
    return rig


async def flight_tools() -> None:
    print("Part 7: flight tools (fake robot, fake flight service)")
    check = T.check

    rig = ready_rig()
    try:
        decls = {d["name"]: d for d in tools.declarations(rig.ts)}
        check("flight_status, flight_pose, hop and land are offered to Gemini",
              {"flight_status", "flight_pose", "hop", "land"} <= set(decls),
              f"declared: {sorted(decls)}")
        hop_d = decls["hop"]
        check("hop's height is an enum with only 0.5 and 1.0",
              hop_d["parameters"]["properties"]["height"].get("enum") == ["0.5", "1.0"], f"got {hop_d['parameters']}")
        words = hop_d["description"].lower()
        check("hop's description says: explicit request only, safety pilot, check flight_status, no retries",
              all(w in words for w in ("explicitly", "safety pilot", "flight_status", "never retry")), words)

        # no service at all: every tool refuses clearly
        flight.set_flight_client(FakeFlight(up=False))
        for name, args in (("flight_status", {}), ("hop", {"height": "0.5", "hold_seconds": 3}), ("land", {})):
            res = await tools.call(rig.ts, name, args)
            check(f"{name} with no flight service refuses and says why", not res.ok and "not available" in res.message
                  and "not running" in res.message, f"got {res}")
        res = await tools.call(rig.ts, "land", {})
        check("... and land says the safety pilot must land it", "safety pilot must land" in res.message, f"got {res}")

        fake = FakeFlight()
        flight.set_flight_client(fake)
        res = await tools.call(rig.ts, "flight_status", {})
        check("flight_status reads the supervisor's state in words", res.ok and "READY" in res.message
              and "disarmed" in res.message and "24.6 V" in res.message, f"got {res}")
        check("... and is read-only", all(c[0] == "status" for c in fake.calls), f"calls {fake.calls}")
        fake.state.update(state="LANDING", pilot_action="on the ground 4 s but ArduPilot hasn't detected the landing "
                          "(wind or a slope?) and refuses a disarm: pilot, KILL switch to stop the motors")
        res = await tools.call(rig.ts, "flight_status", {})
        check("flight_status reads out a pilot action first thing after the state (D-land-1)",
              "Safety pilot, act now" in res.message and "KILL switch" in res.message, f"got {res}")
        fake.state.update(state="READY", pilot_action=None)

        res = await tools.call(rig.ts, "hop", {"height": "1.5", "hold_seconds": 3})
        check("a height outside the enum is refused by the registry, listing 0.5", not res.ok and "0.5" in res.message,
              f"got {res}")
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 9})
        check("a hold over 5 s is refused with the limit", not res.ok and "0 to 5 s" in res.message, f"got {res}")
        check("... and nothing reached the flight service", not [c for c in fake.calls if c[0] == "hop"],
              f"calls {fake.calls}")

        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("hop with Pupper ready: reports ready, asks the supervisor, Gemini hears its reply",
              res.ok and "waiting for the safety pilot" in res.message
              and fake.calls[-2][0] == "pupper" and fake.calls[-2][1] is True and fake.calls[-1] == ("hop", 0.5, 3.0),
              f"got {res}, calls {fake.calls[-3:]}")

        fake.hop_reply = {"ok": False, "message": "refused: preflight checks failed: flight mode is STABILIZE; "
                                                  "the safety pilot must select ALT_HOLD"}
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("a supervisor refusal reaches Gemini word for word", not res.ok and "ALT_HOLD" in res.message,
              f"got {res}")

        res = await tools.call(rig.ts, "land", {})
        check("land always asks the supervisor", res.ok and fake.calls[-1] == ("land",), f"got {res}")

        # after an accepted hop, Pupper's readiness keeps being reported until the hop is over
        fake = FakeFlight()
        flight.set_flight_client(fake)
        fake.state["state"] = "WAIT_AUTHORITY"
        reads_before = BATTERY["reads"]
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        n0 = sum(1 for c in fake.calls if c[0] == "pupper")
        for _ in range(8):  # 4 s of (fake) time
            rig.imu(tilt_deg=2, seconds=0.5)
            await rig.clock.sleep(0)
            for _ in range(50):
                await T._real_sleep(0)
        n1 = sum(1 for c in fake.calls if c[0] == "pupper")
        check("while a hop waits for the pilot, Pupper's readiness is reported again and again (the supervisor "
              "needs one under 2 s old)", n1 - n0 >= 4, f"{n1 - n0} reports in 4 s")
        fake.state["state"] = "LANDED"
        for _ in range(4):
            rig.imu(tilt_deg=2, seconds=0.5)
            for _ in range(50):
                await T._real_sleep(0)
        n2 = sum(1 for c in fake.calls if c[0] == "pupper")
        for _ in range(4):
            rig.imu(tilt_deg=2, seconds=0.5)
            for _ in range(50):
                await T._real_sleep(0)
        check("... and stops once the hop is over", sum(1 for c in fake.calls if c[0] == "pupper") == n2,
              f"calls {fake.calls[-4:]}")
        check("Pupper's battery is read once per hop request, not by the in-flight reporter",
              BATTERY["reads"] == reads_before + 1, f"{BATTERY['reads'] - reads_before} reads")
    finally:
        rig.close()

    # the cross (D-cross-1): fly over the fountain
    rig = ready_rig()
    try:
        decls = {d["name"]: d for d in tools.declarations(rig.ts)}
        check("cross is offered to Gemini", "cross" in decls, f"declared: {sorted(decls)}")
        d = decls["cross"]
        check("cross's height is an enum with only 1.0", d["parameters"]["properties"]["height"].get("enum") == ["1.0"],
              f"got {d['parameters']}")
        words = d["description"].lower()
        check("cross's description: fountain, the way Pupper faces, LOITER, safety pilot, flight_status, stand_up",
              all(w in words for w in ("fountain", "facing", "loiter", "safety pilot", "flight_status", "stand_up",
                                       "never retry")), words)
        fake = FakeFlight()
        flight.set_flight_client(fake)
        res = await tools.call(rig.ts, "cross", {"distance_m": 30, "height": "1.0"})
        check("a cross over 12 m is refused before the service", not res.ok and "2 to 12 m" in res.message
              and not [c for c in fake.calls if c[0] == "cross"], f"got {res}")
        res = await tools.call(rig.ts, "cross", {"distance_m": 9, "height": "1.0"})
        check("cross with Pupper ready: reports ready, asks the supervisor, Gemini hears its reply",
              res.ok and "9 m forward" in res.message and fake.calls[-2][:2] == ("pupper", True)
              and fake.calls[-1] == ("cross", 9.0, 1.0), f"got {res}, calls {fake.calls[-3:]}")
        fake.state.update(state="CRUISE", armed=True, mode="LOITER",
                          hop={"mission": "cross", "distance_m": 9.0, "along_m": 4.2, "off_line_m": -0.3})
        res = await tools.call(rig.ts, "flight_status", {})
        check("flight_status reads out the cross's progress", "crossing 9 m, 4.2 m flown" in res.message, f"got {res}")

        class OldClient:  # a flight service from before D-cross-1: no cross method
            def __init__(self):
                self.f = FakeFlight()
                self.status, self.hop, self.land, self.report_pupper = (self.f.status, self.f.hop, self.f.land,
                                                                        self.f.report_pupper)
        flight.set_flight_client(OldClient())
        res = await tools.call(rig.ts, "cross", {"distance_m": 9, "height": "1.0"})
        check("an older flight service without cross: a clear refusal", not res.ok and "no cross" in res.message,
              f"got {res}")
    finally:
        rig.close()

    # Pupper's battery (N5)
    rig = ready_rig()
    try:
        fake = FakeFlight()
        flight.set_flight_client(fake)
        for volts, why, words, label in (
                (17.4, "", "under 17.5 V", "a low Pupper battery refuses the hop, naming the limit"),
                (None, "can't read Pupper's battery (script exit 1)", "can't read", "an unreadable battery refuses the hop"),
                (0.3, "", "wall power", "a wall-power reading refuses the hop")):
            BATTERY.update(volts=volts, why=why)
            res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
            check(label, not res.ok and words in res.message and not [c for c in fake.calls if c[0] == "hop"],
                  f"got {res}")
        BATTERY.update(volts=19.5, why="")
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("... and a good one is reported to the supervisor with the voltage",
              res.ok and "19.5 V" in [c for c in fake.calls if c[0] == "pupper"][-1][2], f"calls {fake.calls[-2:]}")
        flight.PUPPER_BATTERY_SCRIPT, saved = Path("/nonexistent/check_batt_voltage.py"), flight.PUPPER_BATTERY_SCRIPT
        v, why = await flight.read_pupper_battery_v()
        flight.PUPPER_BATTERY_SCRIPT = saved
        check("the real reader says so when the monorepo script isn't there (desk, laptop)",
              v is None and "not found" in why, f"got {v}, {why}")
        fake.state["pack"] = {"used_mah": 240, "land_mark_mah": 1430}
        res = await tools.call(rig.ts, "flight_status", {})
        check("flight_status mentions how much of this drone pack is used", "240 of 1430 mAh" in res.message,
              f"got {res}")
    finally:
        rig.close()

    # Pupper not ready: the flight pose can't be reached (here: the controller won't load)
    rig = Rig()
    try:
        fake = FakeFlight()
        flight.set_flight_client(fake)
        rig.imu(tilt_deg=2)
        real_switch = rig.ts.switch_to

        async def no_flight_pose(controller, start_clip=""):
            if controller == flight.FLIGHT_POSE_CONTROLLER:
                return T.robot_api.Result(False, f"could not load controllers ['{controller}']")
            return await real_switch(controller, start_clip)

        rig.ts.switch_to = no_flight_pose
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("hop when the flight pose can't be reached is refused, naming the controller",
              not res.ok and flight.FLIGHT_POSE_CONTROLLER in res.message, f"got {res}")
        check("... the supervisor is told Pupper isn't ready, and no hop is asked",
              ("pupper", False) == fake.calls[-1][:2] and not [c for c in fake.calls if c[0] == "hop"],
              f"calls {fake.calls}")
    finally:
        rig.close()

    # flight_pose gets Pupper into the pose, and then hop's own check passes
    rig = Rig()
    try:
        fake = FakeFlight()
        flight.set_flight_client(fake)
        rig.robot.controllers[flight.FLIGHT_POSE_CONTROLLER] = "inactive"
        rig.imu(tilt_deg=2)
        res = await tools.call(rig.ts, "flight_pose", {})
        check("flight_pose is accepted and queued", res.ok and "queued" in res.message, f"got {res}")
        check("... and Pupper will be in the flight pose afterwards",
              rig.ts.state_after_queue == flight.FLIGHT_POSE, f"state_after_queue {rig.ts.state_after_queue}")
        await rig.settle()
        check("... the flight pose controller holds the legs, and nothing else does",
              rig.robot.active() == {flight.FLIGHT_POSE_CONTROLLER} or
              [c for c in rig.robot.active() if c in rig.ts.leg_controllers] == [flight.FLIGHT_POSE_CONTROLLER],
              f"active: {rig.robot.active()}")
        check("... and robot.state_now is FLIGHT_POSE", rig.ts.state_now == flight.FLIGHT_POSE, f"{rig.ts.state_now}")
        rig.imu(tilt_deg=2)  # the fake clock moved on while the pose settled; the real IMU streams all the time
        ok, why = await flight.pupper_ready(rig.ts)
        check("... so hop's Pupper check passes", ok, why)
        res = await tools.call(rig.ts, "flight_pose", {})
        check("asking again says it's already in the pose", res.ok and "already" in res.message, f"got {res}")
        res = await tools.call(rig.ts, "move", {"direction": "forward", "duration": 1.0})
        await rig.settle()
        check("a move afterwards (drone not armed) leaves the pose for walking",
              res.ok and T.LOCOMOTION_CONTROLLER in rig.robot.active(), f"got {res}; active {rig.robot.active()}")
        rig.ts.following = True
        res = await tools.call(rig.ts, "flight_pose", {})
        check("flight_pose refuses while following, and says how to fix it",
              not res.ok and "follow" in res.message, f"got {res}")
    finally:
        rig.close()

    # "Pupper, hover" from standing: one hop call gets into the flight pose itself, then asks the supervisor
    rig = Rig()
    try:
        fake = FakeFlight()
        flight.set_flight_client(fake)
        rig.robot.controllers[flight.FLIGHT_POSE_CONTROLLER] = "inactive"
        rig.imu(tilt_deg=2)
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("hop from standing gets into the flight pose, then is accepted",
              res.ok and "flight pose" in res.message and [c for c in fake.calls if c[0] == "hop"],
              f"got {res}; calls {fake.calls}")
        check("... the flight pose controller holds the legs", flight.FLIGHT_POSE_CONTROLLER in rig.robot.active(),
              f"active {rig.robot.active()}")
        decls = {d["name"]: d for d in tools.declarations(rig.ts)}
        words = decls["hop"]["description"].lower()
        check("hop's description covers 'hover' and 'fly'", "hover" in words and "fly" in words, words[:120])
    finally:
        rig.close()

    # flight service down: hop refuses without moving the legs
    rig = Rig()
    try:
        flight.set_flight_client(FakeFlight(up=False))
        rig.robot.controllers[flight.FLIGHT_POSE_CONTROLLER] = "inactive"
        rig.imu(tilt_deg=2)
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("with no flight service, hop refuses and the legs don't move into the pose",
              not res.ok and "not available" in res.message and flight.FLIGHT_POSE_CONTROLLER not in rig.robot.active(),
              f"got {res}; active {rig.robot.active()}")
    finally:
        rig.close()

    # Pupper busy: something queued
    rig = ready_rig()
    try:
        fake = FakeFlight()
        flight.set_flight_client(fake)
        await rig.ts.wait(5.0)
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("hop while Pupper's queue is busy is refused", not res.ok and "queue must be empty" in res.message,
              f"got {res}")
    finally:
        rig.close()

    # Fallen / tilted
    rig = ready_rig()
    try:
        fake = FakeFlight()
        flight.set_flight_client(fake)
        rig.imu(tilt_deg=40)
        res = await tools.call(rig.ts, "hop", {"height": "0.5", "hold_seconds": 3})
        check("hop while Pupper is tilted is refused with the tilt", not res.ok and "tilted" in res.message,
              f"got {res}")
    finally:
        rig.close()
    flight.set_flight_client(None)


async def interlock() -> None:
    """robot_api.py interlocks (robot_api_interlock.patch): only with that patch applied."""
    if not hasattr(T.robot_api, "FLIGHT_INTERLOCK"):
        print("robot interlock: robot_api_interlock.patch not applied, skipped")
        return
    print("Robot interlocks while the drone is armed (robot_api_interlock.patch)")
    check = T.check
    rig = ready_rig()
    try:
        fake = FakeFlight()
        flight.set_flight_client(fake)
        check("the interlock is installed", isinstance(T.robot_api.FLIGHT_INTERLOCK, flight.FlightInterlock))
        res = await rig.ts.switch_to(T.LOCOMOTION_CONTROLLER)
        check("not flying: the legs switch as usual", res.ok, f"got {res}")
        await rig.ts.switch_to(flight.FLIGHT_POSE_CONTROLLER)

        fake.state.update(state="HOLD", armed=True)
        res = await rig.ts.switch_to(T.LOCOMOTION_CONTROLLER)
        check("armed: switch_to refuses any controller but the flight pose", not res.ok and "armed" in res.message,
              f"got {res}")
        res = await rig.ts.switch_to(None)
        check("... including relaxing the legs", not res.ok, f"got {res}")
        res = await rig.ts.switch_to(flight.FLIGHT_POSE_CONTROLLER)
        check("... but the flight pose controller is allowed", res.ok, f"got {res}")
        res = await rig.call("stand_up")
        check("armed: motion tools are refused before anything is queued",
              not res.ok and "not queued" in res.message and rig.ts.commands.empty(), f"got {res}")
        res = await tools.call(rig.ts, "move", {"distance": 1.0}) if "move" in tools.TOOLS else res
        check("... move too", not res.ok, f"got {res}")

        n = len(fake.calls)
        res = await tools.call(rig.ts, "stop", {})
        check("armed: stop asks the drone to land", ("land",) in fake.calls[n:] and "land" in res.message,
              f"got {res}, calls {fake.calls[n:]}")
        n = len(fake.calls)
        rig.robot.send("/emergency_stop", T._DataMsg())
        await rig.settle()
        check("armed: the gamepad e-stop lands too", ("land",) in fake.calls[n:], f"calls {fake.calls[n:]}")
        check("... and doesn't relax the legs in the air", flight.FLIGHT_POSE_CONTROLLER in rig.robot.active(),
              f"active {sorted(rig.robot.active())}")
        rig.clock.now += 3.0  # past the gamepad e-stop's 2 s window
        rig.robot.send("/rosout", T._Msg(name=flight.FLIGHT_POSE_CONTROLLER, msg=T.robot_api.ESTOP_LOG))
        await rig.settle()
        check("armed: a tilt e-stop doesn't relax the legs (airborne tilt is the supervisor's job)",
              rig.ts.fallen is None and flight.FLIGHT_POSE_CONTROLLER in rig.robot.active(),
              f"fallen {rig.ts.fallen}, active {sorted(rig.robot.active())}")

        fake.state.update(state="WAIT_AUTHORITY", armed=False)
        res = await rig.call("stand_up")
        check("a hop waiting for the pilot also blocks leg motion", not res.ok, f"got {res}")

        fake.up = False
        fake.state_file = "/nonexistent/service.json"
        res = await rig.call("stand_up")
        check("no flight service running: the legs work normally", res.ok, f"got {res}")

        fake.up = True
        fake.state.update(state="LANDED", armed=False)
        res = await rig.ts.switch_to(T.LOCOMOTION_CONTROLLER)
        check("after landing and disarming: normal again", res.ok, f"got {res}")
    finally:
        rig.close()
        flight.set_flight_client(None)


def main() -> None:
    asyncio.run(flight_tools())
    print()
    asyncio.run(interlock())
    print()
    if T.FAIL:
        print(f"{T.FAIL} check(s) failed, {T.PASS} passed.")
        raise SystemExit(1)
    print(f"All {T.PASS} flight checks passed. (Desk tests only: nothing has flown.)")


if __name__ == "__main__":
    main()
