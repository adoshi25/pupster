"""The supervised hop (DESIGN.md §5): a deterministic state machine over the link.

    DISCONNECTED → CONNECTED → READY → WAIT_AUTHORITY → ARMING → CLIMB → HOLD → LANDING → LANDED → READY
                                          plus PASSIVE (pilot took over) and FAULT (needs a person)
    A cross (D-cross-1) is the same with CRUISE between CLIMB and HOLD: CLIMB → CRUISE → HOLD (settle) → LANDING.

Rules it keeps:
- The only flight inputs it ever sends are the throttle override (channel 3) and
  a mode change to LAND, plus, in a cross's CRUISE only, a bounded forward pitch-stick
  override in the pilot's LOITER (D-cross-1, opt-in with cfg.cross_enabled). It never selects ALT_HOLD (the pilot does), never
  overrides roll, pitch, mode or switch channels, never forces arming, and never
  calls flight termination.
- Every hop is bounded (height from a fixed list, hold ≤ max, timeouts on every
  phase) and every path ends in LAND or PASSIVE.
- Pilot-takeover latch: authority switched off, or a flight mode the supervisor
  didn't choose, means PASSIVE. In PASSIVE it sends one "release all channels"
  message and then nothing else for the rest of the flight (heartbeats go on,
  so ArduPilot's GCS failsafe doesn't fire on the pilot).
- FAULT refuses everything until a person resets it with the drone on the ground.

The clock is injected, so tests drive it with simulated time. `tick()` is called
by whoever owns the loop (the Sim in tests, the service's runner thread live).
"""

from __future__ import annotations

import collections
import logging
import threading
from dataclasses import dataclass
from enum import Enum
from typing import Callable, Deque, Dict, List, Optional, Protocol, Sequence, Tuple

from . import envelope as E
from .clock import Clock
from .config import MODE_ALT_HOLD, MODE_LAND, MODE_LOITER, FlightConfig, mode_name
from .telemetry import LANDED_ON_GROUND, PackState, PupperReport, Telemetry

log = logging.getLogger("flight.supervisor")


class State(str, Enum):
    DISCONNECTED = "DISCONNECTED"
    CONNECTED = "CONNECTED"
    READY = "READY"
    WAIT_AUTHORITY = "WAIT_AUTHORITY"
    ARMING = "ARMING"
    CLIMB = "CLIMB"
    HOLD = "HOLD"
    LANDING = "LANDING"
    CRUISE = "CRUISE"  # a cross: forward along the heading in LOITER (pitch stick), until the far side
    ARM_TEST = "ARM_TEST"  # props off: armed on the ground, idling, then disarm (cfg.arm_test_s)
    LANDED = "LANDED"
    PASSIVE = "PASSIVE"
    FAULT = "FAULT"


SENDING_STATES = {State.ARMING, State.CLIMB, State.CRUISE, State.HOLD, State.LANDING, State.ARM_TEST}  # the only states that send commands
AIRBORNE_STATES = {State.CLIMB, State.CRUISE, State.HOLD, State.LANDING}
GROUND_STATES = {State.DISCONNECTED, State.CONNECTED, State.READY, State.LANDED}
DISCONNECT_AFTER_S = 3.0  # on the ground, no heartbeat this long = DISCONNECTED


class LinkAPI(Protocol):
    """What the supervisor needs from a link (MavLink, or a fake in unit tests)."""

    def telemetry(self) -> Telemetry: ...
    def send_throttle(self, pwm: int) -> None: ...
    def send_sticks(self, throttle_pwm: int, pitch_pwm: Optional[int] = None) -> None: ...
    def release_overrides(self) -> None: ...
    def set_mode(self, mode: int) -> None: ...
    def arm(self) -> None: ...
    def disarm(self) -> None: ...


@dataclass(frozen=True)
class Reply:
    """What a request gets back at once (the outcome comes later, from status)."""

    ok: bool
    message: str

    def as_dict(self) -> dict:
        return {"ok": self.ok, "message": self.message}


ParamCheck = Callable[[Dict[str, float]], Optional[List[str]]]
"""Live params -> differences from the golden file ([] = all equal), or None if incomplete."""


class Supervisor:
    def __init__(self, link: LinkAPI, cfg: FlightConfig, clock: Clock, *, param_check: Optional[ParamCheck] = None,
                 param_names: Sequence[str] = ()) -> None:
        cfg.validate()
        self.link, self.cfg, self.clock = link, cfg, clock
        self.param_check = param_check
        # the safety list, plus read-only stick trims and deadzones for the centred-sticks check
        self.param_names = tuple(param_names) + tuple(n for n in E.stick_param_names() if param_names and n not in param_names)
        self._param_retries, self._param_last_ask = 0, float("-inf")
        self.lock = threading.RLock()
        self.state = State.DISCONNECTED
        self.state_since = clock()
        self.events: Deque[Tuple[float, str, str]] = collections.deque(maxlen=500)
        self.last_outcome = "no hop yet"
        self.fault_reason: Optional[str] = None
        self.passive_reason: Optional[str] = None
        self.pupper: Optional[PupperReport] = None
        self.param_differences: Optional[List[str]] = None
        # loop timing
        self._last_tick: Optional[float] = None
        self._periods: Deque[Tuple[float, float]] = collections.deque()  # (t, period)
        self.last_period: Optional[float] = None
        # ground altitude history, for the "barometer steady" check
        self._ground_alts: Deque[Tuple[float, float]] = collections.deque()
        self._last_rezero: Optional[float] = None  # D-baro-4
        # (t, altitude, climb rate) while airborne, for the altitude-vs-climb check (D-baro-1)
        self._vertical: Deque[Tuple[float, float, float]] = collections.deque()
        self._vertical_source: Optional[str] = None
        self._motor_sat_since: Dict[int, float] = {}  # motor index -> when it reached full output (D-motor-1)
        # the current hop
        self.height_m = 0.0
        self.hold_s = 0.0
        self.request_at = 0.0
        self.saw_authority_off = False
        self.arm_sent_at: Optional[float] = None
        self.mode_switch_at_start: Optional[int] = None  # mode switch position when authority went on
        self.motor_full: int = cfg.motor_saturation_pwm  # this board's 'no thrust left' output (motor_full_pwm)
        self.arm_test_until: float = 0.0  # ARM_TEST: when to disarm
        self.flight_mode: int = MODE_ALT_HOLD  # the pilot's mode at authority-on (D-mode-1); the hop stays in it
        self.takeoff_gps: Optional[Tuple[float, float]] = None
        # the cross (D-cross-1): "hop" or "cross", and the line it flies
        self.mission = "hop"
        self.cross_distance_m = 0.0
        self.cross_heading_rad: Optional[float] = None
        self.cross_forward_pwm: Optional[int] = None
        self.cross_progress: Optional[Tuple[float, float]] = None
        self.hold_started: Optional[float] = None
        self.land_reason = ""
        self.pilot_action = ""  # something only the safety pilot can do now, for flight_status (D-land-1)
        self._down_since: Optional[float] = None
        self.land_confirmed = False
        self._last_land_cmd = -1e9
        self._last_disarm_cmd = -1e9
        self.disarmed_at: Optional[float] = None
        self._connected_once = False
        self.telemetry_snapshot: Optional[Telemetry] = None
        # the pack in use: mAh and armed time count from new_pack() or an FC reboot (D-bat-3)
        self.pack_baseline_mah = 0.0  # until a person says "new pack", count everything the FC counted
        self.pack_armed_s = 0.0
        self._last_fc_used: Optional[float] = None
        self._sag_since: Optional[float] = None

    # ================================================================ requests (any thread)
    def request_hop(self, height_m: float, hold_s: float) -> Reply:
        """One bounded hop. Replies at once: accepted (waiting for the pilot) or a refusal with its reason."""
        with self.lock:
            bad = E.check_hop_request(height_m, hold_s, self.cfg)
            if bad:
                return Reply(False, f"refused: {bad}")
            if self.state != State.READY:
                return Reply(False, f"refused: {self._not_ready_reason()}")
            t = self.link.telemetry()
            reasons = self._preflight(t)
            if reasons:
                return Reply(False, "refused: preflight checks failed: " + "; ".join(reasons))
            self.height_m, self.hold_s = float(height_m), float(hold_s)
            self.mission, self.cross_progress = "hop", None
            self.request_at = self.clock()
            on = E.authority_on(t, self.cfg)
            self.saw_authority_off = on is False
            self._to(State.WAIT_AUTHORITY, f"hop {height_m:g} m, hold {hold_s:g} s requested")
            wait = f"{self.cfg.wait_authority_s:g} s"
            how = ("switch authority ON" if self.saw_authority_off
                   else "switch authority OFF and back ON (it must be a fresh action)")
            if self.cfg.arm_test_s > 0:
                return Reply(True, f"accepted (props-off ARM TEST): waiting for the safety pilot to {how} ({wait}). "
                                   f"Then the motors arm and spin at idle for {self.cfg.arm_test_s:g} s, and disarm. "
                                   "It never climbs. Check flight_status for the outcome.")
            return Reply(True, f"accepted: waiting for the safety pilot to {how} ({wait}). Then it arms, climbs to "
                               f"{height_m:g} m, holds {hold_s:g} s and lands. Check flight_status for the outcome.")

    def request_cross(self, distance_m: float, height_m: float) -> Reply:
        """One bounded cross (D-cross-1): climb in the pilot's LOITER, fly distance_m forward along the heading at
        authority-on, settle, LAND. Replies at once: accepted (waiting for the pilot) or refused with its reason."""
        with self.lock:
            bad = E.check_cross_request(distance_m, height_m, self.cfg)
            if bad:
                return Reply(False, f"refused: {bad}")
            if self.state != State.READY:
                return Reply(False, f"refused: {self._not_ready_reason()}")
            t = self.link.telemetry()
            reasons = self._preflight(t) + E.cross_preflight_reasons(t, self.cfg, self._params(), height_m)
            if reasons:
                return Reply(False, "refused: preflight checks failed: " + "; ".join(reasons))
            if self.cfg.arm_test_s > 0:
                return Reply(False, "refused: the service is in props-off ARM TEST mode; use hop for the arm test")
            self.height_m, self.hold_s = float(height_m), self.cfg.cross_settle_s
            self.mission, self.cross_distance_m, self.cross_progress = "cross", float(distance_m), None
            self.request_at = self.clock()
            on = E.authority_on(t, self.cfg)
            self.saw_authority_off = on is False
            self._to(State.WAIT_AUTHORITY, f"cross {distance_m:g} m at {height_m:g} m requested")
            how = ("switch authority ON" if self.saw_authority_off
                   else "switch authority OFF and back ON (it must be a fresh action)")
            return Reply(True, f"accepted: waiting for the safety pilot to {how} ({self.cfg.wait_authority_s:g} s). "
                               f"Then it arms, climbs to {height_m:g} m, flies {distance_m:g} m forward the way it "
                               "faces now (LOITER, GPS), settles and lands. Check flight_status for the outcome.")

    def request_land(self) -> Reply:
        """Land now. Preempts everything; asking twice is harmless."""
        with self.lock:
            s = self.state
            if s in (State.CLIMB, State.CRUISE, State.HOLD):
                self._to_landing("land requested")
                return Reply(True, "landing now (LAND mode, throttle at minimum)")
            if s == State.ARM_TEST:
                self.arm_test_until = self.clock()  # disarm now
                return Reply(True, "arm test: disarming now")
            if s == State.ARMING:
                self._to_landing("land requested during arming")
                return Reply(True, "hop cancelled during arming; disarming / landing")
            if s == State.WAIT_AUTHORITY:
                self.last_outcome = "hop cancelled before arming (land requested)"
                self._to(State.READY, self.last_outcome)
                return Reply(True, "hop cancelled before arming; the drone never armed")
            if s == State.LANDING:
                return Reply(True, f"already landing ({self.land_reason})")
            if s == State.PASSIVE:
                return Reply(False, "not sent: the safety pilot has control (pilot-takeover latch, "
                                    f"{self.passive_reason}); the supervisor sends nothing more this flight")
            if s == State.FAULT:
                return Reply(False, f"FAULT: {self.fault_reason}; a person must reset it on the ground")
            return Reply(True, f"already on the ground ({s.value}); nothing to land")

    def report_pupper(self, ok: bool, reason: str = "") -> None:
        """The robot side says whether Pupper is ready (or, in flight, has a fault)."""
        with self.lock:
            self.pupper = PupperReport(bool(ok), str(reason)[:200], self.clock())
            if not ok and self.state in AIRBORNE_STATES | {State.ARMING}:
                self._event(f"Pupper reports a fault: {reason}")

    def reset_fault(self) -> Reply:
        with self.lock:
            if self.state != State.FAULT:
                return Reply(False, f"not in FAULT (state {self.state.value})")
            t = self.link.telemetry()
            if t.armed is not False:
                return Reply(False, "won't reset: the drone is not reported disarmed")
            if t.landed_state not in (None, LANDED_ON_GROUND):
                return Reply(False, "won't reset: the drone is not reported on the ground")
            self.fault_reason = None
            self._to(State.LANDED, "FAULT reset by a person on the ground")
            return Reply(True, "FAULT cleared; READY after the cooldown")

    def new_pack(self) -> Reply:
        """A person has fitted a fresh pack: count mAh and armed time from zero again. Ground only."""
        with self.lock:
            t = self.link.telemetry()
            if t.armed is not False or self.state in SENDING_STATES | {State.WAIT_AUTHORITY, State.PASSIVE}:
                return Reply(False, "won't reset the pack count: the drone is not reported disarmed on the ground")
            self.pack_baseline_mah = t.battery_used_mah or 0.0
            self.pack_armed_s = 0.0
            self._event(f"new pack: counting from {self.pack_baseline_mah:.0f} mAh on the FC's counter")
            rest = "" if t.battery_v is None else f" (resting at {t.battery_v / self.cfg.battery_cells:.2f} V/cell)"
            return Reply(True, f"pack count reset{rest}; the resting-voltage check still applies before every hop")

    def pack(self, now: Optional[float] = None) -> PackState:
        t = self.telemetry_snapshot
        used = None if t is None or t.battery_used_mah is None else max(0.0, t.battery_used_mah - self.pack_baseline_mah)
        sag = 0.0 if self._sag_since is None else (now if now is not None else self.clock()) - self._sag_since
        return PackState(used_mah=used, armed_s=self.pack_armed_s, sag_for_s=sag)

    # ================================================================ status
    def status(self) -> dict:
        with self.lock:
            t = self.telemetry_snapshot or self.link.telemetry()
            now = self.clock()
            failing = self._preflight(t) if self.state in (State.READY, State.CONNECTED, State.LANDED) else []
            cooldown = (max(0.0, self.cfg.cooldown_s - (now - self.disarmed_at))
                        if self.state == State.LANDED and self.disarmed_at is not None else 0.0)
            return {
                "state": self.state.value,
                "seconds_in_state": round(now - self.state_since, 1),
                "armed": t.armed,
                "mode": mode_name(t.mode),
                "altitude_m": None if t.altitude is None else round(t.altitude.value_m, 2),
                "altitude_source": None if t.altitude is None else t.altitude.source,
                "battery_v": None if t.battery_v is None else round(t.battery_v, 2),
                "battery_v_per_cell": None if t.battery_v is None else round(t.battery_v / self.cfg.battery_cells, 2),
                "battery_current_a": None if t.battery_current_a is None else round(t.battery_current_a, 1),
                "pack": self._pack_status(now),
                "gps_healthy": E.gps_healthy(t, self.cfg),
                "authority_on": E.authority_on(t, self.cfg),
                "throttle_override": getattr(self.link, "last_throttle", None),
                "hop": ({"mission": self.mission, "height_m": self.height_m, "hold_s": self.hold_s,
                         **({"distance_m": self.cross_distance_m,
                             "along_m": None if self.cross_progress is None else round(self.cross_progress[0], 1),
                             "off_line_m": None if self.cross_progress is None else round(self.cross_progress[1], 1)}
                            if self.mission == "cross" else {})}
                        if self.state in SENDING_STATES | {State.WAIT_AUTHORITY} else None),
                "failing_checks": failing,
                "cooldown_s_left": round(cooldown, 1),
                "last_outcome": self.last_outcome,
                "passive_reason": self.passive_reason if self.state == State.PASSIVE else None,
                "fault_reason": self.fault_reason,
                "pilot_action": (self.pilot_action or None) if self.state == State.LANDING else None,
                "recent_events": [f"{e[0]:.2f} {e[1]}: {e[2]}" for e in list(self.events)[-8:]],
                # ArduPilot's own words (PreArm reasons, failsafes), newest last: say why it won't arm
                "ardupilot_messages": list(t.status_texts[-6:]),
            }

    # ================================================================ the loop
    def tick(self) -> None:
        with self.lock:
            now = self.clock()
            if self._last_tick is not None:
                self.last_period = now - self._last_tick
                self._periods.append((now, self.last_period))
                while self._periods and self._periods[0][0] < now - 1.0:
                    self._periods.popleft()
            self._last_tick = now
            t = self.link.telemetry()
            self.telemetry_snapshot = t
            self._track_pack(t, now)
            try:
                getattr(self, f"_tick_{self.state.value.lower()}")(t, now)
            except Exception as e:  # a bug must still end in LAND (airborne) or FAULT (ground)
                log.exception("supervisor tick failed in %s", self.state.value)
                if self.state in AIRBORNE_STATES and self.state != State.LANDING:
                    self._to_landing(f"internal error: {type(e).__name__}: {e}")
                elif self.state == State.ARMING:
                    self._to_landing(f"internal error while arming: {type(e).__name__}: {e}")
                elif self.state not in (State.LANDING, State.PASSIVE):
                    self._fault(f"internal error: {type(e).__name__}: {e}")

    # ---------------------------------------------------------------- ground states
    def _tick_disconnected(self, t: Telemetry, now: float) -> None:
        if t.heartbeat_age is not None and t.heartbeat_age <= self.cfg.preflight_heartbeat_max_age_s:
            self._on_connect()
            self._to(State.CONNECTED, "heartbeat from the flight controller")

    def _on_connect(self) -> None:
        for name in ("request_streams", "request_autopilot_version"):
            fn = getattr(self.link, name, None)
            if fn:
                fn()
        if self.param_names and hasattr(self.link, "request_params"):
            self.link.request_params(self.param_names)
        self._param_retries, self._param_last_ask = 0, self.clock()
        self._connected_once = True

    def _tick_connected(self, t: Telemetry, now: float) -> None:
        if self._lost(t):
            return
        if t.armed:
            self._to_passive("the drone was already armed when the supervisor connected (someone else is flying)")
            return
        if t.armed is False:
            self._to(State.READY, "connected, disarmed")

    def _tick_ready(self, t: Telemetry, now: float) -> None:
        if self._lost(t):
            return
        self._track_ground(t, now)
        self._update_params()
        if t.armed:
            self._to_passive("the drone was armed by someone else (not the supervisor)")
            return
        self._maybe_rezero(t, now)

    def _tick_landed(self, t: Telemetry, now: float) -> None:
        if self._lost(t):
            return
        if t.armed:
            self._to_passive("the drone was armed by someone else after landing")
            return
        if self.disarmed_at is None:
            self.disarmed_at = now
        self._track_ground(t, now)
        if now - self.disarmed_at >= self.cfg.cooldown_s:
            self._update_params()
            self._to(State.READY, f"cooldown {self.cfg.cooldown_s:g} s done")

    def _tick_fault(self, t: Telemetry, now: float) -> None:
        pass  # refuses everything until reset_fault()

    def _tick_passive(self, t: Telemetry, now: float) -> None:
        if t.armed is False:
            self.disarmed_at = now
            self.last_outcome = f"pilot took over ({self.passive_reason}); the drone is now disarmed"
            self._to(State.LANDED, "disarmed after the pilot took over")

    # ---------------------------------------------------------------- the hop
    def _tick_wait_authority(self, t: Telemetry, now: float) -> None:
        if t.armed:
            self._to_passive("the drone was armed by someone else while waiting for authority")
            return
        if now - self.request_at > self.cfg.wait_authority_s:
            self.last_outcome = (f"cancelled: the safety pilot didn't switch authority on within "
                                 f"{self.cfg.wait_authority_s:g} s")
            self._to(State.READY, self.last_outcome)
            return
        self._track_ground(t, now)
        on = E.authority_on(t, self.cfg)
        if on is False:
            self.saw_authority_off = True
        elif on and self.saw_authority_off:
            reasons = self._preflight(t)
            if self.mission == "cross":
                reasons += E.cross_preflight_reasons(t, self.cfg, self._params(), self.height_m)
            if reasons:
                self.last_outcome = "cancelled at authority-on: " + "; ".join(reasons)
                self._to(State.READY, self.last_outcome)
                return
            self.arm_sent_at = None
            self.mode_switch_at_start = E.mode_switch_position(t.rc(self.cfg.mode_channel))
            self.flight_mode = t.mode
            if self.mission == "cross":
                self.cross_heading_rad = t.yaw_rad
                self.cross_forward_pwm = E.pitch_forward_pwm(self._params(), self.cfg)
            self._to(State.ARMING, f"authority switched on freshly; preflight passed; hop in {mode_name(t.mode)}")

    def _tick_arming(self, t: Telemetry, now: float) -> None:
        why = E.passive_reason(t, self.cfg, (self.flight_mode,), self.mode_switch_at_start)
        if why:
            self._to_passive(why)
            return
        stale = E.check_link_alive(t, self.cfg) or E.check_telemetry_fresh(
            t, self.cfg.preflight_telemetry_max_age_s, self.cfg.preflight_heartbeat_max_age_s)
        if stale:
            self._to_landing(f"aborted while arming: {stale}")
            return
        pupper = E.check_pupper_flight(self.pupper)
        if pupper:
            self._to_landing(f"aborted while arming: {pupper}")
            return
        self.link.send_throttle(self.cfg.throttle_min_pwm)
        if t.armed and self.cfg.arm_test_s > 0:
            self.arm_test_until = now + self.cfg.arm_test_s
            self._to(State.ARM_TEST, f"armed (props-off arm test): idling {self.cfg.arm_test_s:g} s at minimum throttle")
            self.link.send_throttle(self.cfg.throttle_min_pwm)
            return
        if t.armed:
            self.takeoff_gps = (t.gps_lat_deg, t.gps_lon_deg) if E.gps_healthy(t, self.cfg) else None
            if self.mission == "cross" and self.takeoff_gps is None:
                self._to_landing("cross: no healthy GPS at takeoff")
                return
            self._vertical.clear()
            self._motor_sat_since.clear()
            self._to(State.CLIMB, "armed" + (" (GPS healthy: drift check on)" if self.takeoff_gps else
                                             " (no healthy GPS: drift check off, the pilot holds position)"))
            self.link.send_throttle(self.cfg.climb_pwm)
            return
        arm_texts = sum(1 for x in t.status_texts if x.startswith(("Arm", "PreArm")))
        if self.arm_sent_at is None:
            # Arm only once ArduPilot shows our minimum throttle on ch3 (RC_CHANNELS reports the overridden value, A26):
            # SITL with link loss armed against the pilot's centred stick ("Throttle (RC3) is not neutral").
            thr = t.rc(self.cfg.throttle_channel)
            confirmed = thr is not None and thr <= self.cfg.throttle_min_pwm + 10
            if not confirmed and now - self.state_since > self.cfg.arm_timeout_s:
                self.link.release_overrides()
                self._fault(f"ArduPilot never showed the minimum-throttle override on ch{self.cfg.throttle_channel} "
                            f"(saw {thr}); not armed")
                return
            if now - self.state_since >= self.cfg.arm_settle_s and confirmed:
                self.link.arm()
                self.arm_sent_at = self._last_arm_cmd = now
                self._arm_texts_at_send = arm_texts
                self._event("arm command sent")
            return
        # A lost command (SITL, 10% link loss: FAULT "not armed within 3 s") is re-sent, still never forced; not after
        # ArduPilot has answered with a refusal, which a repeat wouldn't change.
        if (now - self._last_arm_cmd >= self.cfg.arm_retry_s and arm_texts == self._arm_texts_at_send
                and now - self.arm_sent_at < self.cfg.arm_timeout_s):
            self.link.arm()
            self._last_arm_cmd = now
            self._event("no answer to the arm command: sent it again")
        if now - self.arm_sent_at > self.cfg.arm_timeout_s:
            texts = [s for s in t.status_texts if "Arm" in s][-1:]
            self.link.disarm()
            self.link.release_overrides()
            self._fault(f"not armed within {self.cfg.arm_timeout_s:g} s" + (f" (ArduPilot: {texts[0]})" if texts else ""))

    def _flight_checks(self, t: Telemetry, allowed_modes: Sequence[int]) -> bool:
        """Common to CLIMB and HOLD. True if the state changed."""
        if t.armed is False:
            self.disarmed_at = self.clock()
            self.last_outcome = "the drone disarmed in flight (kill switch or crash?); supervisor stopped"
            self._to(State.LANDED, self.last_outcome)
            return True
        why = E.passive_reason(t, self.cfg, allowed_modes, self.mode_switch_at_start)
        if why:
            self._to_passive(why)
            return True
        self._track_vertical(t)
        reasons = E.inflight_reasons(t, self.cfg, target_m=self.height_m, takeoff_gps=self.takeoff_gps,
                                     pupper=self.pupper, loop_period_s=self.last_period, pack=self.pack(),
                                     vertical=list(self._vertical), motors_saturated_s=self._track_motors(t),
                                     motor_full_pwm=self.motor_full, cross=self._cross_line(),
                                     liftoff=(self.state == State.CLIMB
                                              and self.clock() - self.state_since < self.cfg.alt_consistency_liftoff_s))
        if self.mission == "cross":
            self.cross_progress = E.cross_progress(t, self.takeoff_gps, self.cross_heading_rad)
        if reasons:
            self._to_landing(reasons[0])
            return True
        return False

    def _tick_climb(self, t: Telemetry, now: float) -> None:
        if self._flight_checks(t, (self.flight_mode,)):
            return
        lead = min(self.cfg.hold_lead_max_m, max(0.0, t.climb_mps or 0.0) * self.cfg.hold_lead_s)
        if t.altitude is not None and t.altitude.value_m + lead >= self.height_m:
            if self.mission == "cross":
                self._to(State.CRUISE, f"reached {t.altitude.value_m:.2f} m (target {self.height_m:g} m): flying "
                                       f"{self.cross_distance_m:g} m forward")
                self.link.send_sticks(self.cfg.throttle_mid_pwm, self.cross_forward_pwm)
                return
            self.hold_started = now
            self.link.send_throttle(self.cfg.throttle_mid_pwm)
            self._to(State.HOLD, f"reached {t.altitude.value_m:.2f} m (target {self.height_m:g} m, "
                                 f"{lead:.2f} m lead for the override delay)")
            return
        if now - self.state_since > self.cfg.climb_timeout_s:
            self._to_landing(f"climb timeout: target {self.height_m:g} m not reached within "
                             f"{self.cfg.climb_timeout_s:g} s")
            return
        self.link.send_throttle(self.cfg.climb_pwm)

    def _tick_cruise(self, t: Telemetry, now: float) -> None:
        """Forward in LOITER on a small pitch-stick deflection until the far side (minus the braking lead), then
        release the stick: LOITER brakes and holds, HOLD settles, LANDING lands. Any check fails: LAND."""
        if self._flight_checks(t, (self.flight_mode,)):
            return
        along = None if self.cross_progress is None else self.cross_progress[0]
        if along is not None and along >= self.cross_distance_m - self.cfg.cross_brake_lead_m:
            self.hold_started = now
            self.link.send_sticks(self.cfg.throttle_mid_pwm, None)  # pitch released: LOITER brakes and holds
            self._to(State.HOLD, f"far side: {along:.1f} m along the line (target {self.cross_distance_m:g} m, "
                                 f"{self.cfg.cross_brake_lead_m:g} m braking lead); settling {self.hold_s:g} s")
            return
        if now - self.state_since > self.cfg.cross_timeout_s(self.cross_distance_m):
            self._to_landing(f"cross timeout: {self.cross_distance_m:g} m not flown within "
                             f"{self.cfg.cross_timeout_s(self.cross_distance_m):g} s (got {along if along is not None else 0:.1f} m)")
            return
        self.link.send_sticks(self.cfg.throttle_mid_pwm, self.cross_forward_pwm)

    def _tick_hold(self, t: Telemetry, now: float) -> None:
        if self._flight_checks(t, (self.flight_mode,)):
            return
        if now - (self.hold_started or now) >= self.hold_s:
            self._to_landing(f"hold of {self.hold_s:g} s done")
            return
        self.link.send_throttle(self.cfg.throttle_mid_pwm)

    def _tick_landing(self, t: Telemetry, now: float) -> None:
        if t.mode == MODE_LAND:
            self.land_confirmed = True
        allowed = (MODE_LAND,) if self.land_confirmed else (self.flight_mode, MODE_LAND)
        why = E.passive_reason(t, self.cfg, allowed, self.mode_switch_at_start)
        if why:
            self._to_passive(why)
            return
        if t.armed is False:
            self.disarmed_at = now
            self.last_outcome = f"landed and disarmed ({self.land_reason})"
            self._to(State.LANDED, self.last_outcome)
            return
        if now - self.state_since > self.cfg.land_timeout_s:
            self.link.release_overrides()
            self._fault(f"not disarmed within {self.cfg.land_timeout_s:g} s of LAND; throttle handed back to the pilot")
            return
        self.link.send_throttle(self.cfg.throttle_min_pwm)  # LAND disarms on touchdown with throttle at minimum
        if not self.land_confirmed and now - self._last_land_cmd >= self.cfg.land_mode_retry_s:
            self.link.set_mode(MODE_LAND)
            self._last_land_cmd = now
        on_ground = t.landed_state == LANDED_ON_GROUND and (t.landed_age or 0) <= 1.0
        self._check_stuck_on_ground(t, now, on_ground)
        if not on_ground:
            self._on_ground_since = None
        elif self._on_ground_since is None:
            self._on_ground_since = now
        if (on_ground and t.armed and now - self._on_ground_since >= self.cfg.backup_disarm_after_s
                and now - self._last_disarm_cmd >= self.cfg.disarm_retry_s):
            self.link.disarm()  # a backup: LAND should disarm by itself
            self._last_disarm_cmd = now
            self._event("on the ground: backup disarm sent")

    def _tick_arm_test(self, t: Telemetry, now: float) -> None:
        """Props off, on the ground: minimum throttle (the motors spin at idle), then disarm. Never climbs."""
        if t.armed is False:
            self.disarmed_at = now
            self.last_outcome = (f"arm test done: armed, motors idled {self.cfg.arm_test_s:g} s, disarmed"
                                 if now >= self.arm_test_until else "arm test: disarmed early (kill switch?)")
            self._to(State.LANDED, self.last_outcome)
            return
        why = E.passive_reason(t, self.cfg, (self.flight_mode,), self.mode_switch_at_start)
        if why:
            self._to_passive(why)
            return
        if E.check_link_alive(t, self.cfg):
            self.arm_test_until = min(self.arm_test_until, now)  # telemetry in doubt: disarm now
        self.link.send_throttle(self.cfg.throttle_min_pwm)
        if now >= self.arm_test_until and now - self._last_disarm_cmd >= self.cfg.disarm_retry_s:
            self.link.disarm()  # on the ground with throttle at minimum: ArduPilot accepts it
            self._last_disarm_cmd = now
        if now > self.arm_test_until + 5.0:
            self.link.release_overrides()
            self.pilot_action = "arm test: ArduPilot didn't disarm; pilot, KILL switch (or the arm knob) to stop the motors"
            self._fault(self.pilot_action)

    def _check_stuck_on_ground(self, t: Telemetry, now: float, ardupilot_landed: bool) -> None:
        """D-land-1: down by every measure we have, but ArduPilot's land detector hasn't fired (it then refuses
        our disarm). Only the pilot can stop it: say so once, loudly."""
        down = (not ardupilot_landed and t.armed and t.altitude is not None
                and t.altitude.value_m <= self.cfg.stuck_ground_alt_m
                and t.climb_mps is not None and abs(t.climb_mps) <= self.cfg.stuck_ground_climb_mps)
        if not down:
            self._down_since = None
            return
        if self._down_since is None:
            self._down_since = now
        if now - self._down_since >= self.cfg.stuck_ground_s and not self.pilot_action:
            self.pilot_action = (f"on the ground {self.cfg.stuck_ground_s:g} s but ArduPilot hasn't detected the landing "
                                 "(wind or a slope?) and refuses a disarm: pilot, KILL switch to stop the motors")
            self._event(self.pilot_action)
            log.warning(self.pilot_action)

    # ================================================================ helpers
    def _preflight(self, t: Telemetry) -> List[str]:
        worst = max((p for _, p in self._periods), default=None)
        return E.preflight_reasons(t, self.cfg, param_differences=self.param_differences,
                                   ground_altitudes=self._ground_window(t.now), pupper=self.pupper,
                                   worst_loop_period_s=worst, pack=self.pack(t.now),
                                   params=dict(getattr(self.link, "params", {})), arm_test=self.cfg.arm_test_s > 0)

    def _params(self) -> dict:
        return dict(getattr(self.link, "params", {}))

    def _cross_line(self) -> Optional[tuple]:
        """(start, heading, distance) for the in-flight line check during a cross, else None."""
        if self.mission != "cross":
            return None
        return (self.takeoff_gps, self.cross_heading_rad, self.cross_distance_m)

    def _track_pack(self, t: Telemetry, now: float) -> None:
        used = t.battery_used_mah
        if used is not None:
            if self._last_fc_used is not None and used < self._last_fc_used - 50.0:
                self.pack_baseline_mah, self.pack_armed_s = 0.0, 0.0  # the FC rebooted: its counter starts again
                self._event(f"the FC's mAh counter dropped ({self._last_fc_used:.0f} -> {used:.0f}): FC rebooted, "
                            "counting the pack from zero")
            self._last_fc_used = used
        if t.armed and self.last_period is not None:
            self.pack_armed_s += self.last_period
        v = None if t.battery_v is None else t.battery_v / self.cfg.battery_cells
        if v is not None and v < self.cfg.battery_sag_v_per_cell:
            if self._sag_since is None:
                self._sag_since = now
        else:
            self._sag_since = None

    def _pack_status(self, now: float) -> dict:
        p = self.pack(now)
        return {"used_mah": None if p.used_mah is None else round(p.used_mah),
                "land_mark_mah": round(self.cfg.battery_capacity_mah * self.cfg.battery_land_used_fraction),
                "capacity_mah": self.cfg.battery_capacity_mah,
                "armed_s": round(p.armed_s, 1), "max_armed_s": self.cfg.max_pack_armed_s}

    def _track_vertical(self, t: Telemetry) -> None:
        """Fresh (altitude, climb rate) pairs from CLIMB and HOLD only. A stale or missing reading empties the
        history (the freshness checks land on those), so a gap is never integrated across."""
        fresh = (t.altitude is not None and t.altitude.age_s <= self.cfg.flight_telemetry_max_age_s
                 and t.climb_mps is not None and (t.climb_age or 0.0) <= self.cfg.flight_telemetry_max_age_s)
        if not fresh:
            self._vertical.clear()
            return
        if self._vertical_source != t.altitude.source:
            self._vertical.clear()  # a different altitude source has its own offset: don't compare across it
            self._vertical_source = t.altitude.source
        if self._vertical and t.now <= self._vertical[-1][0]:
            return
        self._vertical.append((t.now, t.altitude.value_m, t.climb_mps))
        while self._vertical and self._vertical[0][0] < t.now - 2.0 * self.cfg.alt_consistency_window_s:
            self._vertical.popleft()

    def _track_motors(self, t: Telemetry) -> List[float]:
        """Seconds each motor has been at full output, counted only over fresh SERVO_OUTPUT_RAW (no stream: [])."""
        if not t.motor_pwm or t.motor_age is None or t.motor_age > self.cfg.flight_telemetry_max_age_s:
            self._motor_sat_since.clear()
            return []
        out = []
        self.motor_full = E.motor_full_pwm(dict(getattr(self.link, "params", {})), self.cfg)
        for i, pwm in enumerate(t.motor_pwm):
            if pwm >= self.motor_full:
                since = self._motor_sat_since.setdefault(i, t.now)
                out.append(t.now - since)
            else:
                self._motor_sat_since.pop(i, None)
                out.append(0.0)
        return out

    def _track_ground(self, t: Telemetry, now: float) -> None:
        if t.altitude is not None and t.altitude.age_s <= 1.0 and not t.armed:
            self._ground_alts.append((now, t.altitude.value_m))
        while self._ground_alts and self._ground_alts[0][0] < now - self.cfg.baro_steady_window_s:
            self._ground_alts.popleft()

    def _maybe_rezero(self, t: Telemetry, now: float) -> None:
        """D-baro-4: re-zero a wandering barometer while READY, disarmed, on the ground and steady."""
        cfg = self.cfg
        if not cfg.auto_rezero or t.armed is not False or t.altitude is None or t.altitude.age_s > 1.0:
            return
        if abs(t.altitude.value_m) <= cfg.auto_rezero_above_m:
            return
        if t.landed_state not in (None, LANDED_ON_GROUND) or not hasattr(self.link, "rezero_baro"):
            return
        if self._last_rezero is not None and now - self._last_rezero < cfg.auto_rezero_every_s:
            return
        window = self._ground_window(now)
        if len(window) < 2 or max(window) - min(window) > cfg.baro_steady_max_spread_m:
            return  # moving, or not enough history: not now
        self._last_rezero = now
        self.link.rezero_baro()
        self._ground_alts.clear()  # the steady check starts again from the new zero
        self._event(f"barometer re-zeroed on the ground (it read {t.altitude.value_m:+.2f} m)")

    def _ground_window(self, now: float) -> List[float]:
        """Altitudes over the steady window, or [] if the history doesn't cover it yet."""
        if not self._ground_alts or self._ground_alts[0][0] > now - 0.9 * self.cfg.baro_steady_window_s:
            return []
        return [a for _, a in self._ground_alts]

    PARAM_RETRY_S, PARAM_RETRIES = 2.0, 10

    def _update_params(self) -> None:
        if self.param_check is not None:
            params = getattr(self.link, "params", {})
            self.param_differences = self.param_check(dict(params))
            self._retry_param_reads(params)

    def _retry_param_reads(self, params) -> None:
        """Re-ask for safety params that never arrived (a lost reply would block every hop). Reads only.

        Names this firmware doesn't have (the other half of an old/4.7 rename pair) never
        arrive, so retries stop after PARAM_RETRIES rounds.
        """
        if not self.param_names or not hasattr(self.link, "request_params"):
            return
        now = self.clock()
        if self._param_retries >= self.PARAM_RETRIES or now - self._param_last_ask < self.PARAM_RETRY_S:
            return
        missing = [n for n in self.param_names if n not in params]
        if missing:
            self._param_retries += 1
            self._param_last_ask = now
            self.link.request_params(missing)

    def _lost(self, t: Telemetry) -> bool:
        if t.heartbeat_age is None or t.heartbeat_age > DISCONNECT_AFTER_S:
            self._to(State.DISCONNECTED, "no heartbeat from the flight controller")
            return True
        return False

    def _not_ready_reason(self) -> str:
        s = self.state
        if s == State.LANDED and self.disarmed_at is not None:
            left = max(0.0, self.cfg.cooldown_s - (self.clock() - self.disarmed_at))
            return f"cooling down after the last flight ({left:.0f} s of {self.cfg.cooldown_s:g} s left)"
        return {
            State.DISCONNECTED: "no link to the flight controller",
            State.CONNECTED: "connected but not ready yet",
            State.WAIT_AUTHORITY: "a hop is already waiting for the safety pilot",
            State.ARMING: "a hop is already arming", State.CLIMB: "already flying", State.HOLD: "already flying",
            State.CRUISE: "already flying (crossing)",
            State.LANDING: "landing", State.PASSIVE: f"the safety pilot has control ({self.passive_reason})",
            State.FAULT: f"FAULT: {self.fault_reason}; a person must reset it on the ground",
        }.get(s, s.value)

    def _to(self, state: State, why: str) -> None:
        if state != self.state:
            self._event(f"{self.state.value} -> {state.value}: {why}", state)
            log.info("%s -> %s: %s", self.state.value, state.value, why)
            self.state = state
            self.state_since = self.clock()

    def _event(self, text: str, state: Optional[State] = None) -> None:
        self.events.append((self.clock(), (state or self.state).value, text))

    def _to_landing(self, why: str) -> None:
        self.land_reason = why
        self.land_confirmed = False
        self._last_land_cmd = -1e9
        self._last_disarm_cmd = -1e9
        self._on_ground_since: Optional[float] = None
        self._down_since: Optional[float] = None
        self.pilot_action = ""
        self._to(State.LANDING, why)
        self.link.set_mode(MODE_LAND)
        self._last_land_cmd = self.clock()
        self.link.send_throttle(self.cfg.throttle_min_pwm)

    def _to_passive(self, why: str) -> None:
        """Pilot-takeover latch: one release, then nothing more this flight."""
        was_sending = self.state in SENDING_STATES
        self.passive_reason = why
        self.last_outcome = f"pilot took over: {why}"
        self._to(State.PASSIVE, why)
        if was_sending:
            self.link.release_overrides()

    def _fault(self, why: str) -> None:
        self.fault_reason = why
        self.last_outcome = f"FAULT: {why}"
        self._to(State.FAULT, why)
