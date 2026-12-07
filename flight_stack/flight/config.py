"""Every limit, timing and threshold the flight stack uses, in one place.

Source: context/DESIGN.md §5 (the supervised hop) and §6 (checks). Every value
below is a PROPOSAL for the student to confirm (and then tune in ArduPilot SITL
and on the bench). Nothing here has been measured on the real drone yet.

Units are SI inside (m, s, m/s, V, mAh); RC values are PWM microseconds; angles
are degrees only where the name says `_deg`.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Tuple

# ArduCopter flight mode numbers (HEARTBEAT.custom_mode). Verified against the
# ArduPilot docs, see ASSUMPTIONS.md.
MODE_STABILIZE = 0
MODE_ALT_HOLD = 2
MODE_LOITER = 5
MODE_LAND = 9
MODE_NAMES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
              9: "LAND", 16: "POSHOLD", 17: "BRAKE"}


def mode_name(mode: int | None) -> str:
    """A flight mode number in words ("ALT_HOLD"), or "unknown"."""
    if mode is None:
        return "unknown"
    return MODE_NAMES.get(mode, f"mode {mode}")


@dataclass(frozen=True)
class FlightConfig:
    """All limits for one supervised hop. Frozen: change it with `replace()`.

    Every field is a proposal for the student to confirm (see each comment).
    """

    # ------------------------------------------------------------- MAVLink identity
    gcs_system_id: int = 255  # PROPOSAL: must equal the GCS sysid ArduPilot watches (SYSID_MYGCS / MAV_GCS_SYSID)
    gcs_component_id: int = 190  # PROPOSAL: MAV_COMP_ID_MISSIONPLANNER, a normal GCS component id
    target_system: int = 1  # PROPOSAL: the flight controller's SYSID_THISMAV (default 1)
    target_component: int = 1  # PROPOSAL: MAV_COMP_ID_AUTOPILOT1
    heartbeat_hz: float = 2.0  # PROPOSAL: GCS heartbeat rate; well inside FS_GCS_TIMEOUT
    expected_vehicle_type: int = 2  # PROPOSAL: MAV_TYPE_QUADROTOR
    expected_autopilot: int = 3  # PROPOSAL: MAV_AUTOPILOT_ARDUPILOTMEGA
    expected_firmware_prefix: Tuple[int, int] = (4, 7)  # PROPOSAL: the board runs ArduCopter 4.7.3 (inventory, lab 1); golden params get made on it

    # ------------------------------------------------------------- RC channels (1-based)
    throttle_channel: int = 3  # PROPOSAL: ArduPilot default RCMAP_THROTTLE
    yaw_channel: int = 4  # PROPOSAL: ArduPilot default RCMAP_YAW (only used if allow_yaw_override)
    allow_yaw_override: bool = False  # PROPOSAL: off; yaw (turn_in_air) is a later, separate decision
    pitch_channel: int = 2  # PROPOSAL: ArduPilot default RCMAP_PITCH; overridden only in a cross's CRUISE (D-cross-1)
    mode_channel: int = 6  # PROPOSAL: FLTMODE_CH 6 (read-only for the supervisor)
    kill_channel: int = 7  # PROPOSAL: RC7_OPTION = 31 Motor Emergency Stop (read-only)
    authority_channel: int = 8  # PROPOSAL: RC8_OPTION = 46 RC Override Enable (read-only)
    rc_min_channels: int = 7  # PROPOSAL: 4 sticks + mode + kill + authority
    switch_high_pwm: int = 1800  # PROPOSAL: ArduPilot treats an aux switch above 1800 as high
    switch_low_pwm: int = 1200  # PROPOSAL: ... and below 1200 as low
    kill_run_is_low: bool = True  # PROPOSAL: kill switch low = RUN (Motor Emergency Stop high = stop)

    # ------------------------------------------------------------- throttle (AltHold climb rate)
    throttle_min_pwm: int = 1000  # PROPOSAL: match RC3_MIN after calibration
    throttle_mid_pwm: int = 1500  # PROPOSAL: stick centre
    throttle_max_pwm: int = 2000  # PROPOSAL: match RC3_MAX after calibration
    thr_dz_pwm: int = 100  # PROPOSAL: ArduCopter THR_DZ default 100 (each side of centre)
    climb_step_pwm: int = 160  # PROPOSAL: centre + 160 = 60 PWM past the deadzone, about 0.3 m/s at PILOT_SPEED_UP 250 cm/s
    expected_rc_override_time_s: float = 1.0  # PROPOSAL: RC_OVERRIDE_TIME set to 1 s (default 3 s)
    expected_fs_gcs_timeout_s: float = 2.0  # PROPOSAL: FS_GCS_TIMEOUT set to 2 s (default 5 s)
    # Radio-loss detection while overriding (D-radio-1, A25). ArduPilot counts every override message as fresh
    # radio input (RC_Channels::read_input), so 20 Hz overrides hide a dead receiver from RC_FS_TIMEOUT. Leaving
    # gaps longer than RC_FS_TIMEOUT between override messages lets ArduPilot's own radio failsafe fire.
    expected_rc_fs_timeout_s: float = 0.2  # PROPOSAL: RC_FS_TIMEOUT set to 0.2 s (default 1 s, minimum 0.1 s)
    override_min_gap_s: float = 0.35  # PROPOSAL: at least 0.35 s between override messages (RC_FS_TIMEOUT + 0.15 s for jitter)

    # ------------------------------------------------------------- the hop (§5)
    allowed_heights_m: Tuple[float, ...] = (0.5, 1.0)  # PROPOSAL: 0.5 m first; 1.0 m added 2026-12-01 after the first outdoor hop (student's call, D-height-1)
    # Props-off ARM TEST (2026-11-30, the user's 'say fly, the motors arm'): > 0 = a hop request only arms, holds
    # minimum throttle (the motors spin at idle) for this many seconds and disarms; it never climbs. 0 = real hops.
    arm_test_s: float = 0.0  # PROPOSAL: set only by flight.service --props-off-arm-test
    max_hold_s: float = 5.0  # PROPOSAL: hold at most 5 s (§7)
    min_hold_s: float = 0.0  # PROPOSAL: a zero hold is allowed (climb then land)
    wait_authority_s: float = 20.0  # PROPOSAL: authority off->on within 20 s of the request (§5)
    arm_settle_s: float = 0.5  # PROPOSAL: send minimum throttle this long before the arm command
    arm_retry_s: float = 1.0  # PROPOSAL: re-send a plain arm request after 1 s without an answer (a lost message)
    arm_timeout_s: float = 3.0  # PROPOSAL: armed within 3 s, else disarm and FAULT (§5)
    hold_lead_s: float = 0.35  # PROPOSAL: switch to hold when altitude + climb rate x 0.35 s reaches the target: the
    # centre-throttle override can reach the FC up to override_min_gap_s late (D-radio-1), so lead by that much
    hold_lead_max_m: float = 0.15  # PROPOSAL: never lead by more than 0.15 m (~0.37 m/s x 0.35 s); a liftoff spike of
    # 1 m/s once gave a 0.35 m lead and a hold at 0.27 m (SITL)
    climb_timeout_s: float = 10.0  # PROPOSAL: reach the target within 10 s, else LAND (§5)
    land_timeout_s: float = 40.0  # PROPOSAL: from LAND to disarmed; 0.5 m at 0.35 m/s is ~2 s, so 40 s means something is wrong
    land_mode_retry_s: float = 0.5  # PROPOSAL: resend "set mode LAND" this often until ArduPilot reports LAND
    backup_disarm_after_s: float = 2.0  # PROPOSAL: give LAND's own disarm 2 s on the ground before the backup disarm
    # D-land-1 (SITL, 4 m/s wind with GPS): LAND leaned into the wind on the ground, its land detector never fired
    # and ArduPilot refuses a GCS disarm until it does. Tell the pilot to kill when it is plainly down.
    # D-motor-1 (SITL): one motor at 60% thrust pinned its output at MOT_SPIN_MAX (1949 us) and ArduPilot said nothing.
    motor_count: int = 4  # fixed: a quad (SERVO_OUTPUT_RAW servo1..4)
    motor_saturation_pwm: int = 1940  # PROPOSAL: at or above this a motor has no thrust left (spin max 0.95 = 1950 us)
    motor_saturation_margin_pwm: int = 60  # PROPOSAL (SITL: a 60% motor on MOT_SPIN_MAX 0.9 hovered at 1833-1873 us, never 0.5 s above 1870): 'full' = the board's own top output (MOT_PWM_MIN + MOT_SPIN_MAX x range) minus this
    motor_saturation_s: float = 0.5  # PROPOSAL: ... for 0.5 s in CLIMB or HOLD -> LAND (weak motor, damaged prop, too heavy)
    stuck_ground_alt_m: float = 0.15  # PROPOSAL: in LAND, at or below 0.15 m ...
    stuck_ground_climb_mps: float = 0.15  # PROPOSAL: ... and |climb| under 0.15 m/s ...
    stuck_ground_s: float = 4.0  # PROPOSAL: ... for 4 s while ArduPilot still says flying: ask the pilot for the kill switch
    disarm_retry_s: float = 1.0  # PROPOSAL: resend the backup disarm this often after touchdown
    cooldown_s: float = 120.0  # PROPOSAL: motors and battery cool for 2 min between hops (§5)
    loop_hz: float = 20.0  # PROPOSAL: supervisor loop rate (§4 says 20-50 Hz)

    # ------------------------------------------------------------- preflight (§6)
    preflight_heartbeat_max_age_s: float = 1.5  # PROPOSAL: heartbeat younger than 1.5 s: ArduPilot's default is 1 Hz (A28, D-link-1)
    preflight_telemetry_max_age_s: float = 1.0  # PROPOSAL: attitude/altitude/battery/EKF/RC younger than 1 s
    battery_cells: int = 6  # fixed: 6S (22.2 V nominal), confirmed by the student (5200 mAh 100C pack)
    # Team decision 2026-11-30: arm from 23.5 V resting (3.92 V/cell, ~65% charged), the board's BATT_ARM_VOLT. Was 4.0.
    # Caution: the mAh land mark assumes a near-full pack at boot; the voltage sag and floor rules still land a low pack.
    battery_rest_min_v_per_cell: float = 23.5 / 6  # PROPOSAL, team decision D-bat-10: 23.5 V for 6S at rest to arm
    baro_steady_window_s: float = 2.0  # PROPOSAL: on the ground, look at the last 2 s of altitude...
    baro_steady_max_spread_m: float = 0.3  # PROPOSAL: ... it must stay within 0.3 m peak to peak
    # D-baro-4 (2026-12-01): outdoors the barometer zero wandered 0.6-2 m in minutes (sun, warm-up). While READY,
    # disarmed, on the ground and steady, the supervisor re-zeroes it (MAV_CMD_PREFLIGHT_CALIBRATION, ground pressure)
    # when it reads more than auto_rezero_above_m, at most every auto_rezero_every_s. ArduPilot refuses it armed.
    auto_rezero: bool = True  # PROPOSAL
    auto_rezero_above_m: float = 0.2  # PROPOSAL
    auto_rezero_every_s: float = 10.0  # PROPOSAL
    ground_max_abs_alt_m: float = 0.5  # PROPOSAL: on the ground the relative altitude reads within 0.5 m of zero
    pupper_report_max_age_s: float = 2.0  # PROPOSAL: Pupper's readiness report must be this fresh to arm
    require_pupper_report: bool = True  # PROPOSAL: no hop without a fresh "Pupper ready" report

    # ------------------------------------------------------------- in flight (§6)
    flight_telemetry_max_age_s: float = 0.3  # PROPOSAL: LAND if telemetry is older than 0.3 s (§6)
    # Link liveness (D-link-1, A28): judged from a fast stream, not the heartbeat.
    link_alive_max_age_s: float = 0.3  # PROPOSAL: ATTITUDE (asked for at 20 Hz, needs >= 10 Hz) older than 0.3 s = link dead -> LAND
    flight_heartbeat_max_age_s: float = 2.5  # PROPOSAL: heartbeat (mode, armed) limit in flight: survives 1 Hz with a lost one
    heartbeat_request_hz: float = 4.0  # PROPOSAL: still ask for 4 Hz (faster mode/armed news if ArduPilot honours it; nothing relies on it)
    watch_mode_switch: bool = True  # PROPOSAL: the pilot moving the mode switch (RC_CHANNELS, 10 Hz) = PASSIVE at once
    altitude_margin_m: float = 0.5  # PROPOSAL: LAND above target + 0.5 m (§6)
    test_ceiling_m: float = 1.5  # PROPOSAL: absolute test ceiling; the tether caps the height here too
    max_tilt_deg: float = 30.0  # PROPOSAL: LAND above 30 degrees of tilt (§6); ANGLE_MAX should be 15-20
    max_climb_rate_mps: float = 1.0  # PROPOSAL: "much faster than commanded": the step asks for ~0.3 m/s
    max_descent_rate_mps: float = 2.0  # PROPOSAL: falling faster than this outside LAND is implausible -> LAND
    min_plausible_alt_m: float = -0.5  # PROPOSAL: a relative altitude below -0.5 m in flight is implausible
    alt_source_disagree_m: float = 1.0  # PROPOSAL: two altitude sources more than 1 m apart -> implausible
    # D-baro-1 (SITL): a frozen barometer kept the altitude estimate at 0 while the drone climbed past 7 m, and
    # ArduPilot still called it healthy. The vertical speed kept telling the truth, so compare the two.
    alt_consistency_window_s: float = 1.0  # PROPOSAL: over the last 1 s in CLIMB or HOLD ...
    alt_consistency_max_m: float = 0.4  # PROPOSAL: ... may differ by 0.4 m (0.25 until D-baro-3: hover noise under Pupper)
    # D-baro-2 (first outdoor hops, 2026-12-01): at liftoff the props' downwash raises the pressure at the barometer
    # (ground effect), so it reads low while the climb rate is right: the 0.25 m check landed a real climb at +0.34
    # vs +0.06 m. For the first 2 s of CLIMB the two may differ by 0.6 m; a barometer frozen at liftoff still lands.
    alt_consistency_liftoff_s: float = 2.0  # PROPOSAL
    alt_consistency_liftoff_max_m: float = 0.6  # PROPOSAL
    # Battery (DECISIONS D-bat-6..9): 5200 mAh 100C 6S. ~45 A hover is ~9C, so sag is small (~0.2 V/cell);
    # landing is driven by mAh used, with sustained-sag and floor voltage checks behind it.
    battery_capacity_mah: float = 5200.0  # fixed: 5200 mAh, confirmed by the student
    battery_land_used_fraction: float = 0.70  # PROPOSAL: primary rule: LAND once 70% (3640 mAh) is used
    battery_hop_reserve_mah: float = 200.0  # PROPOSAL: a hop needs ~15 s at ~45 A (~190 mAh); refuse unless it fits under the land mark
    battery_sag_v_per_cell: float = 3.5  # PROPOSAL: LAND if the loaded voltage stays under 3.5 V/cell (≈3.7 resting, ~10-15% left) ...
    battery_sag_hold_s: float = 1.0  # PROPOSAL: ... for more than 1 s (a climb's short dip doesn't count)
    battery_floor_v_per_cell: float = 3.3  # PROPOSAL: hard floor: LAND at once on any reading at or under 3.3 V/cell
    # mAh and armed time count per pack from new_pack() (a person, on a fresh pack) or from an FC reboot
    # (its counter drops). The FC may stay powered over USB across a swap (ASSUMPTIONS A29).
    max_pack_armed_s: float = 180.0  # PROPOSAL: early tests: at most 180 s armed per pack (~5 min of hover available)
    pack_min_left_s: float = 30.0  # PROPOSAL: refuse a hop with less than 30 s of that pack time left
    max_loop_period_s: float = 0.15  # PROPOSAL: a supervisor loop gap over 0.15 s (3 periods) is an overrun -> LAND
    rc_link_max_age_s: float = 0.5  # PROPOSAL: RC_CHANNELS older than 0.5 s means the radio link is in doubt

    # ------------------------------------------------------------- GPS (only an extra check, §11)
    gps_min_fix_type: int = 3  # PROPOSAL: 3 = 3D fix (GPS_FIX_TYPE_3D_FIX)
    gps_min_satellites: int = 8  # PROPOSAL: at least 8 satellites to call the GPS healthy
    gps_max_hdop: float = 2.0  # PROPOSAL: HDOP 2.0 or better (GPS_RAW_INT.eph / 100)
    gps_drift_radius_m: float = 3.0  # PROPOSAL: LAND if a healthy GPS shows >3 m from the takeoff point
    gps_max_age_s: float = 1.0  # PROPOSAL: GPS older than 1 s doesn't count as healthy
    # D-mode-1: the pilot's hop mode. Both hold height on the throttle stick the same way (centre = hold, above
    # the deadzone = climb), so the supervisor's throttle override means the same in each. LOITER also holds
    # position on GPS (the team's outdoor flights); it is only accepted with a healthy GPS at authority-on.
    flight_modes: Tuple[int, ...] = (MODE_ALT_HOLD, MODE_LOITER)  # PROPOSAL (D-mode-1)

    # ------------------------------------------------------------- the cross (D-cross-1): fly forward over an obstacle
    # Same human gates as a hop (authority switch, kill switch, mode-switch takeover, ArduPilot's failsafes). The pilot
    # selects LOITER; the supervisor overrides throttle as in a hop, plus a small forward pitch-stick deflection in
    # CRUISE only. LOITER turns pitch-stick deflection into a forward speed and holds position on GPS when it is
    # centred, so releasing the stick stops it. The distance flown is measured on GPS along the heading at authority-on.
    cross_enabled: bool = False  # PROPOSAL: opt-in (flight.service --cross); False keeps the pitch channel out of the override whitelist
    cross_heights_m: Tuple[float, ...] = (1.0,)  # PROPOSAL: cruise height; the Gates fountain's rock bed is ~0.2 m
    cross_min_distance_m: float = 2.0  # PROPOSAL
    cross_max_distance_m: float = 12.0  # PROPOSAL: the Gates roundabout island is ~8-10 m curb to curb (estimate)
    cross_pitch_step_pwm: int = 100  # PROPOSAL: trim +/- 100 us; LOITER with RC2_DZ 20, LOIT_SPEED_MS 3 -> ~0.5 m/s
    cross_expected_speed_mps: float = 0.5  # PROPOSAL: for the cruise timeout only
    cross_brake_lead_m: float = 0.6  # PROPOSAL: release the stick this far before the distance (LOITER brakes ~0.5 m)
    cross_settle_s: float = 2.0  # PROPOSAL: hold at the far side this long after braking, then LAND
    cross_track_max_m: float = 2.0  # PROPOSAL: LAND if more than 2 m off the line (compass/heading error, wind)
    cross_overshoot_m: float = 2.0  # PROPOSAL: LAND if more than 2 m past the distance, or 2 m behind the start
    cross_fence_clearance_m: float = 0.3  # PROPOSAL: FENCE_ALT_MAX - FENCE_MARGIN must clear the height by this much

    # ------------------------------------------------------------- service
    service_host: str = "127.0.0.1"  # fixed: localhost only, never change
    service_port: int = 0  # PROPOSAL: 0 picks a free port; the port is written next to the token

    def with_(self, **changes) -> "FlightConfig":
        """A copy with some fields changed (tests and the demo use this)."""
        return replace(self, **changes)

    @property
    def override_channels_allowed(self) -> Tuple[int, ...]:
        """The only RC channels the link may ever override."""
        chans = (self.throttle_channel,)
        if self.allow_yaw_override:
            chans += (self.yaw_channel,)
        if self.cross_enabled:
            chans += (self.pitch_channel,)  # sent only in a cross's CRUISE (supervisor); 0 = released otherwise
        return chans

    def cross_timeout_s(self, distance_m: float) -> float:
        """CRUISE must reach the far side within twice the expected time plus 5 s, else LAND."""
        return 2.0 * distance_m / self.cross_expected_speed_mps + 5.0

    @property
    def climb_pwm(self) -> int:
        return self.throttle_mid_pwm + self.climb_step_pwm

    def validate(self) -> None:
        """Refuse a config that would make the hop unsafe or meaningless."""
        problems = []
        if not (self.arm_test_s == 0.0 or 2.0 <= self.arm_test_s <= 10.0):
            problems.append("arm_test_s must be 0 (real hops) or 2 to 10 s")
        if not self.flight_modes or not set(self.flight_modes) <= {MODE_ALT_HOLD, MODE_LOITER}:
            problems.append("flight_modes must be ALT_HOLD and/or LOITER: other modes don't hold height on the throttle stick")
        if self.service_host not in ("127.0.0.1", "localhost", "::1"):
            problems.append(f"service_host must be localhost, not {self.service_host!r}")
        if self.throttle_channel in (self.mode_channel, self.kill_channel, self.authority_channel):
            problems.append("the throttle channel can't be the mode, kill or authority channel")
        if self.pitch_channel in (self.throttle_channel, self.mode_channel, self.kill_channel, self.authority_channel):
            problems.append("the pitch channel can't be the throttle, mode, kill or authority channel")
        if not 40 <= self.cross_pitch_step_pwm <= 200:
            problems.append("cross_pitch_step_pwm must be 40 to 200 us (a slow, bounded forward speed)")
        if not (0 < self.cross_min_distance_m <= self.cross_max_distance_m <= 20.0):
            problems.append("cross distances must satisfy 0 < min <= max <= 20 m")
        if any(h + self.altitude_margin_m > self.test_ceiling_m + 1e-9 for h in self.cross_heights_m):
            problems.append(f"every cross height + {self.altitude_margin_m} m margin must be at or under the "
                            f"test ceiling {self.test_ceiling_m} m")
        if not (0.0 < self.cross_brake_lead_m < self.cross_min_distance_m and 0.5 <= self.cross_track_max_m <= 3.0
                and 0.5 <= self.cross_overshoot_m <= 3.0 and 0.0 <= self.cross_settle_s <= 5.0):
            problems.append("cross limits out of range (brake lead < min distance, track and overshoot 0.5-3 m, settle 0-5 s)")
        if self.climb_step_pwm <= self.thr_dz_pwm:
            problems.append(f"climb_step_pwm {self.climb_step_pwm} must be above thr_dz_pwm {self.thr_dz_pwm} or it won't climb")
        if self.climb_pwm >= self.throttle_max_pwm:
            problems.append("climb throttle must stay below full throttle")
        if any(h + self.altitude_margin_m > self.test_ceiling_m + 1e-9 for h in self.allowed_heights_m):
            problems.append(f"every allowed height + {self.altitude_margin_m} m margin must be at or under the "
                            f"test ceiling {self.test_ceiling_m} m")
        if not (self.battery_floor_v_per_cell < self.battery_sag_v_per_cell < self.battery_rest_min_v_per_cell):
            problems.append("battery thresholds must be ordered: floor < sag < arm (rest)")
        if not (0 < self.battery_land_used_fraction <= 0.8):
            problems.append("battery_land_used_fraction must be in (0, 0.8]: landing on an emptier pack has no margin")
        if self.battery_capacity_mah * self.battery_land_used_fraction <= self.battery_hop_reserve_mah:
            problems.append("the battery land mark leaves no room for even one hop")
        if not (0 < self.link_alive_max_age_s <= 0.5):
            problems.append("link_alive_max_age_s must be in (0, 0.5] s")
        if not (1.0 < self.flight_heartbeat_max_age_s <= 3.0):
            problems.append("flight_heartbeat_max_age_s must be over 1 s (ArduPilot's default 1 Hz) and at most 3 s")
        if self.override_min_gap_s < self.expected_rc_fs_timeout_s + 0.1:
            problems.append(f"override_min_gap_s {self.override_min_gap_s:g} s must be at least RC_FS_TIMEOUT "
                            f"({self.expected_rc_fs_timeout_s:g} s) + 0.1 s, or overrides hide a lost radio")
        if 2 * (self.override_min_gap_s + 1.0 / self.loop_hz) > self.expected_rc_override_time_s:
            problems.append(f"two override gaps ({self.override_min_gap_s:g} s + one loop each) must fit in "
                            f"RC_OVERRIDE_TIME ({self.expected_rc_override_time_s:g} s), so one lost message "
                            "doesn't hand throttle back to the stick")
        if not (0.0 <= self.hold_lead_max_m <= 0.25):
            problems.append("hold_lead_max_m must be 0 to 0.25 m, or a hop can hold well below its target")
        if not (0.0 <= self.hold_lead_s <= self.override_min_gap_s + 0.1):
            problems.append(f"hold_lead_s must be between 0 and the override gap + 0.1 s: a longer lead holds below the target")
        if not (0.0 <= self.alt_consistency_liftoff_s <= 3.0
                and self.alt_consistency_max_m <= self.alt_consistency_liftoff_max_m <= 0.8):
            problems.append("alt_consistency_liftoff: 0-3 s, and a tolerance between the normal one and 0.8 m")
        if not (0.0 < self.alt_consistency_max_m <= 0.5 and 0.5 <= self.alt_consistency_window_s <= 2.0):
            problems.append("the altitude-vs-climb check needs a limit in (0, 0.5] m over a 0.5 to 2 s window, or a stuck "
                            "barometer climbs too far before it trips (D-baro-1)")
        if not 5 <= self.motor_saturation_margin_pwm <= 100:
            problems.append("motor_saturation_margin_pwm must be 5 to 100 us")
        if not (1800 <= self.motor_saturation_pwm <= 2000 and 0.1 <= self.motor_saturation_s <= 2.0):
            problems.append("motor saturation needs 1800-2000 us and 0.1-2 s (D-motor-1)")
        if self.max_tilt_deg > 45:
            problems.append("max_tilt_deg over 45 is not a safety limit")
        if problems:
            raise ValueError("; ".join(problems))


DEFAULT = FlightConfig()
DEFAULT.validate()
