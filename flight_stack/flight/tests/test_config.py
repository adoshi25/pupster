"""Config sanity: the defaults validate, and unsafe edits are refused."""

import pytest

from flight.config import DEFAULT, MODE_ALT_HOLD, MODE_LAND, MODE_LOITER, MODE_STABILIZE, FlightConfig, mode_name


def test_defaults_validate():
    DEFAULT.validate()
    assert DEFAULT.override_channels_allowed == (3,)


def test_yaw_only_when_flag_set():
    assert DEFAULT.with_(allow_yaw_override=True).override_channels_allowed == (3, 4)


@pytest.mark.parametrize("changes, words", [
    ({"service_host": "0.0.0.0"}, "localhost"),
    ({"climb_step_pwm": 80}, "thr_dz_pwm"),
    ({"allowed_heights_m": (0.5, 1.2)}, "ceiling"),
    ({"throttle_channel": 7}, "throttle channel"),
    ({"override_min_gap_s": 0.25}, "hide a lost radio"),  # D-radio-1: gaps must outlast RC_FS_TIMEOUT
    ({"override_min_gap_s": 0.5}, "RC_OVERRIDE_TIME"),  # one lost override must not hand throttle back
    ({"hold_lead_s": 1.0}, "hold_lead_s"),
    ({"alt_consistency_max_m": 1.0}, "stuck"),  # D-baro-1: too loose a limit lets a frozen baro climb away
    ({"motor_saturation_s": 5.0}, "D-motor-1"),
])
def test_unsafe_configs_refused(changes, words):
    with pytest.raises(ValueError, match=words):
        FlightConfig(**changes).validate()


def test_every_field_is_marked_a_proposal():
    """Each field in config.py carries a comment (PROPOSAL, or 'fixed')."""
    import dataclasses
    import inspect
    import flight.config as c
    src = inspect.getsource(c.FlightConfig)
    for f in dataclasses.fields(FlightConfig):
        line = next(l for l in src.splitlines() if l.strip().startswith(f.name + ":"))
        assert "PROPOSAL" in line or "fixed" in line, f.name


def test_mode_names():
    assert mode_name(2) == "ALT_HOLD" and mode_name(9) == "LAND" and mode_name(None) == "unknown"


def test_flight_modes_only_height_holding_modes():
    """D-mode-1: the throttle override means 'climb/hold' only in ALT_HOLD and LOITER."""
    assert DEFAULT.flight_modes == (MODE_ALT_HOLD, MODE_LOITER)
    DEFAULT.with_(flight_modes=(MODE_ALT_HOLD,)).validate()
    for bad in ((), (MODE_STABILIZE,), (MODE_ALT_HOLD, MODE_LAND)):
        with pytest.raises(ValueError, match="flight_modes"):
            DEFAULT.with_(flight_modes=bad).validate()
