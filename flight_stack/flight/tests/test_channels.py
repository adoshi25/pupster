"""The switch layout: one place to change it (flight.params.channels), and everything follows config.py."""

from pathlib import Path

import pytest

from flight import scenarios as S
from flight.config import DEFAULT, MODE_LAND
from flight.fake_vehicle import layout_params
from flight.params import channels as C
from flight.params.check import parse_param_file
from flight.params.propose import proposals
from flight.params.safety import load_safety_list
from flight.supervisor import State

ROOT = Path(__file__).resolve().parents[2]
REMAP = DEFAULT.with_(mode_channel=6, kill_channel=8, authority_channel=7)


def test_safety_list_and_config_agree():
    """safety_params.yaml's RC lines and config.py's channels describe the same layout."""
    want = {p.name: p.value for p in load_safety_list()}
    assert want["FLTMODE_CH"] == DEFAULT.mode_channel
    assert want[f"RC{DEFAULT.kill_channel}_OPTION"] in C.KILL
    assert want[f"RC{DEFAULT.authority_channel}_OPTION"] == C.AUTHORITY
    assert want[f"RC{DEFAULT.mode_channel}_OPTION"] == 0  # or ArduPilot refuses to arm


def test_lab1_board_problems_are_found_and_the_proposal_fixes_them():
    live = parse_param_file(ROOT / "params" / "live_lab1.parm")
    now = " | ".join(C.layout_problems(live))
    assert "RC5_OPTION 153 (Arm/Disarm)" in now and f"kill_channel {DEFAULT.kill_channel}" in now
    changes, _ = proposals(live, load_safety_list())
    # what's left is the advisory about the ch5 arm/disarm switch, which the team keeps (2026-11-30)
    left = C.layout_problems(C.after(live, changes))
    assert len(left) == 1 and "RC5_OPTION 153 (Arm/Disarm)" in left[0]


M, K, A = DEFAULT.mode_channel, DEFAULT.kill_channel, DEFAULT.authority_channel
SPARE = next(c for c in range(5, 13) if c not in (M, K, A))
GOOD = {"FLTMODE_CH": M, f"RC{K}_OPTION": 31, f"RC{A}_OPTION": 46}


@pytest.mark.parametrize("params, words", [
    ({**GOOD, f"RC{M}_OPTION": 153}, "refuses to arm"),
    ({**GOOD, f"RC{K}_OPTION": 0}, f"kill_channel {K}"),
    ({**GOOD, f"RC{SPARE}_OPTION": 46}, "second authority"),
    ({**GOOD, "RC3_OPTION": 18}, "stick channel"),
])
def test_layout_problems(params, words):
    assert any(words in p for p in C.layout_problems(params))


def test_the_boards_layout_has_no_problem_but_the_arm_switch_note():
    """2026-11-30 board: ch5 arm/disarm (153), ch6 modes, ch7 kill (31), ch8 authority (46)."""
    board = {"FLTMODE_CH": 6, "RC5_OPTION": 153, "RC7_OPTION": 31, "RC8_OPTION": 46}
    left = C.layout_problems(board)
    assert len(left) == 1 and "RC5_OPTION 153" in left[0]


def test_remap_rewrites_the_yaml_and_config_consistently():
    y = C.remap_yaml(C.YAML.read_text(), mode=5, kill=8, authority=6)
    c = C.remap_config(C.CONFIG.read_text(), mode=5, kill=8, authority=6)
    assert "- name: RC8_OPTION\n  value: 31" in y and "- name: RC6_OPTION\n  value: 46" in y
    assert "- name: RC5_OPTION\n  value: 0" in y and "- name: FLTMODE_CH\n  value: 5" in y
    assert "mode_channel: int = 5  # PROPOSAL" in c and "kill_channel: int = 8  # PROPOSAL" in c
    assert "authority_channel: int = 6  # PROPOSAL" in c
    # same text in, same text out when nothing moves
    assert C.remap_yaml(C.YAML.read_text(), M, K, A) == C.YAML.read_text()
    assert C.remap_config(C.CONFIG.read_text(), M, K, A) == C.CONFIG.read_text()


def test_set_refuses_bad_layouts():
    with pytest.raises(SystemExit):
        C._parse_set(["mode=6", "kill=6", "authority=7"])
    with pytest.raises(SystemExit):
        C._parse_set(["mode=3", "kill=6", "authority=7"])


def test_a_remapped_layout_still_flies_and_hands_over():
    """Mode on 6, kill on 8, authority on 7: the fake, the pilot and the supervisor all follow config."""
    assert C.layout_problems(layout_params(REMAP), REMAP) == []
    sim = S.build(False, REMAP)
    assert len(sim.pilot.channels()) == 8 and sim.pilot.channels()[7] == 1000  # kill on ch8, RUN
    S.request_hop_and_hand_over(sim)
    S.run_to_state(sim, State.HOLD, 30)
    sim.pilot.authority = False
    S.run_to_state(sim, State.PASSIVE, 1.0)
    assert "authority off" in (sim.supervisor.passive_reason or "")
    sim.pilot.mode = MODE_LAND
    S.settle(sim)
    assert not sim.vehicle.armed
