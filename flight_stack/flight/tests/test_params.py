"""The safety parameter list and the golden-file checker."""

from __future__ import annotations

import pytest

from flight.config import DEFAULT
from flight.fake_vehicle import DEFAULT_PARAMS
from flight.params.check import compare, diff_all, golden_vs_proposed, main, parse_param_text
from flight.params.safety import load_safety_list

SAFETY = load_safety_list()


def test_every_entry_is_complete():
    assert len(SAFETY) >= 25
    for p in SAFETY:
        assert p.reason and p.doc.startswith("https://") and "ardupilot.org" in p.doc
        assert "Verify the name for the installed version" in p.verify, p.name
    names = [p.name for p in SAFETY]
    assert len(names) == len(set(names))
    for must in ("RC_OVERRIDE_TIME", "FS_GCS_ENABLE", "FS_GCS_TIMEOUT", f"RC{DEFAULT.authority_channel}_OPTION", f"RC{DEFAULT.kill_channel}_OPTION", "SYSID_MYGCS",
                 "FS_THR_ENABLE", "BATT_FS_LOW_ACT", "FENCE_ALT_MAX", "ANGLE_MAX", "LAND_REPOSITION"):
        assert must in names


def test_key_proposals():
    by = {p.name: p for p in SAFETY}
    assert by["FS_GCS_ENABLE"].value == 5 and by[f"RC{DEFAULT.authority_channel}_OPTION"].value == 46 and by["RC_OVERRIDE_TIME"].value == 1.0
    assert by["SYSID_MYGCS"].alt_name == "MAV_GCS_SYSID"
    assert by["PILOT_SPEED_UP"].alt_name == "PILOT_SPD_UP" and by["PILOT_SPEED_UP"].alt_value == 2.5


MP = """# Mission Planner export
FS_GCS_ENABLE,5
RC_OVERRIDE_TIME,1
THR_DZ,100
"""
QGC = """# Onboard parameters for Vehicle 1
#
# Vehicle-Id Component-Id Name Value Type
1\t1\tFS_GCS_ENABLE\t5\t2
1\t1\tRC_OVERRIDE_TIME\t1.000000000000000000\t9
"""


def test_parse_mission_planner_and_qgc():
    assert parse_param_text(MP) == {"FS_GCS_ENABLE": 5.0, "RC_OVERRIDE_TIME": 1.0, "THR_DZ": 100.0}
    assert parse_param_text(QGC) == {"FS_GCS_ENABLE": 5.0, "RC_OVERRIDE_TIME": 1.0}
    assert parse_param_text("A 1.5\n") == {"A": 1.5}
    with pytest.raises(ValueError, match="line 1"):
        parse_param_text("JUSTANAME\n")
    with pytest.raises(ValueError, match="not a number"):
        parse_param_text("A,abc\n")


def test_compare_equal_and_different():
    golden = dict(DEFAULT_PARAMS)
    assert compare(dict(golden), golden, SAFETY) == []
    live = dict(golden, FS_GCS_ENABLE=1)
    assert compare(live, golden, SAFETY) == ["FS_GCS_ENABLE: live 1 (golden 5)"]
    assert compare({}, golden, SAFETY) is None  # nothing read yet: "not checked"
    live = dict(golden)
    del live["RC_OVERRIDE_TIME"]
    assert "RC_OVERRIDE_TIME: not reported by the flight controller" in compare(live, golden, SAFETY)


def test_compare_optional_and_renamed():
    golden = dict(DEFAULT_PARAMS)
    golden.pop("AFS_ENABLE")
    live = dict(golden)
    assert compare(live, golden, SAFETY) == []  # AFS_ENABLE is optional (may not be compiled in)
    live = dict(golden)
    live["MAV_GCS_SYSID"] = live.pop("SYSID_MYGCS")  # firmware upgraded to 4.7
    assert any("firmware version changed" in d for d in compare(live, golden, SAFETY))


def test_float_tolerance():
    golden = dict(DEFAULT_PARAMS)
    live = dict(golden, BATT_LOW_VOLT=21.0000001)
    assert compare(live, golden, SAFETY) == []


def test_diff_all_and_review():
    assert diff_all({"A": 1, "B": 2}, {"A": 1, "C": 3}) == ["B: only on the flight controller (2)",
                                                           "C: only in the golden file (3)"]
    golden = dict(DEFAULT_PARAMS, FS_GCS_TIMEOUT=5)
    review = golden_vs_proposed(golden, SAFETY)
    assert any(r.startswith("FS_GCS_TIMEOUT: golden 5, proposed 2") for r in review)


def test_cli(tmp_path, capsys):
    g, l = tmp_path / "golden.parm", tmp_path / "live.parm"
    g.write_text("".join(f"{k},{v}\n" for k, v in DEFAULT_PARAMS.items()))
    l.write_text("".join(f"{k},{v}\n" for k, v in dict(DEFAULT_PARAMS, FS_GCS_ENABLE=1).items()))
    assert main([str(g), str(l)]) == 1
    out = capsys.readouterr().out
    assert "safety-critical differences: 1" in out and "FS_GCS_ENABLE: live 1 (golden 5)" in out
    assert main([str(g), str(g)]) == 0


def test_propose_uses_the_firmwares_names_and_units(tmp_path):
    from flight.params.propose import proposals, render
    from flight.params.check import parse_param_text
    live = {"PILOT_SPD_UP": 2.5, "LAND_SPD_MS": 0.5, "ATC_ANGLE_MAX": 30.0, "RC_OVERRIDE_TIME": 3.0}
    changes, notes = proposals(live, load_safety_list())
    got = {n: w for n, _, w, _ in changes}
    assert got["LAND_SPD_MS"] == 0.35 and got["ATC_ANGLE_MAX"] == 20 and got["RC_OVERRIDE_TIME"] == 1.0
    assert "PILOT_SPD_UP" not in got  # 2.5 m/s already equals the proposal
    assert any("AFS_ENABLE" in n and "optional" in n for n in notes)
    text = render(changes, notes, "live.parm")
    assert parse_param_text(text)["LAND_SPD_MS"] == 0.35


def test_supervisor_asks_for_both_old_and_47_names():
    """A 4.7 board answers only the new names (seen in SITL: SYSID_MYGCS -> PARAM_ERROR, MAV_GCS_SYSID answered)."""
    from flight.params.safety import load_safety_list, request_names

    safety = load_safety_list()
    names = request_names(safety)
    for p in safety:
        assert p.name in names
        if p.alt_name:
            assert p.alt_name in names
    assert "MAV_GCS_SYSID" in names and "ATC_ANGLE_MAX" in names and len(names) == len(set(names))
