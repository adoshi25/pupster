"""flight.tools.flight_log on synthetic dataflash records (no .bin needed)."""

from flight.tools.flight_log import altitude_gap, analyse, armed_spans


def _hover_log(seconds=20.0, dt=0.1, amps=45.0, frozen_from=None, vibe=5.0, wobble=0.0):
    recs = [{"type": "PARM", "t": 0.0, "Name": "BATT_CAPACITY", "Value": 5200.0},
            {"type": "ARM", "t": 1.0, "ArmState": 1}]
    alt, shown, t = 0.0, 0.0, 1.0
    while t < 1.0 + seconds:
        t += dt
        phase = t - 1.0
        crt = 0.3 if phase < 2.0 else (0.0 if phase < seconds - 3.0 else -0.3)
        alt = max(0.0, alt + crt * dt)
        if frozen_from is None or t < frozen_from:
            shown = alt  # after frozen_from the logged altitude stays put
        recs.append({"type": "CTUN", "t": t, "Alt": shown, "CRt": crt, "BAlt": shown, "ThO": 0.45, "ThH": 0.44})
        recs.append({"type": "BAT", "t": t, "Inst": 0, "Volt": 24.0, "Curr": amps, "CurrTot": amps * phase / 3.6})
        recs.append({"type": "VIBE", "t": t, "VibeX": vibe, "VibeY": vibe, "VibeZ": vibe, "Clip": 0})
        recs.append({"type": "ATT", "t": t, "Roll": wobble * ((-1) ** int(t * 10)), "Pitch": 0.0})
    recs.append({"type": "ARM", "t": t + 0.5, "ArmState": 0})
    return recs


def test_a_good_hover_has_no_warnings_and_the_right_numbers():
    rep = analyse(_hover_log())
    assert not rep.warnings, rep.warnings
    n = rep.numbers
    assert n["hover_throttle"] == 0.45 and n["learned_hover_throttle"] == 0.44
    assert n["hover_current_a"] == 45.0
    assert 4.7 <= n["minutes_to_land_mark"] <= 4.9  # 3640 mAh / 45 A = 4.85 min
    assert n["max_alt_vs_climb_gap_m"] < 0.05
    assert n["min_loaded_v_per_cell"] == 4.0


def test_a_frozen_altitude_shows_as_a_gap():
    rep = analyse(_hover_log(frozen_from=2.0))  # the altitude stops while the climb rate still says 0.3 m/s
    assert rep.numbers["max_alt_vs_climb_gap_m"] > 0.2
    assert any("altitude-vs-climb gap" in w for w in rep.warnings)


def test_high_current_vibration_and_wobble_warn():
    rep = analyse(_hover_log(amps=60.0, vibe=40.0, wobble=5.0))
    text = " ".join(rep.warnings)
    assert "60 A" in text and "vibration" in text and "wobble" in text


def test_armed_spans_handle_a_log_that_starts_armed():
    recs = [{"type": "CTUN", "t": 5.0}, {"type": "ARM", "t": 9.0, "ArmState": 0},
            {"type": "EV", "t": 12.0, "Id": 10}, {"type": "EV", "t": 15.0, "Id": 11}]
    assert armed_spans(recs) == [(5.0, 9.0), (12.0, 15.0)]


def test_altitude_gap_does_not_integrate_across_a_hole():
    a = [{"t": 0.1 * i, "Alt": 0.5, "CRt": 0.0} for i in range(12)]
    b = [{"t": 10.0 + 0.1 * i, "Alt": 1.0, "CRt": 0.0} for i in range(12)]
    assert altitude_gap(a + b, 1.0) < 1e-9
