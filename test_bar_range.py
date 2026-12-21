"""Drawbar range from the tube geometry (config.derived_bar_range_m, [bars] tube_outward_m):   python test_bar_range.py   (no MuJoCo)."""
import config
import bar_geometry as bg


def test_user_formula_reach_from_the_pivot():
    # Cx 0.45, pivot set back 0.15, TOx 0.29, cover 0.10: reach TOx .. 2*TOx + Cx - s - cover
    lo, hi = config.derived_bar_range_m(0.45, 0.15, 0.29, 0.10)
    p = 0.45 - 0.15
    assert abs((lo - p) - 0.29) < 1e-9
    assert abs((hi - p) - (2 * 0.29 + 0.45 - 0.15 - 0.10)) < 1e-9


def test_a4_uses_the_derived_range_and_has_no_packaging_warning():
    c = config.load_config("A4")
    assert c.bar_tube_outward_m == 0.29
    assert c.rear_bar_range_m == c.front_bar_range_m
    assert abs(c.rear_bar_range_m[0] - 0.59) < 1e-9 and abs(c.rear_bar_range_m[1] - 1.08) < 1e-9
    assert bg.bar_packaging_warnings(c) == []


def test_a2_uses_the_derived_range_and_a1_keeps_its_fixed_bars():
    c = config.load_config("A2")
    assert c.bar_tube_outward_m == 0.60 and abs(c.rear_bar_range_m[0] - 1.0) < 1e-9 and abs(c.rear_bar_range_m[1] - 1.9) < 1e-9
    assert bg.bar_packaging_warnings(c) == []
    assert config.load_config("A1").rear_bar_range_m == (0.8, 0.8)


def test_hitch_limits_report_the_selfcheck_number():
    import hitch_limits, math
    c = config.load_config("A2")
    want = math.degrees(2 * math.atan(1.9 * 0.15))
    assert abs(hitch_limits.report(c)["need_deg"] - want) < 1e-6
    assert hitch_limits.report(c)["ok"]
    r = hitch_limits.report(c)
    assert abs(r["min_radius_longest_m"] - 1.0 / (math.tan(math.radians(25)) / 1.9)) < 0.02     # 2*atan(1.9*k) = 50 deg


def test_explicit_range_too_long_for_the_tube_warns():
    c = config.load_config("A2")
    import dataclasses
    bad = dataclasses.replace(c, rear_bar_range_m=(1.0, 1.95))      # overlap 2*1.0 - 1.95 = 5 cm < 10 cm
    assert len(bg.bar_packaging_warnings(bad)) == 1


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f(); print("PASS", n)
