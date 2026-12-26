"""Tablet panel layout: the embedded config matches panels.json, every named control exists, and tabletmap applies messages (no MuJoCo)."""
import json
import re
from dataclasses import replace
from pathlib import Path

import numpy as np

import config
import tabletmap
from manual import ManualControls

HERE = Path(__file__).parent / "tablet_runner"


def _cfg():
    return json.loads((HERE / "panels.json").read_text(encoding="utf-8"))


def test_embedded_copy_matches_file():
    html = (HERE / "controller.html").read_text(encoding="utf-8")
    m = re.search(r'<script type="application/json" id="panels-default">(.*?)</script>', html, re.S)
    assert json.loads(m.group(1)) == _cfg()


def test_panels_name_real_controls():
    c = _cfg()
    ids = {x["id"] for x in c["controls"]}
    for p in c["panels"]:
        for ref in ([p["control"]] if p["type"] == "pads" else p["controls"]):
            assert ref.split(":")[0] in ids, ref
    kinds = {x["id"]: x["kind"] for x in c["controls"]}
    for p in c["panels"]:
        want = "pad" if p["type"] == "pads" else "slider"
        for ref in ([p["control"]] if p["type"] == "pads" else p["controls"]):
            assert kinds[ref.split(":")[0]] == want, ref
    for x in c["controls"]:
        assert x["target"] in ("drive", "plate_tilt", "wheels", "hitch_len_yaw", "plate_height", "plate_friction", "brace_front", "hitch_len", "hitch_yaw", "brace",
                               *tabletmap.CABLE_SLIDERS), x["target"]


def _ctl(chassis="A2"):
    return ManualControls(replace(config.load_config(chassis), view_plates=True))


def test_pads_and_sliders_apply():
    ctl, mem = _ctl(), {}
    drive = tabletmap.apply(ctl, {"0": {"c": "drive", "n": 0, "x": 0.2, "y": 0.9}, "1": {"c": "plate_tilt", "n": 1, "x": 0.5, "y": 0.5},
                                  "2": {"c": "wheels", "n": 1, "x": 0, "y": 0.5}, "3": {"c": "hitch_len_yaw", "n": 1, "x": 1.0, "y": -1.0}}, {}, mem)
    assert drive == (0.2, 0.9)
    assert np.isclose(ctl.get("plate1_roll"), -tabletmap.PLATE_TILT_DEG*0.5) and np.isclose(ctl.get("plate1_pitch"), tabletmap.PLATE_TILT_DEG*0.5)
    p = ctl.direct.panels[0]
    assert p.wheels_on and p.joy == [0.0, 0.5] and p.hitch_on
    assert np.isclose(p.len_rear, ctl.cfg.rear_bar_range_m[0]) and p.yaw_total > 0
    tabletmap.apply(ctl, {"2": {"c": "wheels", "n": 1, "x": 0, "y": 0}}, {}, mem)          # released: the wheel law is back
    assert not p.wheels_on
    assert tabletmap.apply(ctl, {}, {}, mem) is None


def test_duplicate_drive_pads_and_edge_sliders():
    ctl, mem = _ctl(), {}
    both = {"0": {"c": "drive", "x": 0, "y": 0}, "1": {"c": "drive", "x": 0.3, "y": 0.8}}
    assert tabletmap.apply(ctl, both, {}, mem) == (0.3, 0.8)                 # the touched pad wins, whichever order
    assert tabletmap.apply(ctl, dict(reversed(list(both.items()))), {}, mem) == (0.3, 0.8)
    tabletmap.apply(ctl, {}, {"e1": {"c": "plate_height", "n": 2, "v": 0.9}, "2": {"c": "plate_friction", "n": 0, "v": 0.7}}, mem)
    assert np.isclose(ctl.get("plate2_height"), 0.9) and np.isclose(ctl.get("plate_friction"), 0.7)


def test_sliders_only_apply_when_changed():
    ctl, mem = _ctl(), {}
    s = {"0": {"c": "plate_height", "n": 1, "v": 0.7}, "1": {"c": "cable_pitch", "n": 1, "v": 40}, "2": {"c": "hitch_len", "n": 1, "v": 0.25},
         "3": {"c": "cable_top", "n": 9, "v": 5}}
    tabletmap.apply(ctl, None, s, mem)
    assert np.isclose(ctl.get("plate1_height"), 0.7)
    p = ctl.direct.panels[0]
    assert p.cable_mode == tabletmap.CABLE_MODES[1] and p.combo_mm[2] == 40.0 and p.hitch_on
    ctl.params[[q.key for q in ctl.params].index("plate1_height")].value = 0.3            # moved by hand since
    tabletmap.apply(ctl, None, s, mem)                                                      # same message again: not re-applied
    assert np.isclose(ctl.get("plate1_height"), 0.3)
    tabletmap.laws_back_on(ctl)
    assert not ctl.direct.any_on()


if __name__ == "__main__":
    test_embedded_copy_matches_file()
    test_panels_name_real_controls()
    test_pads_and_sliders_apply()
    test_duplicate_drive_pads_and_edge_sliders()
    test_sliders_only_apply_when_changed()
    print("ok")
