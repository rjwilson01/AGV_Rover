"""Tablet page controls -> the sandbox. The page (tablet_runner/controller.html, layout in tablet_runner/panels.json) sends

    pads    {"<pad panel>": {"c": <control>, "n": <chassis or hitch number>, "x": -1..1, "y": -1..1}}
    sliders {"<slot>":      {"c": <control>, "n": <number>, "v": <value>}}

and this module applies them. Pads act while touched (x or y non-zero) and are held by the page when the control is a holding one (plate tilt,
hitch yaw / length); sliders act only when their value or selection changed, so the Tk windows can still be used beside the tablet.

Pad controls   drive (lead joystick: handled by the caller, returned), plate_tilt (plate n roll/pitch), wheels (chassis n wheels, springs back
               to the laws on release), hitch_len_yaw (hitch n: x = total tube yaw, y = bar length, held until 'Laws back on').
Slider controls plate_height (m), plate_friction, hitch_len (0..1), hitch_yaw (-1..1 of the travel), brace (-1..1, A3 / A5 rear), brace_front (-1..1, A5), cable_top / cable_bottom / cable_yaw
               and cable_port / cable_starboard / cable_pitch (mm from neutral).
"""
from __future__ import annotations

from directstate import CABLE_MODES

PLATE_TILT_DEG = 45.0

CABLE_SLIDERS = {              # control -> (cable mode, index into combo_mm)
    "cable_top": (0, 0), "cable_bottom": (0, 1), "cable_yaw": (0, 2),
    "cable_port": (1, 0), "cable_starboard": (1, 1), "cable_pitch": (1, 2),
}


def _f(v, lo=-1.0, hi=1.0) -> float:
    try:
        return max(lo, min(hi, float(v)))
    except (TypeError, ValueError):
        return 0.0


def _set_param(ctl, key: str, val: float) -> None:
    for p in ctl.params:
        if p.key == key:
            p.value = float(min(max(val, p.lo), p.hi))
            return


def _has_param(ctl, key: str) -> bool:
    return any(p.key == key for p in ctl.params)


def apply(ctl, pads: dict | None, sliders: dict | None, mem: dict):
    """Apply one tablet message. `mem` is the caller's scratch dict (kept between calls). Returns the (x, y) of the pad set to 'drive', or
    None when no pad is on it, so the caller can run its lead-joystick logic."""
    direct = ctl.direct
    n_panels = len(direct.panels)
    drive = None
    active = set()
    for pad in (pads or {}).values():
        if not isinstance(pad, dict):
            continue
        c, x, y = pad.get("c"), _f(pad.get("x")), _f(pad.get("y"))
        try:
            n = int(pad.get("n") or 0)
        except (TypeError, ValueError):
            n = 0
        touched = abs(x) > 1e-3 or abs(y) > 1e-3
        if c == "drive":
            if touched or drive is None:          # two pads on the same control: a touched one wins over an idle one
                drive = (x, y)
        elif c == "plate_tilt" and touched and _has_param(ctl, f"plate{n}_roll"):
            _set_param(ctl, f"plate{n}_roll", -x * PLATE_TILT_DEG)
            _set_param(ctl, f"plate{n}_pitch", y * PLATE_TILT_DEG)
        elif c == "wheels" and 1 <= n <= n_panels and touched:
            direct.set_remote(n, {"wheels_on": True, "wheels_combined": True, "joy": [x, y]})
            active.add(n)
        elif c == "hitch_len_yaw" and 1 <= n < n_panels and touched:
            direct.set_remote(n, {"hitch_on": True, "yaw_combined": True, "len_combined": True,
                                  "yaw_total_frac": x, "len_frac_rear": (y + 1.0) / 2.0, "len_frac_front": (y + 1.0) / 2.0})
    for n in mem.get("wheel_springs", set()) - active:          # released: the wheel law drives that chassis again
        direct.set_remote(n, {"wheels_on": False, "joy": [0.0, 0.0]})
    mem["wheel_springs"] = active

    last = mem.setdefault("sliders", {})
    for slot, sd in (sliders or {}).items():
        if not isinstance(sd, dict):
            continue
        sig = (sd.get("c"), sd.get("n"), sd.get("v"))
        if last.get(slot) == sig:
            continue
        last[slot] = sig
        c, v = sd.get("c"), sd.get("v")
        try:
            n = int(sd.get("n") or 0)
        except (TypeError, ValueError):
            continue
        if c == "plate_friction":
            if _has_param(ctl, "plate_friction"):
                _set_param(ctl, "plate_friction", _f(v, 0.0, 2.0))
        elif c == "plate_height":
            if _has_param(ctl, f"plate{n}_height"):
                _set_param(ctl, f"plate{n}_height", _f(v, 0.0, 100.0))
        elif not 1 <= n < n_panels:
            continue                                            # the rest are hitch controls: hitch n joins chassis n and n+1
        elif c == "hitch_len":
            frac = _f(v, 0.0, 1.0)
            direct.set_remote(n, {"hitch_on": True, "len_combined": True, "len_frac_rear": frac, "len_frac_front": frac})
        elif c == "hitch_yaw":
            direct.set_remote(n, {"hitch_on": True, "yaw_combined": True, "yaw_total_frac": _f(v)})
        elif c == "brace":
            direct.set_remote(n, {"hitch_on": True, "brace_frac": _f(v)})
        elif c == "brace_front":                  # A5 front brace; un-combines the two braces
            direct.set_remote(n, {"hitch_on": True, "brace_combined": False, "brace_front_frac": _f(v)})
        elif c in CABLE_SLIDERS:
            mode, k = CABLE_SLIDERS[c]
            p = direct.panels[n - 1]
            if p.cable_mode != CABLE_MODES[mode]:
                p.set_cable_mode(CABLE_MODES[mode])
            p.cables_combined = True
            p.hitch_on = True
            p.combo_mm[k] = _f(v, -150.0, 150.0)
    return drive


def laws_back_on(ctl) -> None:
    """Action 'direct_off' from the tablet: every wheel and hitch goes back to the controller's laws."""
    for p in ctl.direct.panels:
        p.wheels_on = p.hitch_on = False
