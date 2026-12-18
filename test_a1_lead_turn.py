"""A1 under joystick drive: the lead's wheels differ from the commanded curvature even when the lead has not moved.   python test_a1_lead_turn.py"""
from __future__ import annotations

import numpy as np

from BaseSnakeController import create_controller
from config import load_config


def _wheels(kappa: float, v: float = 1.0):
    cfg = load_config("A1")
    ctl = create_controller(cfg)
    ctl.drive = lambda t: (v, kappa)
    ir = [(0.0, 0.0)] * (cfg.num_trailers - 1)
    out = None
    for _ in range(5):                      # pose held still: distance travelled stays 0, as with a welded base
        out = ctl.step(np.zeros(2), 0.0, ir_readings=ir)[0]
    return cfg, out


def test_lead_turns_from_commanded_kappa_at_standstill():
    cfg, w = _wheels(0.3)
    assert w[1] > w[0], "left turn: right wheel must be faster"
    exp = 1.0 * cfg.track_width_m * 0.3 / cfg.wheel_radius_m
    assert abs((w[1] - w[0]) - exp) < 1e-9


def test_right_turn_and_straight():
    _, w = _wheels(-0.3)
    assert w[0] > w[1]
    _, w = _wheels(0.0)
    assert abs(w[0] - w[1]) < 1e-12


if __name__ == "__main__":
    test_lead_turns_from_commanded_kappa_at_standstill(); test_right_turn_and_straight(); print("PASS")
