"""Lead swap: drive the train from its caboose (the last trailer) instead of from trailer 1.

The controllers only know one situation: trailer 1 leads, the others follow, everything is pulled. To pull the train the other
way, the same controller is run on the MIRRORED train: trailer N becomes "own trailer 1", the front and rear drawbars swap roles,
and the controller's outputs are turned back into physical commands. No controller code changes, so a lead swap is a pull, not a
push (see the A3 note in design.xml: "Always pull; lead swap to reverse").

Own frame = the physical frame turned 180 degrees about z, so own forward is physical -x and own left is physical right.
Own trailer i' = N + 1 - i. Own hitch j' (own j' and j'+1) is physical hitch h = N - 1 - j' (0-based, between physical h and h+1).

    quantity                         own (what the controller sees / says)      physical
    ---------------------------------------------------------------------------------------------------------------
    lead pose                        pos of trailer N, heading + pi              (read from the model)
    hitch yaw (IR)                   -yaw of physical hitch h                    yaw of trailer h+1 relative to h
    hitch pitch, roll (IR)           same as physical (small angles)             -
    commanded hitch yaw              y'                                          -y'
    tube yaw (rear, front)           (a', b')                                    (-b', -a')
    bar length (rear, front)         (r', f')                                    (f', r')
    wheels (left, right) of trailer  (wl', wr')                                  (-wr', -wl')   # own forward is physical backward
    follower law (v, w)              (v', w')                                    (-v', w')
    limits                           yaw range [lo, hi]                          [-hi, -lo]   (rear/front swap likewise)

The tube yaws are CONTRIBUTIONS to the hitch yaw (rear + front + ball = total, see the controller), which is why the signs and the
rear/front swap above come out as they do. test_leadswap.py checks the whole transform by integrating the train kinematically.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np


def _neg_swap(rng) -> tuple[float, float]:
    lo, hi = rng
    return (-float(hi), -float(lo))


def mirror_cfg(cfg):
    """The config the controller sees when the caboose leads: bars and tube ranges swap ends, and the yaw ranges flip sign."""
    return replace(
        cfg,
        rear_bar_range_m=tuple(cfg.front_bar_range_m),
        front_bar_range_m=tuple(cfg.rear_bar_range_m),
        yaw_angle_range_deg=_neg_swap(cfg.yaw_angle_range_deg),
        rear_bar_yaw_range_deg=_neg_swap(cfg.front_bar_yaw_range_deg),
        front_bar_yaw_range_deg=_neg_swap(cfg.rear_bar_yaw_range_deg),
    )


def mirror_pose(pos_xy_last, heading_last: float):
    """Own lead pose from the caboose's world pose (position unchanged, heading turned by pi)."""
    return np.asarray(pos_xy_last, dtype=float), float(np.arctan2(np.sin(heading_last + np.pi), np.cos(heading_last + np.pi)))


def mirror_ir(ir_physical):
    """IR readings in the controller's own order and frame. One (yaw, pitch, roll) per hitch."""
    return [(-float(r[0]), float(r[1]), float(r[2])) for r in reversed(list(ir_physical))]


def unmirror_wheels(wheel_vels_own):
    """Own [l1', r1', l2', r2', ...] -> physical [l1, r1, ...] (own forward is physical backward, own left is physical right)."""
    n = len(wheel_vels_own) // 2
    out = []
    for i in range(n):                                    # physical trailer i+1 is own trailer n - i
        own = n - 1 - i
        wl, wr = wheel_vels_own[2 * own], wheel_vels_own[2 * own + 1]
        out += [-float(wr), -float(wl)]
    return out


def unmirror_joint_yaws(joint_yaws_own):
    return [-float(y) for y in reversed(list(joint_yaws_own))]


def unmirror_bar_yaws(bar_yaws_own):
    return [(-float(b), -float(a)) for a, b in reversed(list(bar_yaws_own))]


def unmirror_bar_lengths(bar_lengths_own):
    return [(float(f), float(r)) for r, f in reversed(list(bar_lengths_own))]


def unmirror_states(states_own):
    """Follower-law (v, w) per trailer, own order -> physical order."""
    return [(-float(v), float(w)) for v, w in reversed(list(states_own))]
