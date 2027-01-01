"""Rough ground for the simulator: smooth random rises as a MuJoCo height field laid on the flat floor."""
from __future__ import annotations

import numpy as np

HALF_M = 20.0           # the rough patch is 40 x 40 m about the origin; flat beyond it


def heights(spacing_m: float, seed: int, clear_x: tuple[float, float], clear_half_y: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    """(coordinates, height 0..1 [iy, ix]). The area the train starts on is kept flat, blending in over 1 m."""
    cell = max(spacing_m / 5.0, 0.1)
    xs = np.linspace(-HALF_M, HALF_M, int(round(2 * HALF_M / cell)) + 1)
    knots = np.random.default_rng(seed).random((int(2 * HALF_M / spacing_m) + 3,) * 2)
    t = (xs + HALF_M) / spacing_m
    i = t.astype(int)
    f = t - i
    f = f * f * (3.0 - 2.0 * f)
    rows = knots[i] * (1.0 - f[:, None]) + knots[i + 1] * f[:, None]             # along y
    h = rows[:, i] * (1.0 - f) + rows[:, i + 1] * f                              # along x
    h = (h - h.min()) / (h.max() - h.min())
    outside = np.hypot(np.maximum(np.maximum(clear_x[0] - xs, xs - clear_x[1]), 0.0)[None, :],
                       np.maximum(np.abs(xs) - clear_half_y, 0.0)[:, None])
    return xs, h * np.clip(outside, 0.0, 1.0)


def xml(cfg) -> tuple[str, str]:
    """(asset line, geom line) for the configured roughness; two empty strings when the ground is flat."""
    height = cfg.rough_height_mm / 1000.0
    if height <= 0.0:
        return "", ""
    clear = (-cfg.num_trailers * 2.0 * (cfg.chassis_half_len_m + cfg.nominal_rear_bar_m), 1.0)
    xs, h = heights(cfg.rough_spacing_m, cfg.rough_seed, clear)
    data = " ".join(f"{v:.3f}" for v in h[::-1].ravel())                          # MuJoCo reads the rows from +y down
    asset = (f'\t\t<hfield name="rough" nrow="{len(xs)}" ncol="{len(xs)}" size="{HALF_M:g} {HALF_M:g} {height:g} 0.1" '
             f'elevation="{data}"/>\n')
    f = cfg.ground_friction
    geom = (f'\t\t<geom name="rough_ground" type="hfield" hfield="rough" pos="0 0 -0.002" material="paddock" '
            f'friction="{f[0]:g} {f[1]:g} {f[2]:g}"/>\n')
    return asset, geom
