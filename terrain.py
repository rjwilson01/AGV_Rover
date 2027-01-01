"""Rough ground for the simulator: a MuJoCo height field (small rises, a slow climb, one mound) on the flat floor, and sticks.

The shapes are stated as functions of position, so a test can ask for the ground height anywhere (surface())."""
from __future__ import annotations

import numpy as np


def _noise(xs: np.ndarray, spacing_m: float, seed: int) -> np.ndarray:
    """Smooth random surface 0..1 on the square grid xs x xs, [iy, ix]."""
    half = xs[-1]
    knots = np.random.default_rng(seed).random((int(2 * half / spacing_m) + 3,) * 2)
    t = (xs + half) / spacing_m
    i = t.astype(int)
    f = t - i
    f = f * f * (3.0 - 2.0 * f)
    rows = knots[i] * (1.0 - f[:, None]) + knots[i + 1] * f[:, None]             # along y
    h = rows[:, i] * (1.0 - f) + rows[:, i + 1] * f                              # along x
    return (h - h.min()) / (h.max() - h.min())


def _clear_x(cfg) -> tuple[float, float]:
    """The stretch of x the train starts on, which stays flat."""
    return -cfg.num_trailers * 2.0 * (cfg.chassis_half_len_m + cfg.nominal_rear_bar_m), 1.0


def surface(cfg) -> tuple[np.ndarray, np.ndarray]:
    """(coordinates, ground height in m [iy, ix])."""
    rough, climb, mound = cfg.rough_height_mm / 1000.0, cfg.climb_height_m, cfg.mound_height_m
    half = 40.0 if climb > 0 else 20.0
    cell = 0.2 if rough <= 0 else min(max(cfg.rough_spacing_m / 5.0, 0.1), 0.2)
    xs = np.linspace(-half, half, int(round(2 * half / cell)) + 1)
    X, Y = np.meshgrid(xs, xs)
    h = np.zeros_like(X)
    x0, x1 = _clear_x(cfg)
    if rough > 0:
        outside = np.hypot(np.maximum(np.maximum(x0 - X, X - x1), 0.0), np.maximum(np.abs(Y) - 1.0, 0.0))
        h += rough * _noise(xs, cfg.rough_spacing_m, cfg.rough_seed) * np.clip(outside, 0.0, 1.0)
    if climb > 0:                                # rises by `climb` over `climb_length`, then stays up
        u = np.clip((X - x1) / cfg.climb_length_m, 0.0, 1.0)
        h += climb * 0.5 * (1.0 - np.cos(np.pi * u))
    if mound > 0:                                # a smooth dome, elliptical in plan
        r = np.hypot((X - cfg.mound_x_m) / (0.5 * cfg.mound_x_size_m), (Y - cfg.mound_y_m) / (0.5 * cfg.mound_y_size_m))
        h += mound * 0.5 * (1.0 + np.cos(np.pi * np.minimum(r, 1.0)))
    return xs, h


def _at(xs: np.ndarray, h: np.ndarray, x: float, y: float) -> float:
    ix, iy = (int(np.clip(round((v - xs[0]) / (xs[1] - xs[0])), 0, len(xs) - 1)) for v in (x, y))
    return float(h[iy, ix])


def xml(cfg) -> tuple[str, str]:
    """(asset lines, geom lines); two empty strings when the ground is flat and clean."""
    asset, geom = "", ""
    f = cfg.ground_friction
    friction = f'friction="{f[0]:g} {f[1]:g} {f[2]:g}"'
    xs, h = surface(cfg)
    top = float(h.max())
    if top > 0.0:
        half = float(xs[-1])
        data = " ".join(f"{v:.4f}" for v in (h[::-1] / top).ravel())             # MuJoCo reads the rows from +y down
        asset = (f'\t\t<hfield name="rough" nrow="{len(xs)}" ncol="{len(xs)}" size="{half:g} {half:g} {top:g} 0.1" '
                 f'elevation="{data}"/>\n')
        geom = f'\t\t<geom name="rough_ground" type="hfield" hfield="rough" pos="0 0 -0.002" material="paddock" {friction}/>\n'
    if cfg.stick_count > 0:                      # lying on the ground ahead of the start, fixed there (a real stick can roll away)
        rnd = np.random.default_rng(cfg.rough_seed + 1)
        rad = cfg.stick_diameter_mm / 2000.0
        for k in range(cfg.stick_count):
            x, y, a = rnd.uniform(1.5, 14.0), rnd.uniform(-1.5, 1.5), rnd.uniform(0.0, np.pi)
            dx, dy = 0.3 * np.cos(a), 0.3 * np.sin(a)
            z0, z1 = _at(xs, h, x - dx, y - dy) + rad, _at(xs, h, x + dx, y + dy) + rad
            geom += (f'\t\t<geom name="stick_{k + 1}" type="capsule" size="{rad:g}" material="rut" {friction} '
                     f'fromto="{x - dx:.3f} {y - dy:.3f} {z0:.3f} {x + dx:.3f} {y + dy:.3f} {z1:.3f}"/>\n')
    return asset, geom
