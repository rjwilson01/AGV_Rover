"""Rough ground: off by default, the configured height when on, flat where the train starts."""
import sys

import mujoco
import numpy as np

import config
from xml_builder import generate_mujoco_xml


def ground_height(m, d, x: float, y: float) -> float:
    """Height of the ground or rough ground under (x, y), by a ray from above that ignores everything else."""
    best = -1.0
    for name in ("ground", "rough_ground"):
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name)
        if g < 0:
            continue
        pnt, vec = np.array([x, y, 5.0]), np.array([0.0, 0.0, -1.0])
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
            best = max(best, 0.0)
        else:
            dist = mujoco.mj_rayHfield(m, d, g, pnt, vec)
            if dist >= 0:
                best = max(best, 5.0 - dist)
    return best


def build(*overrides):
    cfg = config.load_config("A5", set_overrides=list(overrides))
    m = mujoco.MjModel.from_xml_string(generate_mujoco_xml(cfg))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return m, d


def main() -> int:
    m, d = build()
    assert m.nhfield == 0, "ground should be flat by default"
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "rut_1") >= 0
    m, d = build("terrain.rough_height_mm=100", "terrain.test_blocks=false")
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "rut_1") < 0, "test blocks not removed"
    grid = [ground_height(m, d, x, y) for x in np.arange(3, 18, 0.23) for y in np.arange(-15, 15, 0.71)]
    assert 0.08 < max(grid) <= 0.101 and min(grid) < 0.02, f"heights {min(grid):.3f} to {max(grid):.3f}"
    start = [ground_height(m, d, x, y) for x in np.arange(-6, 1, 0.1) for y in (-0.6, 0.0, 0.6)]
    assert max(start) < 0.001, f"start area not flat: {max(start):.3f}"
    # same seed, same ground; the rows must be the right way up (a rise at +y is at +y)
    from terrain import surface
    xs, h = surface(config.load_config("A5", set_overrides=["terrain.rough_height_mm=100"]))
    for ix, iy in ((130, 150), (150, 50), (175, 110)):
        got = ground_height(m, d, xs[ix], xs[iy]) + 0.002
        assert abs(got - h[iy, ix]) < 0.006, f"at ({xs[ix]:.1f}, {xs[iy]:.1f}) {got:.3f} not {h[iy, ix]:.3f}"
    m, d = build("terrain.mound_height_m=0.75", "terrain.climb_height_m=2", "terrain.stick_count=20", "terrain.test_blocks=false")
    crest = ground_height(m, d, 7.0, 0.0)
    climb_there = 2.0 * 0.5 * (1.0 - np.cos(np.pi * 6.0 / 30.0))
    assert abs(crest - 0.75 - climb_there) < 0.02, f"mound crest {crest:.3f}"
    assert abs(ground_height(m, d, 35.0, 10.0) - 2.0) < 0.02, "climb should end 2 m up"
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "stick_20") >= 0
    print("PASS terrain")
    return 0


if __name__ == "__main__":
    sys.exit(main())
