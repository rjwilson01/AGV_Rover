"""Checks wheel_contact_metrics (telemetry_pack.py) against a stand-in for MuJoCo:   python test_wheel_contact.py

mj_contactForce reports the force ON GEOM 2 in the contact frame (row 0 = normal, from geom 1 to geom 2). The function must give the
force ON THE WHEEL either way round, with + longitudinal = pushing the trailer forward. The real solver values need a MuJoCo run."""
from __future__ import annotations

import sys
import types

import numpy as np

from config import load_config

N = 2                       # trailers


class _Id:
    def __init__(self, i):
        self.id = i


def _body_id(i, side):
    return 10 + 2 * (i - 1) + (0 if side == "l" else 1)


def _run(contacts, wheel="t1_l"):
    """contacts: list of (geom1, geom2, frame_rows(3x3), force_on_geom2(3), mu)."""
    fake = types.ModuleType("mujoco")
    forces = [np.asarray(c[3], dtype=float) for c in contacts]
    fake.mj_contactForce = lambda m, d, i, res: res.__setitem__(slice(0, 3), forces[i])
    sys.modules["mujoco"] = fake
    sys.modules.pop("telemetry_pack", None)
    import telemetry_pack as tp
    n_geom = 10 + 2 * N
    model = types.SimpleNamespace(
        geom=lambda name: _Id(0),
        body=lambda name: _Id(_body_id(int(name[1]), name[3])),
        geom_bodyid=np.array([0] * 10 + [10 + k for k in range(2 * N)]),
    )
    contact = types.SimpleNamespace(
        geom1=np.array([c[0] for c in contacts]), geom2=np.array([c[1] for c in contacts]),
        frame=np.array([np.asarray(c[2], dtype=float).reshape(9) for c in contacts]).reshape(-1, 9),
        friction=np.array([[c[4], 0.005, 0.0001, 0.0, 0.0] for c in contacts]).reshape(-1, 5))
    data = types.SimpleNamespace(ncon=len(contacts), contact=contact, xmat=np.tile(np.eye(3).reshape(9), (n_geom, 1)))
    cfg = types.SimpleNamespace(num_trailers=N)
    return tp.wheel_contact_metrics(cfg, model, data)


Z, X, Y = np.array([0, 0, 1.0]), np.array([1.0, 0, 0]), np.array([0, 1.0, 0])
W1L = _body_id(1, "l")          # geom id = body id in the stand-in


def test_wheel_is_geom2_normal_up():
    frame = [Z, X, np.cross(Z, X)]                          # normal from ground (geom 1) up to the wheel (geom 2)
    out = _run([(0, W1L, frame, [500.0, 200.0, 0.0], 1.0)])
    assert out["trailer1/wheel_normal_l_N"] == 500.0
    assert out["trailer1/wheel_long_l_N"] == 200.0 and out["trailer1/wheel_lat_l_N"] == 0.0
    assert out["trailer1/wheel_util_l"] == 0.4 and out["trailer1/wheel_mu_l"] == 1.0


def test_wheel_is_geom1_gives_the_same_answer():
    frame = [-Z, X, np.cross(-Z, X)]                        # normal from the wheel (geom 1) down to the ground (geom 2)
    out = _run([(W1L, 0, frame, [500.0, -200.0, 0.0], 1.0)])   # force on the ground = minus the force on the wheel
    assert out["trailer1/wheel_normal_l_N"] == 500.0
    assert out["trailer1/wheel_long_l_N"] == 200.0 and out["trailer1/wheel_util_l"] == 0.4


def test_sideways_force_and_the_friction_limit():
    frame = [Z, X, np.cross(Z, X)]                          # tangent 2 = +y = the trailer's left
    out = _run([(0, W1L, frame, [400.0, 0.0, 400.0], 1.0)])
    assert out["trailer1/wheel_lat_l_N"] == 400.0 and out["trailer1/wheel_long_l_N"] == 0.0
    assert out["trailer1/wheel_util_l"] == 1.0              # at the limit: slipping


def test_two_contacts_add_and_other_wheels_and_no_contact_are_zero():
    frame = [Z, X, np.cross(Z, X)]
    out = _run([(0, W1L, frame, [300.0, 50.0, 0.0], 1.0), (0, W1L, frame, [300.0, 50.0, 0.0], 1.0)])
    assert out["trailer1/wheel_normal_l_N"] == 600.0 and out["trailer1/wheel_long_l_N"] == 100.0
    for k in ("normal", "long", "lat", "mu", "util"):
        assert out[f"trailer1/wheel_{k}_r_N" if k in ("normal", "long", "lat") else f"trailer1/wheel_{k}_r"] == 0.0
    assert out["trailer2/wheel_util_l"] == 0.0
    assert _run([])["trailer1/wheel_util_l"] == 0.0


def test_wheel_mark_geoms_and_other_bodies_are_ignored():
    frame = [Z, X, np.cross(Z, X)]
    out = _run([(0, 3, frame, [999.0, 999.0, 0.0], 1.0)])      # geom 3 belongs to no wheel
    assert all(v == 0.0 for v in out.values())


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print(f"PASS {name}")
            except Exception as exc:                        # noqa: BLE001
                failed += 1; print(f"FAIL {name}: {exc!r}")
    sys.exit(1 if failed else 0)
