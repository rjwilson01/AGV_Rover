"""Checks the simulation to FreeCAD pose math and body mapping (numpy only, no MuJoCo or FreeCAD).  python test_freecad_link.py"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
import freecad_link as L
import train_spec as S

REAR, BALL = S.REAR_OFF * 1e-3, S.BALL_OFF * 1e-3


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def train(n, sim_poses, spins=None):
    """Build the input of train_poses for n chassis; sim_poses[i] = (R, p) of chassis i now (start: identity at spaced points).  spins: wheel angle per chassis."""
    spec = S.build(n)["bodies"]
    b = {}
    for i in range(1, n + 1):
        R, p = sim_poses[i - 1]
        p0 = np.array([-3.0 * (i - 1), 0, 0.15])               # the simulation's own spacing, nothing like FreeCAD's
        b[f"c{i}"] = dict(pos0=np.array(spec[f"c{i}"]["pos"]) * 1e-3, R0=np.eye(3), p0=p0, R=R, p=p, parent=None)
        for side, sy in (("l", 1), ("r", -1)):
            wp0 = p0 + [0, sy * 0.25, 0]
            a = (spins or [0] * n)[i - 1]
            b[f"c{i}{side}w"] = dict(pos0=np.array(spec[f"c{i}{side}w"]["pos"]) * 1e-3, R0=np.eye(3), p0=wp0,
                                      R=R @ Ry(a), p=p + R @ [0, sy * 0.25, 0], parent=f"c{i}")
    return b


# mapping covers exactly the MuJoCo bodies of the FreeCAD train, for any chassis count
for n in (1, 2, 3, 5):
    assert set(L.body_map(n).values()) == set(S.build(n)["bodies"]), n
# no motion: everything at its FreeCAD build pose
n = 3
rest = [(np.eye(3), np.array([-3.0 * i, 0, 0.15])) for i in range(n)]
out = L.train_poses(train(n, rest), REAR, BALL)
for name, (pos, q) in out.items():
    assert np.allclose(pos, np.array(S.build(n)["bodies"][name]["pos"]) * 1e-3), name
    assert np.allclose(quat_to_mat(q), np.eye(3)), name
# the sim leads in +X, FreeCAD in -X: the lead chassis driving 1 m ahead in the sim goes 1 m along -X in FreeCAD
mv = [(np.eye(3), np.array([-3.0 * i + 1.0, 0, 0.15])) for i in range(n)]
out2 = L.train_poses(train(n, mv), REAR, BALL)
assert np.allclose(out2["c1"][0] - out["c1"][0], [-1.0, 0, 0])
# a bent train (each chassis yawed differently): every hitch closes, ball of chassis i = cup of chassis i+1, in FreeCAD's own geometry
bent = [(Rz(0.0), np.array([0, 0, 0.15])), (Rz(0.5), np.array([-3.0, 0, 0.15])), (Rz(-0.4), np.array([-6.0, 1, 0.15]))]
o = L.train_poses(train(n, bent), REAR, BALL)
R = {k: quat_to_mat(v[1]) for k, v in o.items()}
for i in (1, 2):
    ball = o[f"c{i}"][0] + R[f"c{i}"] @ [REAR, 0, 0]
    cup = o[f"c{i+1}"][0] + R[f"c{i+1}"] @ [-BALL, 0, 0]
    assert np.allclose(ball, cup), (i, ball, cup)
# the rotation is the simulation's yaw, in the same sense (left turn is a left turn)
assert np.allclose(R["c2"], Rz(0.5))
# a wheel stays on its chassis at FreeCAD's offset and its spin is about the axle (y through the wheel centre) in the chassis frame
spun = L.train_poses(train(n, bent, spins=[0.0, 1.0, 0.0]), REAR, BALL)
w0, w1 = o["c2lw"], spun["c2lw"]
assert np.allclose(w0[0], w1[0])                                         # spinning does not move the wheel centre
assert np.allclose(quat_to_mat(w1[1]), R["c2"] @ Ry(-1.0))             # sim rotation +a about y is -a about FreeCAD's y (frame turned 180 about z)
c = np.array(S.build(n)["bodies"]["c2"]["pos"]) * 1e-3
wb = np.array(S.build(n)["bodies"]["c2lw"]["pos"]) * 1e-3
assert np.allclose(w0[0], o["c2"][0] + R["c2"] @ (wb - c))
print("freecad_link math ok")
