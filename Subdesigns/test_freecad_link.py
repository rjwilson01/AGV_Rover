"""Checks the simulation to FreeCAD pose math and body mapping (numpy only, no MuJoCo or FreeCAD).  python test_freecad_link.py"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
import freecad_link as L
import train_spec as S


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


# mapping covers exactly the MuJoCo bodies of the FreeCAD train, for any chassis count
for n in (1, 2, 3, 5):
    assert set(L.body_map(n).values()) == set(S.build(n)["bodies"]), n
# no motion -> the body sits at its build pose
R0, p0 = Rz(0.3), np.array([1.0, 2.0, 0.15])
pos, q, _ = L.freecad_pose(R0, p0, R0, p0, [0.5, 0.0, 0.27])
assert np.allclose(pos, [0.5, 0.0, 0.27]) and np.allclose(quat_to_mat(q), np.eye(3))
# the sim leads in +X, FreeCAD in -X: 1 m forward in the sim is 1 m along -X in FreeCAD
pos, q, _ = L.freecad_pose(np.eye(3), np.zeros(3), np.eye(3), np.array([1.0, 0, 0]), [0, 0, 0.27])
assert np.allclose(pos, [-1.0, 0, 0.27])
# a left turn (yaw +90 about the sim's z, vehicle on the +x axis going +y) stays a left turn in FreeCAD: same sense of rotation about z
pos, q, _ = L.freecad_pose(np.eye(3), np.zeros(3), Rz(np.pi / 2), np.zeros(3), [0, 0, 0])
assert np.allclose(quat_to_mat(q), Rz(np.pi / 2))
# a chassis that turns on the spot turns about its own origin: the FreeCAD body does not swing about the world origin
pos, q, Rf = L.freecad_pose(np.eye(3), np.array([5.0, 7.0, 0.1]), Rz(1.0), np.array([5.0, 7.0, 0.1]), [2.0, 0.0, 0.27])
assert np.allclose(pos, [2.0, 0.0, 0.27]) and np.allclose(Rf, Rz(1.0))
# moved and turned: origin moves by the sim displacement turned 180 about z, rotation is the sim's about z
R, p = Rz(0.7), np.array([3.0, -1.0, 0.0])
pos, q, Rf = L.freecad_pose(R0, p0, R, p, [0.5, 0.0, 0.27])
assert np.allclose(pos, np.array([0.5, 0.0, 0.27]) + np.diag([-1.0, -1, 1]) @ (p - p0))
assert np.allclose(quat_to_mat(q), Rf) and np.allclose(Rf, Rz(0.7 - 0.3))
# a wheel stays on its chassis at FreeCAD's own offset, whatever the chassis does
cpos, cRf = np.array([1.0, 2.0, 0.27]), Rz(np.pi / 2)
w = L.attach(cpos, cRf, [0.0, 0.0, 0.27], [0.0, 0.335, 0.15])       # wheel 0.335 to the +y of the chassis, 0.12 lower
assert np.allclose(w, cpos + cRf @ [0.0, 0.335, -0.12])
print("freecad_link math ok")
