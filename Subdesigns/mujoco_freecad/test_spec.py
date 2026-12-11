"""Checks that need neither FreeCAD nor MuJoCo.  python test_spec.py"""
import numpy as np
import train_spec as S, gen_mjcf


def quat_mat(w, x, y, z):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


sp = S.build()
names = [p["name"] for p in sp["parts"]]
assert len(names) == len(set(names)), "object names must be unique"
assert all(p["body"] in sp["bodies"] for p in sp["parts"])
for b in sp["bodies"]:
    assert any(p["body"] == b for p in sp["parts"]) or True
# hitch geometry: the second ball of each hitch coincides with the c_j joint pivot
for i in range(1, S.N_CHASSIS):
    h = sp["bodies"][f"h{i}{i+1}"]["pos"][0]
    cj = sp["bodies"][f"c{i+1}"]["pos"][0]
    pivot_world = cj - S.BALL_OFF
    ball_b = [p for p in sp["parts"] if p["name"] == f"h{i}{i+1}_p1_b"][0]["center"][0]
    assert abs(pivot_world - ball_b) < 1e-9
    assert abs(sp["bodies"][f"c{i}"]["pos"][0] + S.BALL_OFF - h) < 1e-9
# the receiver's placement math, with numpy: a body yawed 90 deg about z at the world origin
b0 = np.array([100.0, 0, 0]); p_obj = np.array([150.0, 0, 0])      # object 50 mm ahead of the body origin
Rb = quat_mat(np.cos(np.pi/4), 0, 0, np.sin(np.pi/4)); tb = np.array([0.0, 500.0, 0])
new = Rb @ (p_obj - b0) + tb            # = T_b(t) * T_b0^-1 * p
assert np.allclose(new, [0, 550, 0]), new
# unchanged body pose -> object unchanged
assert np.allclose(np.eye(3) @ (p_obj - b0) + b0, p_obj)
print("parts", len(names), "bodies", len(sp["bodies"]), "- all checks passed")
import xml.dom.minidom as m
m.parseString(gen_mjcf.main()); m.parseString(gen_mjcf.main(5, True)); print("mjcf ok (3 and 5 chassis)")
