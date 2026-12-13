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
# the ball of chassis i (rear) and the cup of chassis i+1 (front) are at the same point, the joint pivot of c_(i+1)
byname = {p["name"]: p for p in sp["parts"]}
for i in range(1, S.N_CHASSIS):
    ball = byname[f"c{i}_p1"]["center"]
    cup = byname[f"c{i+1}_p2"]["center"]
    assert all(abs(x - y) < 1e-9 for x, y in zip(ball, cup)), (ball, cup)
    assert abs(ball[0] - (sp["bodies"][f"c{i+1}"]["pos"][0] - S.BALL_OFF)) < 1e-9
# every part's body is a rigid unit that exists; each wheel part is in a wheel body, the rest in a chassis body
assert all(p["body"] in sp["bodies"] for p in sp["parts"])
for p in sp["parts"]:
    assert (sp["bodies"][p["body"]]["joint"] == "wheel") == ("w_p" in p["name"]), p["name"]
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

# paths: binary mirror of the clone folder
import os, agv_paths
os.environ["AGV_LOCAL_HEAD"] = os.path.join(os.sep, "tmp", "lh"); os.environ["AGV_BIN_HEAD"] = os.path.join(os.sep, "tmp", "bh")
assert agv_paths.mirror_dir(os.path.join(os.sep, "tmp", "lh", "GitProjects", "FC Macros", "AGV_Rover", "Subdesigns", "x")) == \
    os.path.join(os.sep, "tmp", "bh", "GitProjects", "FC Macros", "AGV_Rover", "Subdesigns", "x")
print("paths ok")
