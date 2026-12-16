"""Checks that need neither FreeCAD nor MuJoCo.  python test_spec.py"""
import math, os
import numpy as np
import train_spec as S, gen_mjcf, masses, bom, agv_paths


def quat_mat(w, x, y, z):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z+y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


sp = S.build()
names = [p["name"] for p in sp["parts"]]
assert len(names) == len(set(names)), "object names must be unique"
assert all(p["body"] in sp["bodies"] for p in sp["parts"])
assert all(S.part_id(p) for p in sp["parts"]), "every part carries a part id"
byname = {p["name"]: p for p in sp["parts"]}
# the ball of chassis i (rear) and the cup of chassis i+1 (front) are at the same point, the joint pivot of c_(i+1)
for i in range(1, S.N_CHASSIS):
    ball, cup = byname[f"c{i}_p1"]["center"], byname[f"c{i+1}_p2"]["center"]
    assert all(abs(x - y) < 1e-9 for x, y in zip(ball, cup)), (ball, cup)
    assert abs(ball[0] - (sp["bodies"][f"c{i+1}"]["pos"][0] - S.BALL_OFF)) < 1e-9
# wheel parts are in wheel bodies, the rest in chassis bodies
for p in sp["parts"]:
    assert (sp["bodies"][p["body"]]["joint"] == "wheel") == (S.part_id(p) in ("P5", "P6", "P7", "P8", "P26")), p["name"]
# left is right turned 180 deg about z: each part id has one shape whatever its instance
ref = {}
for p in sp["parts"]:
    pid = S.part_id(p)
    # a turned part has the same size, hole and cut counts
    key = (p["kind"], tuple(sorted(round(v, 3) for v in p.get("size", ()))), len(p["holes"]), len(p["cuts"]), p.get("dia"), p.get("od"), p.get("length"))
    if pid in ("P3", "P9"):
        continue   # P9 is the same insert at two sites
    ref.setdefault(pid, key)
    assert ref[pid] == key, (pid, ref[pid], key)
# one rod length (P3) and pitch consistent
assert abs(S.PITCH - (S.REAR_OFF + S.BALL_OFF)) < 1e-9
r = [p for p in sp["parts"] if S.part_id(p) == "P3"]
assert len({p["length"] for p in r}) == 1
# --- drive clearances (world mm) ---
runs, (ca, ra), (cd, rd) = S.chain_geometry()
chain_z_top = max(z for r_ in runs for (_, z) in r_) + S.CHAIN_T / 2
assert abs(S.D_DRIVE - 73.1) < 0.2 and abs(S.D_AXLE - 145.7) < 0.2 and abs(S.OD_AXLE - 152.8) < 0.2
# chain vs the cross member (it spans x +-40 about the axle line, underside at FRAME_Z1 - CROSS_H)
under = S.FRAME_Z1 - S.CROSS_H
def run_z_at(run, x):
    (x1, z1), (x2, z2) = run
    return z1 + (x - x1) * (z2 - z1) / (x2 - x1)
top_at_cross = max(run_z_at(r_, S.CROSS_W / 2) for r_ in runs) + S.CHAIN_T / 2
assert under - top_at_cross >= 5, ("chain vs cross member", under - top_at_cross)
# axle sprocket top vs cross member underside
assert under - (S.AXLE_Z + S.OD_AXLE / 2) >= 10, "axle sprocket vs cross member"
# chain inside its slot in the plate (slot x range from the plate cut)
plate = byname["c1rm_p13"]
slot = plate["cuts"][0]
sx0, sx1 = slot[0][0] - slot[1][0] / 2, slot[0][0] + slot[1][0] / 2
for r_ in runs:
    for z in (S.PLATE_Z0, S.PLATE_Z1):
        x = r_[0][0] + (z - r_[0][1]) * (r_[1][0] - r_[0][0]) / (r_[1][1] - r_[0][1])
        assert sx0 < x - S.CHAIN_T / 2 and x + S.CHAIN_T / 2 < sx1, ("chain in slot", x, sx0, sx1)
# chain y inside the slot width, and the jack in line with the chain slot
sy0, sy1 = slot[0][1] - slot[1][1] / 2, slot[0][1] + slot[1][1] / 2
assert sy0 < S.SPR_Y - S.CHAIN_W / 2 and S.SPR_Y + S.CHAIN_W / 2 < sy1
jack, pad = byname["c1rm_p20"], byname["c1rm_p22"]
assert abs(jack["center"][1] - S.SPR_Y) < 1e-9 and abs(pad["center"][1] - S.SPR_Y) < 1e-9
assert abs((jack["center"][0] + jack["length"] / 2) - (pad["center"][0] - pad["size"][0] / 2)) < 1e-9, "jack tip on pad face"
# hub vs bearing gap, shaft through the outboard bearing
hub, brg = byname["c1rw_p26"], byname["c1r_p9_1"]
hub_in = hub["center"][1] - S.HUB_L / 2
brg_out = brg["center"][1] + S.BEARING_W / 2
assert hub_in - brg_out > 3, (hub_in, brg_out)
sh, ob = byname["c1rm_p18"], byname["c1rm_p19"]
assert sh["center"][1] + sh["length"] / 2 > ob["center"][1] + ob["size"][1] / 2, "shaft passes the outboard bearing"
# chain length is sensible
n = S.chain_length_links()
assert 60 < n < 110, n
# rods go from the ball and cup to the chassis rails
assert S.ROD_L > 0 and S.BALL_OFF > S.CUP_T
# MuJoCo and FreeCAD are in sync: every body is one rigid sub-assembly instance (or several fixed to it), every FreeCAD link
# names an existing body, and the parts of a body are exactly the parts of its linked sub-assemblies
inst = sp["instances"]
assert {i["body"] for i in inst} == set(sp["bodies"]), "every MuJoCo body has a FreeCAD link and vice versa"
assert len({i["name"] for i in inst}) == len(inst)
for b in sp["bodies"]:
    from_links = sorted(x for i in inst if i["body"] == b for x in S.sa_part_ids_local(i["sid"], own_body=(i["sid"] in S.OWN_BODY)))
    from_parts = sorted(S.part_id(p) for p in sp["parts"] if p["body"] == b)
    assert from_links == from_parts, (b, from_links, from_parts)
import xml.etree.ElementTree as ET
mj = ET.fromstring(gen_mjcf.main())
mj_bodies = {e.get("name") for e in mj.iter("body")}
assert mj_bodies == set(sp["bodies"]), (mj_bodies ^ set(sp["bodies"]))
assert len(list(mj.iter("geom"))) < 10 * S.N_CHASSIS, "MuJoCo carries only the few geoms needed, FreeCAD has the parts"
# mass, bom
t = masses.body_table()
assert all(v["mass"] > 0 for v in t.values())
rows = bom.rows_from_spec()
assert not [r for r in rows if r["status"] == "unclassified"]
q = {r["id"]: r["qty"] for r in rows}
assert q["P4"] == 2 * S.N_CHASSIS and q["P12"] == S.N_CHASSIS and q["P13"] == 2 * S.N_CHASSIS and q["P5"] == q["P6"] == 2 * S.N_CHASSIS
assert q["X19"] == 6 * q["P13"] and q["X10"] == 4 * (q["P10"] + q["P24"])
# composition: sub-assembly contents
assert S.sa_part_ids("SA6").count("P24") == 2 and S.sa_part_ids("SA6").count("P9") == 4
ids6 = S.sa_part_ids("SA6")
assert sorted(set(ids6), key=lambda s: int(s[1:])) == [p[0] for p in S.PARTS], "SA6 uses every part"
# the receiver's placement math, with numpy: a body yawed 90 deg about z
b0 = np.array([100.0, 0, 0]); p_obj = np.array([150.0, 0, 0])
Rb = quat_mat(np.cos(np.pi/4), 0, 0, np.sin(np.pi/4)); tb = np.array([0.0, 500.0, 0])
assert np.allclose(Rb @ (p_obj - b0) + tb, [0, 550, 0])
print("parts", len(names), "bodies", len(sp["bodies"]), "- all checks passed")
import xml.dom.minidom as m
m.parseString(gen_mjcf.main()); m.parseString(gen_mjcf.main(5, True)); print("mjcf ok (3 and 5 chassis)")
# PARTS.md is current
here = os.path.dirname(os.path.abspath(__file__))
assert open(os.path.join(here, "PARTS.md"), encoding="utf-8").read().strip() == S.parts_markdown().strip(), "PARTS.md is stale: python train_spec.py --parts"
# paths: binary mirror of the clone folder, no links involved
os.environ["AGV_LOCAL_HEAD"] = os.path.join(os.sep, "tmp", "lh"); os.environ["AGV_BIN_HEAD"] = os.path.join(os.sep, "tmp", "bh")
assert agv_paths.mirror_dir(os.path.join(os.sep, "tmp", "lh", "GitProjects", "AGV_Rover", "Subdesigns")) == \
    os.path.join(os.sep, "tmp", "bh", "GitProjects", "AGV_Rover", "Subdesigns")
print("paths ok")
