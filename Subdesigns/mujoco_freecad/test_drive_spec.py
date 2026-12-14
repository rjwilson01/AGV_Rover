"""Checks for drive_spec.py that need neither FreeCAD nor MuJoCo.  python test_drive_spec.py"""
import math
import drive_spec as D

parts = D.build()
names = [p["name"] for p in parts]
assert len(names) == len(set(names)), "object names must be unique"
assert all(p["kind"] in ("box", "cyl", "tube", "prism") for p in parts)
by = {p["name"]: p for p in parts}


def pt_rect(px, pz, x0, x1, z0, z1):
    return math.hypot(max(x0 - px, 0, px - x1), max(z0 - pz, 0, pz - z1))


def run_points(n=400):
    runs, _, _ = D.chain_geometry()
    for (x1, z1), (x2, z2) in runs:
        for i in range(n + 1):
            t = i / n
            yield x1 + (x2 - x1) * t, z1 + (z2 - z1) * t


# chain against the cross member and the jack bracket (X-Z plane, band half thickness removed)
half = D.CHAIN_T / 2
cm = min(pt_rect(x, z, -D.CROSS_W / 2, D.CROSS_W / 2, D.FRAME_Z1 - D.CROSS_H, D.FRAME_Z1) - half for x, z in run_points())
jb = min(pt_rect(x, z, 0.0, 40.0, D.FRAME_Z1, D.FRAME_Z1 + 60.0) - half for x, z in run_points())
print("chain to cross member: %.1f mm, to jack bracket: %.1f mm, chain angle %.1f deg" % (cm, jb, D.chain_angle_deg()))
assert cm >= 5.0, "chain clips the cross member"
assert jb >= 5.0, "chain clips the jack bracket"

# axle sprocket against the cross member (it sits directly under it)
top = D.AXLE_Z + D.OD_AXLE / 2
gap = (D.FRAME_Z1 - D.CROSS_H) - top
print("axle sprocket top to cross member underside: %.1f mm" % gap)
assert gap >= 10.0

# both chain runs cross the plate plane inside the slot, with margin
plate = by["c1r_p13"]
(sc, ss) = plate["cuts"][0]
sx0, sx1 = sc[0] - ss[0] / 2, sc[0] + ss[0] / 2
runs, _, _ = D.chain_geometry()
for (x1, z1), (x2, z2) in runs:
    for z in (D.PLATE_Z0, D.PLATE_Z1):
        x = x1 + (z - z1) * (x2 - x1) / (z2 - z1)
        assert sx0 + half < x < sx1 - half, ("chain outside the slot", x, sx0, sx1)
print("chain slot x %.0f..%.0f (%.0f mm long), y %.0f wide" % (sx0, sx1, sx1 - sx0, ss[1]))

# chain plane: drive sprocket, axle sprocket and chain bands share Y
assert by["c1r_p17"]["center"][1] == by["c1rw_p7"]["center"][1] == D.SPR_Y

# plate sits clear of the cross member bracket: bracket is inside the plate notch
notch = plate["cuts"][-1]
assert notch[0][0] - notch[1][0] / 2 < 20.0 and notch[0][0] + notch[1][0] / 2 >= 80.0
# jack screw tip meets the pad face
jack = by["c1r_p20"]; pad = by["c1r_p22"]
tip = jack["center"][0] + jack["length"] / 2
face = pad["center"][0] - pad["size"][0] / 2
assert abs(tip - face) < 1e-6, (tip, face)

# wheel and bearing clearances along the axle (right side, Y)
fl_end = D.OUT_DP_Y[1] + D.FLANGE[1] + D.FLANGE_BODY[1]
hub0 = D.WHEEL_Y - D.HUB_L / 2
print("outer bearing end y=%.0f, hub starts y=%.0f (gap %.0f mm)" % (fl_end, hub0, hub0 - fl_end))
assert hub0 - fl_end > 3.0
assert D.AXLE_Y1 >= D.WHEEL_Y + D.HUB_L / 2
# gearbox shaft vs outboard bearing
assert D.SHAFT_Y1 >= D.BRG_Y + D.BRG["y"] / 2, "shaft must reach through the outboard bearing"

# left drive is the right drive turned 180 degrees about Z
for r in [p for p in parts if p["name"].startswith("c1r_")]:
    l = by[r["name"].replace("c1r_", "c1l_", 1)]
    assert abs(l["center"][0] + r["center"][0]) < 1e-9 and abs(l["center"][1] + r["center"][1]) < 1e-9
print(len(parts), "parts - all checks passed")
