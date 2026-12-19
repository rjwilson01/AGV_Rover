# MuJoCo to FreeCAD link (test train)

Moving bodies in MuJoCo move the matching parts in a FreeCAD drawing, over UDP (port 9871; PlotJuggler telemetry stays on 9870).
Nothing here has been run in FreeCAD or MuJoCo yet. `python test_spec.py` runs the checks that need neither, and `python test_macros.py` runs the FreeCAD macros against a fake FreeCAD (catches Python errors only).

These files were the `mujoco_freecad` folder and now sit directly in `Subdesigns/`. `PARTS.md` is the catalogue of parts (P) and sub-assemblies (SA).

## Files
- `train_spec.py`: single source of truth. `python train_spec.py --parts` rewrites `PARTS.md`.
- `gen_mjcf.py`: MuJoCo model (`python gen_mjcf.py [n] [--gravity] -o mjmodel.xml`).
- `animate.py`: run inside FreeCAD by `freecad_link.py` (`--freecad` on `make view` and the run goals): builds the train and starts the pose receiver.
- `freecad_build_part.fcmacro` (run once per file by make, id in `AGV_PART`; `make_deps.py` writes `parts.d`, the dependencies): one `Pn_name.FCStd` per part and one `SAn_name.FCStd` per sub-assembly (an `App::Part` of `App::Link` objects to the part and sub-assembly files it contains).
- `freecad_build_train.fcmacro`: the train as `App::Link` objects to the SA files (run the parts macro first); updates in place so hand-made work survives.
- `freecad_receive.fcmacro`, `freecad_export_bom.fcmacro`, `freecad_tag_selection.fcmacro`; `bom.py`, `masses.py`.

## Sub-assemblies
SA1R/SA1F drawbar halves, SA2 axle assembly (rim, tyre, hub, axle, sprocket; spins; twice), SA3 axle support (drop plates, bearings; twice), SA4 chassis (4080 frame + 2 x SA3, SA1R, SA1F), SA5 motor mount (plate, jack screw, motor, gearbox, shaft, sprocket, bearing, chain; twice), SA6 powered chassis (SA4 + 2 x SA5 + 2 x SA2). All are rigid except SA6; the train links SA4, SA5 and SA2 directly so each moves with its MuJoCo body. Left = right turned 180 degrees about Z, never mirrored. Each is defined once in `train_spec.py`.

## Where files go
Binaries (`.FCStd`) stay out of git, in the OneDrive mirror of this folder computed by `agv_paths.py` from the clone path (e.g. `C:\OneDrive\Documents\GitProjects\AGV_Rover\Subdesigns\parts\`). No junction or link is used and nothing reads the `.lnk` shortcuts (people only). Override with `AGV_LOCAL_HEAD` / `AGV_BIN_HEAD`; `python agv_paths.py --dir` prints the folder.

## Make
`make parts` runs the checks then rebuilds all part and SA files when the spec, shapes, paths or macro are newer than `parts/README.md` in the mirror; `make -B parts` forces it (old files kept as `.FCStd.old`). `make train` builds `train3.FCStd`; `make bom` counts the BOM.

## Naming (works for any number of chassis and repeated parts)
- Chassis `c1..cN`, front to back. Side `l` = -Y (forward is -X), `r` = +Y.
- Rigid bodies (what MuJoCo moves): `c1` (sa4 frame, p4, p9, p10, hitch balls), `c1lw` / `c1rw` (sa2, spins), (no body for sa1: its parts move with c1 and c2).
- FreeCAD objects: `<assembly>_<part>[_index]`: `c2_p4`, `c2l_p10_1`, `c2lw_p6`, `h12_p3_a`, `h12_p2`. Unique names, so any number of identical parts.
- Each FreeCAD object has properties `MjBody` (the body that moves it) and `MjBodyPlacement0` (that body's build pose). The receiver uses nothing else.
- Packet: `{"v":1,"t":s,"n":seq,"b":{"c1":[x,y,z,qw,qx,qy,qz],...}}`, metres, MuJoCo quaternion order, world frame = build frame. The macro does mm and quaternion order.
- Placement rule: new = T_body(t) * T_body0^-1 * P_object_build. The drawing origin does not need to match the MuJoCo body frame.

## Things to know
- Objects must not be driven by Assembly joints; plain `Part::Feature` objects are used.
- Hitch ball joints here have a 40 degree limit and no pitch lock (the real hitch fixes pitch). With `--gravity` the train will not stand on its own, so use the zero-gravity default for the link test.
- Next: map the real hitch concept B joints (yaw, pitch, brace) into the same scheme.

## Mass
BOM items carry mass rules (`bom.ITEMS[...]["mass"]`): steel density for solid steel shapes, placeholder kg for bought items, kg per metre for the 4080 rails. `masses.py` turns these into mass, centre of mass and inertia per rigid body, and `gen_mjcf.py` writes them as MuJoCo `<inertial>`, so the drawn shapes no longer set the mass. `python masses.py` prints the table (also appended to BOM.md). Undrawn items (batteries, motors, electronics) are not included yet.

## Drive layout notes
The drive is part of the train model (SA2 to SA6); `test_spec.py` checks the clearances. Chain plane = X-Z plane at Y = `SPR_Y`.

Findings from the placeholder dimensions (run the test to see current values):
- Chain 08B-1 (pitch 12.7), 18T on the gearbox and 36T on the axle (2:1, 40:1 overall with the 20:1 gearbox); pitch diameters 73.1 and 145.7 mm. At the 350 mm drive-sprocket position the centre distance is about 411 mm, which is 92 links (even), with the plate setting about 1 to 2 mm either way.
- The upper chain run passes the lower corner of the cross member. At `FRAME_Z0 = 230` and the drive sprocket 350 mm from the axle line it clears by about 11 mm; at 250 and 250 mm it clips. Raising the frame or moving the sprocket out helps; raising the frame also raises the centre of mass.
- The chain slot is long (see the test output) because the runs cross the plate plane far apart. It weakens the plate; a lower shaft height or a steeper chain shortens it.
- Chain tension (and the gearbox shaft's radial load) is the wheel torque over the 36T pitch radius, so it does not depend on the drive sprocket's tooth count: about 770 N typical and about 1080 N hard against the 1000 N rating, hence the outboard bearing.
- The outer bearing sits on a drop plate whose normal is the axle direction, so it has to be a flange unit. The inner bearing is a pillow block on a drop plate hung from the cross member, where a pillow block fits.
- The EG34-G20 mounts by its output flange, so the model has a vertical upstand (P16) on the plate. Its 4 flange bolts are not drawn.
- The gearbox output shaft is only 40 mm, so P18 is a longer shaft reaching through the outboard bearing. A coupled extension or custom shaft is needed.
- Not modelled: gearbox and motor shaft detail, T-nuts, chain tensioning travel limits, fasteners, bearing bores in the drop plates.

## FreeCAD and MuJoCo stay in sync
FreeCAD holds everything (every part, in sub-assembly files); MuJoCo holds only the articulated bodies. One MuJoCo body is one rigid sub-assembly instance (or several fixed together): `c1` is the SA4 chassis plus its two SA5 motor mounts, `c1lw` / `c1rw` are the SA2 axle assemblies. `train_spec.build()["instances"]` lists the FreeCAD links (`L_c1`, `L_c1lm`, `L_c1rm`, `L_c1lw`, `L_c1rw`) and the body each follows. `test_spec.py` checks both ways: every body has a link and every link names a body, and the parts of each body are exactly the parts of its linked sub-assemblies. The MuJoCo model carries masses from the BOM and only the frame, tyre and rim as geoms.

Running the animation: `make view` (the `--freecad` flag is on by default) starts FreeCAD with the train and streams the simulation's poses to it; the part files and the train document are real make targets (`make parts`, `make train`), so they are rebuilt only when stale. The old standalone `make animate` and `mujoco_sender.py` are gone: use `make view` with the config you want.

## Animating a real run (controller, physics windows, tests)
`main.py ... --freecad` (on by default in the `view` and `run_*` make targets; `make run_normal FCAD=` turns it off) starts FreeCAD with the train for the run's chassis count and streams the simulation's body motion to it (`freecad_link.py` in the repo root). Sim `trailer_<i>` moves FreeCAD body `c<i>` (chassis and motor mounts), sim `t<i>_l` / `t<i>_r` move `c<i>lw` / `c<i>rw` (axle assemblies). Only each body's displacement since the run started is sent, in FreeCAD's frame (the simulation's turned 180 degrees about Z), applied to that body's build pose, so the sliding drawbars of the simulation do not need to match the fixed drawbars of the FreeCAD train. There is one train document per chassis count (`train2.FCStd`, `train3.FCStd` ... in the OneDrive mirror); a test segment with a different count makes the receiver build and load the matching one. Run `make parts` first (the run targets do it when the part files are stale). `set AGV_FREECAD=<path>` if FreeCAD is not in `C:\Program Files\FreeCAD 1.1`. `python test_freecad_link.py` checks the pose math. UNTESTED in FreeCAD and MuJoCo.
