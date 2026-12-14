# MuJoCo to FreeCAD link (test train)

Moving bodies in MuJoCo move the matching parts in a FreeCAD drawing, over UDP (port 9871; PlotJuggler telemetry stays on 9870).
Nothing here has been run in FreeCAD or MuJoCo yet (neither was available where it was written). `python test_spec.py` runs the checks that need neither.

## Files
- `train_spec.py`: single source of truth (parts, assemblies, bodies, positions). Edit `N_CHASSIS` or dimensions here.
- `gen_mjcf.py`: writes the MuJoCo model (`python gen_mjcf.py [n] [--gravity] > train.xml`). Zero gravity, no ground by default.
- `mujoco_sender.py`: add `--viewer` for the MuJoCo window, or `--passive` for no scripted motion (push bodies with Ctrl+right-drag in the viewer). Otherwise runs it, drives c1 along a curve (the rest follow through the ball joints, wheels spin), streams poses.
- `freecad_build_train.fcmacro`: builds the train in FreeCAD (set `SPEC_DIR` at the top).
- `freecad_receive.fcmacro`: run to start receiving, run again to stop.

## Test train: sa4, sa1, sa4, sa1, sa4
p1 ball (sphere, threaded hole), p2 cup (half sphere shell 2.5 mm), p3 rod (5 mm), p4 chassis box, p5 wheel, p6 tyre, p7 sprocket, p8 live axle, p9 bearing, p10 pillow block.
sa1 = p3 rod, p1 ball, p2 cup, p3 rod: the ball joint is in the middle of the drawbar. Rod + ball are fixed to the leading chassis, cup + rod to the following one (MuJoCo ball joint between the two chassis at the ball centre).
sa2 = p5 p6 p7 p8 (one rotating body). sa3 = sa2 + 2 x p9 + 2 x p10 (one per side). sa4 = p4 + 2 x sa3.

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

## Parts catalogue
See `PARTS.md` (P1 to P10, SA1 to SA4). `make parts` writes one .FCStd per part and sub-assembly, and a copy of the README, to the `parts` folder of the OneDrive mirror.

## Where files go
`agv_paths.py` keeps binaries out of git. `freecad_build_train.fcmacro` saves `train3.FCStd` to the OneDrive mirror of this folder:
`<OneDrive>\Documents\` + this folder's path below `<USERPROFILE>\LocalDocuments`
(for example `C:\OneDrive\Documents\GitProjects\AGV_Rover\Subdesigns\mujoco_freecad\train3.FCStd`). Nothing is tied to where the clone is, so moving it up a level under `LocalDocuments` works; the mirror folders are created as needed. Override with env vars `AGV_LOCAL_HEAD` and `AGV_BIN_HEAD`. `python agv_paths.py` prints the target path.

## Sub-assemblies are defined once
`train_spec.py` has one function per sub-assembly (`sa1`, `sa2`, `sa3`, `sa4`), each returning its parts in its own local frame (with the labels of the sub-assemblies they sit in). `build()` places instances of them to make the train, and `sa_local()` returns the same definitions for the SA files, so a change to a sub-assembly shows up in both. Add a part to a sub-assembly by editing its function only.

## Make and the junction
`make parts` creates (once) a directory junction `Subdesigns/mujoco_freecad/_binary` pointing at the OneDrive mirror folder (git-ignored; `python agv_paths.py --link` does it by hand), so make sees the binaries by relative paths with no spaces. All part and sub-assembly files are rebuilt together when `train_spec.py`, `fc_shapes.py`, `agv_paths.py` or the macro is newer than `_binary/parts/README.md` (written last, so it is the marker). `make -B parts` forces it; deleting the `parts` folder or its README.md also triggers it. An existing file is saved as `.FCStd.old` before being replaced. There are no hash files.

## Rigid sub-assemblies (type A)
Every linkable unit is rigid; articulation is only between units, which is what MuJoCo joints are.
- SA4 chassis body = P4 + 2 x SA3 (axle supports: 2 bearings, 2 pillow blocks) + SA1R (rear drawbar half: rod + ball) + SA1F (front half: cup + rod). One MuJoCo body per chassis (`c1`, `c2` ...).
- SA2 wheel assembly = wheel, tyre, sprocket, axle. One MuJoCo body per wheel (`c1lw`, `c1rw` ...), spinning about the chassis.
- The old SA1 (whole drawbar) is articulated at its ball joint, so it is split into SA1R and SA1F; the ball joint between two chassis is the MuJoCo ball joint. Every chassis has both halves (the first and last carry one unused half). Wheels use a 180 degree turn for the left side, not a mirror.
- Fairlead and cable are not part of type A.

## Mass
BOM items carry mass rules (`bom.ITEMS[...]["mass"]`): steel density for solid steel shapes, placeholder kg for bought items, kg per metre for the 4080 rails. `masses.py` turns these into mass, centre of mass and inertia per rigid body, and `gen_mjcf.py` writes them as MuJoCo `<inertial>`, so the drawn shapes no longer set the mass. `python masses.py` prints the table (also appended to BOM.md). Undrawn items (batteries, motors, electronics) are not included yet.

## Drive layout (frame, sliding motor plates, jack screws, chain, axles)
A separate model from the type A train above, for working out orientations and clearances. `drive_spec.py` is its single source of dimensions (all placeholders except datasheet sizes); `freecad_build_drive.fcmacro` (or `make drive`) builds `DRIVE_layout.FCStd` in the OneDrive mirror (`_binary/drive/`); `python test_drive_spec.py` checks clearances without FreeCAD. Not animated and not in the MuJoCo model, BOM or mass tables yet. UNTESTED in FreeCAD.

- Frame `c1`: four edge 4080 rails (80 dimension vertical, P11) and one central 4080 (80 horizontal, P12) directly above the axle line.
- Two independent drives, point-symmetric (the left one is the right one turned 180 degrees about Z): `c1r` plate on the +X half, shaft pointing +Y; `c1l` on the -X half, shaft pointing -Y. Axle assemblies `c1rw` / `c1lw`.
- Chain plane = X-Z plane at Y = `SPR_Y`. The chain descends from the drive sprocket (on the plate) to the axle sprocket under the cross member.
- Jack screws (P20) sit on a bracket on the cross member, in line with the chain slot, and push a pressure pad on the plate away from the axle line. The chain pull is taken by the screws in compression; the slotted T-nut bolts only clamp.
- Parts P11 to P28 are listed in `drive_spec.PARTS`. P5 to P8 (wheel, tyre, sprocket, axle) reuse the train numbers.

Findings from the placeholder dimensions (run the test to see current values):
- Chain 08B-1 (pitch 12.7), 18T on the gearbox and 36T on the axle (2:1, 40:1 overall with the 20:1 gearbox); pitch diameters 73.1 and 145.7 mm. At the 350 mm drive-sprocket position the centre distance is about 411 mm, which is 92 links (even), with the plate setting about 1 to 2 mm either way.
- The upper chain run passes the lower corner of the cross member. At `FRAME_Z0 = 230` and the drive sprocket 350 mm from the axle line it clears by about 11 mm; at 250 and 250 mm it clips. Raising the frame or moving the sprocket out helps; raising the frame also raises the centre of mass.
- The chain slot is long (see the test output) because the runs cross the plate plane far apart. It weakens the plate; a lower shaft height or a steeper chain shortens it.
- Chain tension (and the gearbox shaft's radial load) is the wheel torque over the 36T pitch radius, so it does not depend on the drive sprocket's tooth count: about 770 N typical and about 1080 N hard against the 1000 N rating, hence the outboard bearing.
- The outer bearing sits on a drop plate whose normal is the axle direction, so it has to be a flange unit. The inner bearing is a pillow block on a drop plate hung from the cross member, where a pillow block fits.
- The EG34-G20 mounts by its output flange, so the model has a vertical upstand (P16) on the plate. Its 4 flange bolts are not drawn.
- The gearbox output shaft is only 40 mm, so P18 is a longer shaft reaching through the outboard bearing. A coupled extension or custom shaft is needed.
- Not modelled: gearbox and motor shaft detail, T-nuts, chain tensioning travel limits, fasteners, bearing bores in the drop plates.
