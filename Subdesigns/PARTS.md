# Parts and sub-assemblies

Test train for the MuJoCo to FreeCAD link. Strength of materials and assembly fits are ignored. P = part, SA = sub-assembly.

These files were the `mujoco_freecad` folder and now sit directly in `Subdesigns/`, so the notes that folder carried are here and in README.md. `train_spec.py` is the single source of every dimension; `gen_mjcf.py` makes the standalone MuJoCo model (used by the tests); the `freecad_*.fcmacro` macros build the FreeCAD files and receive the animation; `bom.py`, `masses.py` and `test_spec.py` are pure Python (no FreeCAD or MuJoCo needed).

## Parts

- **P1** (ball): One ball joint, drawn as a sphere with a threaded hole.
- **P2** (cup): Cup for the ball: a half sphere, slightly more than 2 mm thick, wrapped around the ball, with a threaded hole.
- **P3** (rod): 5 mm rod with threaded ends, 75 mm long: the drawbar. Used for both drawbar halves. (Threads are not drawn; the rod is plain.)
- **P4** (rail_long): Long chassis rail: 4080 section, 900 mm, 80 dimension vertical. Two per chassis.
- **P5** (rim): Wheel rim: 270 mm barrel with a web and a centre bore for the hub.
- **P6** (tyre): Tyre: 300 mm outside, 270 mm inside, 60 wide.
- **P7** (axle_sprocket): Axle sprocket, 36 teeth, 08B-1 chain (drawn at its outside diameter).
- **P8** (axle): Live axle, 25 mm keyed bright mild steel.
- **P9** (bearing): Bearing insert, 25 mm bore. With P24 it is the outer flange bearing, with P10 the inner pillow block.
- **P10** (pillowblock): Pillow block housing for the inner axle bearing, base on the inner drop plate (axis parallel to its base).
- **P11** (rail_end): End chassis rail: 4080 section, 400 mm, 80 dimension vertical, drawbar rod hole in both faces. Two per chassis.
- **P12** (cross_member): Central cross member: 4080 section, 400 mm, 80 dimension horizontal, directly above the axles.
- **P13** (motor_plate): Motor plate, slides on T-nuts into the 4080 frame: slotted bolt holes, chain slot, cut-out for the jack screw bracket.
- **P14** (motor): Motor JK86BLS125-X015, 85.8 square x 138.5 long (drawn as a box).
- **P15** (gearbox): Planetary gearbox EG34-G20, 20:1, 90 square x 132 long (drawn as a box); mounts by its output flange.
- **P16** (gearbox_upstand): Vertical plate that carries the gearbox output flange, bolted to the motor plate.
- **P17** (drive_sprocket): Drive sprocket, 18 teeth, 08B-1 chain, on the output shaft inside the plate's chain slot (drawn at its outside diameter).
- **P18** (output_shaft): Output shaft, 20 mm, from the gearbox upstand to past the outboard bearing (the gearbox shaft is only 40 mm, so an extension or custom shaft is needed).
- **P19** (outboard_bearing): Self-aligning outboard pillow block on the motor plate, beyond the drive sprocket.
- **P20** (jack_screw): M10 jack screw along x: carried by P21 on the central 4080, pushes the pressure pad on the motor plate.
- **P21** (jack_bracket): Bracket carrying the jack screw, bolted to the top of the central 4080 through the plate's cut-out.
- **P22** (pressure_pad): Pressure pad fixed to the motor plate, in line with the chain slot; the jack screw bears on it.
- **P23** (outer_drop_plate): Outer drop plate, bolted to the outside face of the long rail; carries the outer flange bearing.
- **P24** (flange_housing): Flange housing for the outer axle bearing (4-bolt flange, axis perpendicular to its mounting face).
- **P25** (inner_drop_plate): Inner drop plate, hung on the +x face of the central 4080; carries the inner pillow block.
- **P26** (hub): Wheel hub, keyed to the axle.
- **P27** (chain): Chain 08B-1, drawn as two straight runs in the chain plane (not articulated, not animated).
- **P28** (cable_post_up): Upper cable post: 40 square, stands on the top of the long rail at a chassis corner, 30 mm in from the side edge; the cable anchor is its tip, 250 mm above the frame top. Four per chassis.
- **P29** (cable_post_low): Lower cable post (descender): 40 square, hangs from the underside of the long rail at a chassis corner; the cable anchor is its tip, level with the axle. Keep its tip well above the ground on slopes. Four per chassis.

## Sub-assemblies

- **SA1R** (drawbar_rear): SA1R = P1, P3. Rear drawbar half: rod and ball, bolted to the chassis. With SA1F it makes the SA1 drawbar; the ball joint in the middle is the articulation between chassis.
- **SA1F** (drawbar_front): SA1F = P2, P3. Front drawbar half: cup and rod, bolted to the chassis.
- **SA2** (axle_assembly): SA2 = P5, P6, P26, P8, P7. Rim, tyre, hub, axle and axle sprocket; one rotating rigid body. Included twice per chassis (the left is the right turned 180 degrees about Z).
- **SA3** (axle_support): SA3 = P23, P24, 2 x P9, P25, P10. One side's axle bearings on their drop plates: outer flange bearing on a drop plate on the outside of the rail, inner pillow block on a drop plate hung from the central 4080. Fixed to the chassis; included twice (the left is the right turned).
- **SA4** (chassis_assembly): SA4 = 2 x P4, 2 x P11, P12, 4 x P28, 4 x P29, 2 x SA3, SA1R, SA1F. The rigid chassis body: 4080 frame (edge rails 80 vertical, central cross member 80 horizontal above the axles) carrying two axle supports and the two drawbar halves.
- **SA5** (motor_mount): SA5 = P13, P14, P15, P16, P18, P17, P19, P20, P21, P22, P27. Motor plate on T-nuts with jack screw tensioning, motor, gearbox, shaft, drive sprocket, outboard bearing and chain. Fixed to the chassis; included twice (the left is the right turned). The shaft, sprocket and chain are not animated.
- **SA6** (powered_chassis): SA6 = SA4, 2 x SA5, 2 x SA2. Top assembly of one powered chassis: SA4 chassis, two SA2 axle assemblies and two SA5 motor mounts. Not rigid (the axles spin); the train links the rigid units directly so each can move.

Train (default, N_CHASSIS = 3): per chassis one SA4, two SA5 and two SA2 (that is SA6 repeated 3 times), joined by the ball joints in the drawbars. Articulation (MuJoCo joints) is between chassis (ball joint in the drawbar) and between chassis and axle (wheel spin). The original SA1 drawbar is split into SA1R + SA1F so every unit is rigid.

## Placeholder sizes (mm), all editable in train_spec.py

- Chassis frame 900 x 650 x 80 of 4080 sections (rails 40 x 80, cross member 80 x 40); frame underside z 250; chassis spacing 1082.5; M5 holes (tap drill 4.2) 10 deep.
- Ball P1 30 dia; cup P2 2.5 thick; rod P3 5 dia x 75.
- Rim P5 270 dia x 127; tyre P6 300 OD x 270 ID x 127; hub P26 60 OD x 80; axle P8 25 dia x 413.5; sprockets 08B-1 18T (pitch dia 73.1) and 36T (145.7), chain plane at y = 135.
- Bearing insert P9 52 OD x 25 ID x 40; pillow block P10 70 x 40 x 60; flange housing P24 95 x 15 x 95; drop plates 10 thick.
- Motor plate 420 x 460 x 10 with 36 mm of travel; drive sprocket 350 from the axle line, chain angle 34 degrees, about 94 pitches of chain (use an even number of links).
- Chassis count in the test train: 3. Wheel rolling radius 150.

## Files

One .FCStd per part and per sub-assembly (named like `P1_ball.FCStd`, `SA3_axle_support.FCStd`) is made by `freecad_build_part.fcmacro` into the `parts` folder of the OneDrive mirror of this folder (see agv_paths.py). A part file holds the part at its own origin (its centre). A sub-assembly file holds an `App::Part` with `App::Link` objects to the part files and to the sub-assembly files it contains, so each part and each sub-assembly is drawn once and included wherever it is used (SA3, SA2 and SA5 twice, the left turned 180 degrees about Z). Every sub-assembly has its own datum: SA1R ball centre, SA1F cup centre, SA2 wheel centre, SA3 axle height on the chassis centre line, SA4, SA5 and SA6 the chassis centre.
