# Parts and sub-assemblies

Test train for the MuJoCo to FreeCAD link. Strength of materials and assembly fits are ignored. P = part, SA = sub-assembly.

## Parts

- **P1** (ball): One ball joint, drawn as a sphere with a threaded hole.
- **P2** (cup): Cup for the ball: a half sphere, slightly more than 2 mm thick, wrapped around the ball, with a threaded hole.
- **P3** (rod): 5 mm rod with threaded ends: the drawbar. (Threads are not drawn; the rod is plain.)
- **P4** (chassis): Chassis: a rectangular prism with threaded holes as required.
- **P5** (wheel): Wheel.
- **P6** (tyre): Tyre.
- **P7** (sprocket): Sprocket.
- **P8** (axle): Live axle.
- **P9** (bearing): Bearing.
- **P10** (pillowblock): Pillow block.

## Sub-assemblies

- **SA1R** (drawbar_rear): SA1R = P3, P1. Rear drawbar half: rod and ball, bolted to the chassis. With SA1F it makes the SA1 drawbar; the ball joint in the middle is the articulation between chassis.
- **SA1F** (drawbar_front): SA1F = P2, P3. Front drawbar half: cup and rod, bolted to the chassis.
- **SA2** (wheel_assembly): SA2 = P5, P6, P7, P8. Wheel, tyre, sprocket and live axle; one rotating rigid body.
- **SA3** (axle_support): SA3 = 2 x P9, 2 x P10. One side's two bearings and two pillow blocks, fixed to the chassis.
- **SA4** (chassis_assembly): SA4 = P4, 2 x SA3, SA1R, SA1F. The rigid chassis body (type A: drawbar halves bolted on).

Train (default, N_CHASSIS = 3): SA4 chassis x 3 (each with SA1R, SA1F, 2 x SA3) and 2 x SA2 wheel per chassis. Articulation (MuJoCo joints) is between SA4 chassis (ball joint in the drawbar) and between SA4 and SA2 (wheel spin). The original SA1 drawbar is split into SA1R + SA1F so every unit is rigid.

## Placeholder sizes (mm), all editable in train_spec.py

- Chassis P4 600 x 400 x 70; chassis spacing 1080; M5 holes (tap drill 4.2) 10 deep.
- Ball P1 30 dia; cup P2 2.5 thick; rod P3 5 dia.
- Wheel P5 270 dia x 60; tyre P6 300 OD x 270 ID x 60; sprocket P7 100 dia x 10; axle P8 25 dia x 200; bearing P9 52 OD x 25 ID x 40; pillow block P10 60 x 40 x 60.
- Chassis count in the test train: 3. Wheel rolling radius 150.

## Files

One .FCStd per part and per sub-assembly (named like `P1_ball.FCStd`, `SA3_axle_assembly.FCStd`) is made by `freecad_build_parts.fcmacro`. Each file has its part at its own origin (assemblies at the origin given by the assembly's own datum: SA1 ball centre, SA2 wheel centre, SA3 axle at chassis centre line, SA4 chassis centre). Parts inside a sub-assembly are copies, not links.
