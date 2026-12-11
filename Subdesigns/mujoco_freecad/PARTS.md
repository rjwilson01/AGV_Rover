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

- **SA1** (drawbar): SA1 = P3, P1, P2, P3. Rod and ball on one chassis, cup and rod on the next: the ball joint is in the middle of the drawbar.
- **SA2** (wheel_assembly): SA2 = P5, P6, P7, P8. Wheel, tyre, sprocket and live axle; one rotating body.
- **SA3** (axle_assembly): SA3 = SA2, 2 x P9, 2 x P10. The wheel assembly with its two bearings and two pillow blocks.
- **SA4** (chassis_assembly): SA4 = P4, 2 x SA3. The chassis with a left and a right axle assembly.

Train (default, N_CHASSIS = 3): SA4, SA1, SA4, SA1, SA4 for 3; one more SA1, SA4 per extra chassis.

## Placeholder sizes (mm), all editable in train_spec.py

- Chassis P4 600 x 400 x 70; chassis spacing 1080; M5 holes (tap drill 4.2) 10 deep.
- Ball P1 30 dia; cup P2 2.5 thick; rod P3 5 dia.
- Wheel P5 270 dia x 60; tyre P6 300 OD x 270 ID x 60; sprocket P7 100 dia x 10; axle P8 20 dia x 190; bearing P9 47 OD x 20 ID x 40; pillow block P10 60 x 40 x 60.
- Chassis count in the test train: 3. Wheel rolling radius 150.

## Files

One .FCStd per part and per sub-assembly (named like `P1_ball.FCStd`, `SA3_axle_assembly.FCStd`) is made by `freecad_build_parts.fcmacro`. Each file has its part at its own origin (assemblies at the origin given by the assembly's own datum: SA1 ball centre, SA2 wheel centre, SA3 axle at chassis centre line, SA4 chassis centre). Parts inside a sub-assembly are copies, not links.
