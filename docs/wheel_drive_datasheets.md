# Wheel drive datasheets (saved 2026-12-13)

Figures copied from the supplier documents the user supplied. The original PDFs are not in git (binaries are kept on OneDrive); only the numbers are saved here.
Estimate notes at the end are mine, not the supplier's.

## Gearbox EG34-G20 (STEPPERONLINE planetary gearbox, drawing A1800, rev 0, 7.2.2026) - source: EG34-G20_Full_Datasheet.pdf

| Item | Value |
|---|---|
| Gear ratio | 20 |
| Efficiency | 94 % |
| Backlash at no load | 15 arcmin or less |
| Max permissible torque | 90 N.m (796.57 lb-in) |
| Moment permissible torque | 180 N.m (1593.13 lb-in) |
| Shaft max axial load | 800 N |
| Shaft max radial load | 1000 N (the datasheet does not say at what point on the shaft) |
| Accepted motor input shaft length | 22 to 41 mm |
| Rated input speed | 3000 rpm |
| Max input speed | 6000 rpm |
| Noise | 65 dB or less |
| Waterproof rating | IP54 |
| Life | 20000 h |
| Working temperature | -20 to 150 C |

Drawing dimensions (mm):
- Body 90 x 90 square, length 132 +/-0.5 (flange 11.5 thick), plus the output shaft 40 +/-0.5.
- **Output side (the gearbox mounts to the plate here):** 4 holes dia 6.5 on a dia 100 circle, pilot dia 80h7 (3 mm), 90 mm square flange. Boss dia 25.
- **Output shaft:** dia 20h7 x 40, keyway 6 wide (key length 30, starts 3 from the shoulder; the 35 on the drawing is not labelled), M6 tapped hole 16 deep in the shaft end.
- **Input side (the motor mounts here):** 69.6 mm square, 4 x M5 tapped 12 deep, pilot dia 73H7. Input bore dia 14 (+0.03/+0.01), depth about 41.5, with a keyway (width not clear on the copy).
- The "19 mm with sleeve" input option quoted in the text the user pasted is NOT on this datasheet: only the 14 mm bore is shown.

## Motor 86BSA108-48-01 (STEPPERONLINE brushless, drawing A3162, 5.10.2024) - source: https://files.omc-stepperonline.com/86BSA108-48-01.pdf

The datasheet layout is scrambled, so some values were matched to labels by sense (marked "likely"). Check the drawing before ordering.

| Item | Value |
|---|---|
| Rated voltage | 48 V |
| Rated current | 11.70 A |
| Rated power | 440 W |
| Rated speed | 3000 rpm +/-10 % |
| No-load speed | 3600 rpm +/-10 % |
| Rated torque | 1.40 N.m |
| Back EMF | 9.72 V/krpm +/-5 % |
| Phase resistance at 25 C | 0.18 ohm +/-10 % |
| Phase inductance at 1 kHz | 0.56 mH +/-20 % |
| Poles, phases | 8, 3 |
| Torque constant | not stated; about 0.093 N.m/A from the back EMF |
| Weight | 2.90 kg |
| Shaft | dia 14 (0/-0.013); keyway 5 wide (likely); **shaft length 16 mm (likely)** |
| Flange | 86 square; 4 holes dia 6.5; 69.6 mm spacing (likely); pilot dia 73 (likely) |
| Rotor inertia, radial and axial load | not stated |
| Hall sensor | 5 V |
| Insulation class | B; 50 Mohm; 1200 V AC 1 s |
| Ambient / temperature rise / winding max | -10 to 50 C / 80 C / 130 C |
| IP rating | not stated |
| Phase leads (AWG 16) | U yellow, V green, W blue |
| Hall leads (AWG 24) | +5 V red, GND black, A yellow, B green, C blue |
| Cable length | 500 mm +/-30 (likely) |

## Motor series JK86BLS (datasheet table supplied as an image; the JK86BLS125-X015 column was boxed)

All models: 3 phase, 8 poles, 48 V, 3000 rpm, Honeywell sensor, insulation class B, IP30; storage -25 to +70 C, operating -15 to +50 C, 85 % RH no condensation; outdoor (no direct sunlight), no corrosive gas, no flammable gas, no oil mist, no dust; altitude 1000 m or less.

| Model | Rated torque N.m | Rated current A | Rated power W | Peak torque N.m | Peak current A | Back EMF V/krpm | Torque const N.m/A | Rotor inertia g.cm2 | Body length mm | Weight kg |
|---|---|---|---|---|---|---|---|---|---|---|
| JK86BLS58 | 0.35 | 3 | 110 | 1.05 | 9 | 13.7 | 0.13 | 400 | 71 | 1.5 |
| JK86BLS71-X001 | 0.7 | 6.3 | 220 | 2.1 | 19 | 13 | 0.12 | 800 | 84.5 | 1.9 |
| JK86BLS84 | 1.05 | 9 | 330 | 3.15 | 27 | 13.5 | 0.13 | 1200 | 98 | 2.3 |
| JK86BLS98-X015 | 1.56 | 11.5 | 490 | 4.2 | 35 | 13.7 | 0.13 | 1600 | 111.5 | 2.7 |
| **JK86BLS125-X015** | **2.1** | **18** | **660** | **6.3** | **54** | **13.5** | **0.13** | **2400** | **138.5** | **4** |

The shaft diameter, keyway and length are not in this table.

## What the datasheets change (my checks, against the wheel-drive estimates in design.xml)

- **Motor shaft length against the gearbox.** The gearbox accepts a motor shaft of 22 to 41 mm. The 86BSA108 shaft length reads as 16 mm (likely), which is short of the 22 mm minimum. The earlier "14 mm x 35 mm" figure was not from this datasheet. Confirm the shaft length of whichever motor is chosen.
- **Gearbox torque and loads.** Max 90 N.m against about 28 N.m at the output (2:1 chain) or about 19 N.m (3:1): fine, even at twice that for starting. Radial load: the chain pull is about 770 N typical and about 1080 N in the hard case, against a 1000 N rating (the earlier "about 1200 N" was not from the datasheet), so the outboard bearing or a sprocket close to the gearbox face is needed. Axial load is not an issue for a chain.
- **Gearbox mounting.** The gearbox bolts to the plate through its output flange (4 x dia 6.5 on dia 100, pilot dia 80h7), not through the 69.6 mm pattern, which is the motor side.
- **Motor sizing** with the 94 % gearbox efficiency and about 95 % for the chain, at 1.22 m/s with the 20:1 gearbox and an 18T/36T chain (3100 rpm): about 1.6 N.m typical, 2.2 N.m hard. JK86BLS125-X015: rated 2.1 N.m, so typical is within rating and hard is only a short peak. 86BSA108: rated 1.40 N.m and 440 W, so even the typical case (about 450 W of shaft power at 1.22 m/s) is over its rating: undersized for full speed on the 10 degree, 0.15 case.
- **Protection.** Gearbox IP54. The JK86BLS motor is IP30 and the 86BSA108 states none, so the motor needs an enclosure either way.
