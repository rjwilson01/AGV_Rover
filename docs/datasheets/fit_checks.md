# Fit and load checks from the datasheets

My checks, not the supplier's.


- **Motor shaft length against the gearbox.** The gearbox accepts a motor shaft of 22 to 41 mm. The 86BSA108 shaft projects 35 +/-1 mm (checked on its drawing 2026-12-14), so the length fits. Dia 14 matches the gearbox bore. The motor keyway is 5 wide, 25 long: check that against the gearbox input keyway. The JK86BLS125-X015 shaft (supplier drawing 2026-12-14) is dia 14 x 32 +/-1 mm with the same 5 mm key and 25 mm keyway, so it also fits.
- **Gearbox torque and loads.** Max 90 N.m against about 28 N.m at the output (2:1 chain) or about 19 N.m (3:1): fine, even at twice that for starting. Radial load: the chain pull is about 770 N typical and about 1080 N in the hard case, against a 1000 N rating (the earlier "about 1200 N" was not from the datasheet), so the outboard bearing or a sprocket close to the gearbox face is needed. Axial load is not an issue for a chain.
- **Gearbox mounting.** The gearbox bolts to the plate through its output flange (4 x dia 6.5 on dia 100, pilot dia 80h7), not through the 69.6 mm pattern, which is the motor side.
- **Motor sizing** with the 94 % gearbox efficiency and about 95 % for the chain, at 1.22 m/s with the 20:1 gearbox and an 18T/36T chain (3100 rpm): about 1.6 N.m typical, 2.2 N.m hard. JK86BLS125-X015: rated 2.1 N.m, so typical is within rating and hard is only a short peak. 86BSA108: rated 1.40 N.m and 440 W, so even the typical case (about 450 W of shaft power at 1.22 m/s) is over its rating: undersized for full speed on the 10 degree, 0.15 case.
- **Protection.** Gearbox IP54. The JK86BLS motor is IP30 and the 86BSA108 states none, so the motor needs an enclosure either way.
