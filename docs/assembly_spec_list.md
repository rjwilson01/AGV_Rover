# Assemblies to draw and specify

Source: `design.xml` as of 2026-12-08 plus your list. For each assembly: what to draw, what is already specified (value and status), and what is still TBD. Status words follow `design.xml`: design, model (simulator value), assumed, estimate, derived, tbd. Nothing here is new design; items I inferred are marked (inferred).

## 1. Frame

Draw: chassis frame; attachment points (bar pivots, cable anchors, battery mounts, junction box, wheel drive drop arms, camera and alignment target mounts, antenna mounts, attachment interface); lifting and tie-down points (inferred).

Specified: 0.9 x 0.5 m (model); bar pivots 0.40 m from centre (model); frame is aluminium 4080 (40 x 80 mm) T-slot profile (user, 2026-12-09).

TBD: frame layout and which profile lengths; joint type (T-nut, through-bolt, gusset or corner bracket) and its load limits; profile mass per metre; mass and centre of mass (sim value exists, build value not); height and ground clearance; attachment-point positions and loads; attachment interface (pump, sprayer, mower) mounting pattern and connector; cable anchor positions on the passive end along the bar axis.

## 2. Cameras

Draw: camera mounts and fields of view; cable or connector route to the junction box.

Specified: camera gives relative roll, pitch, yaw (the ball joint angles, its main job) plus x, y, z as a cross-check against the bar length sensors (6 channels in the slow kinematics CAN frame); sim has an IR camera model. Decided 2026-12-08: the bar lengths are measured, so the camera's value is the passive ball angles. Distance from tags is the weakest camera axis.

TBD: camera type and model; number per chassis and which face; field of view and range; frame rate and output rate (30 Hz is a sizing placeholder); interface to the controller; lens protection and cleaning; coordinate frame and scaling; what it measures against (the alignment targets).

### Field of view vs pixels per tag

Pixels across one tag side = tag size x focal length in pixels / distance, where focal length in pixels = (sensor width in pixels / 2) / tan(horizontal FOV / 2). So a wider field of view means fewer pixels on every tag, and the two pull against each other.

Pixels across one tag side, for a 1280 pixel wide sensor (resolution is a placeholder; pixels scale linearly with width, so 1920 wide gives 1.5 times these):

| Tag size | Distance | 60 deg FOV | 90 deg FOV | 120 deg FOV |
|---|---|---|---|---|
| 50 mm | 1.0 m | 55 | 32 | 18 |
| 50 mm | 2.0 m | 28 | 16 | 9 |
| 100 mm | 1.5 m | 74 | 43 | 25 |
| 100 mm | 3.0 m | 37 | 21 | 12 |
| 150 mm | 2.0 m | 83 | 48 | 28 |
| 150 mm | 3.0 m | 55 | 32 | 18 |

Rule of thumb (check with the chosen detector): AprilTag detection starts to get unreliable below about 10 px across the tag, and pose accuracy keeps improving as the tag covers more pixels. Viewing a flat tag at an angle shrinks it by about the cosine of the angle, so the figures above are best case, face-on. At 120 deg a normal lens also distorts a lot at the edge, so it needs a calibrated wide-angle or fisheye model.

What sets the field of view needed: the camera must keep the prism in view as the hitch swings. First-order estimate with all of the yaw at the camera end (the real split between the two bar tubes and the ball is for the sim to check): at 1.5 to 2.0 m, a 0.5 m wide prism is about +-9 deg off axis when straight, and at 40 deg of hitch yaw the prism edges reach about 45 deg off axis. So looking straight back needs roughly 95 deg or more of horizontal FOV, and that is where the pixels per tag get thin (the 90 deg column above).

Ways to ease the squeeze (none chosen): bigger tags, or a taller prism with bigger tags; a higher resolution sensor; two cameras with narrower lenses, each covering one side; a camera aimed using the measured bar yaw (pan) so it always points at the prism; a closer camera position (on the near bar tip); or using the camera over only the swing range the controller really needs. Which tag counts as "readable" through the full swing, and at which distance, is the key number to settle.

TBD for the camera: horizontal and vertical FOV; sensor resolution; lens type and distortion calibration; mounting position and tilt; tag size; the nearest and farthest tag distance (depends on bar length range and where the camera sits).

## 3. Alignment targets

Draw: a rigid rectangular-prism frame carrying infrared printed AprilTags; the frame mount on the chassis.

Specified (user, 2026-12-08):
- Frame is a rectangular prism. Width equals the chassis width (0.5 m, model). Height is the safe height above the plane of the chassis.
- Markers are AprilTags (identifiable fiducial icons), not plain points, printed for infrared.
- 4 tags, not all 8 corners, to avoid overlapping targets: layout as I read your earlier note, two high at the back and two low at the front (please confirm which faces and positions; this was a reading of a typo).
- The camera gives relative roll, pitch, yaw and x, y, z from the tags (6 channels in the slow kinematics CAN frame); the angles are the main output.

What AprilTags change: every tag carries its own ID, so a left-right or front-back swap is no longer ambiguous and the layout does not need to be made asymmetric. A single tag also gives a full position and orientation, so the four tags give redundancy: the camera can still work if one is hidden or dirty.

TBD: prism height (safe height above the chassis) and depth along the chassis; AprilTag family (for example tag36h11, or a coarser family with bigger cells for longer range); tag IDs per chassis position; tag size (sets range and accuracy: pose error grows with distance and viewing angle) and print method; how the tags show in IR (reflective or absorbing print, camera IR illumination, wavelength matched to the camera); tag positions and which faces they are on; visibility through the full pitch, yaw and swivel range (flat tags lose detection at steep viewing angles); frame material and stiffness (a flexing frame moves the reference); sun and dirt tolerance; which camera sees which prism (front or back neighbour); calibration of the tag positions; the accuracy this gives against the +-15 mm in-row requirement.

## 4. Wheel drive unit (one per wheel, 2 per chassis)

Draw: wheel; axle; lower (axle) sprocket; chain; upper (drive) sprocket; motor and gearbox with its shaft; drop arm and slotted mount; skid plate; chain shield.

Specified: wheel 300 mm diameter, radius 0.15 m (user, 2026-12-09; the sim still uses 0.18 m); dropped axle; 08B-1 chain (pitch 12.7 mm, roller 8.51 mm, inner width 7.75 mm); sprocket tooth thickness 7.2 mm; upper sprocket 13T or more preferred, 11-12T allowed; clearance 6-7 mm over pitch radius; shaft alignment within 1-2 mm; tension 1-2 percent of centre distance by slotted mount (10-15 mm slots, 5-10 mm play); open chain, dry PTFE or wax lube; wheel about 65 rpm at the 1.22 m/s cruise.

TBD: motor and gearbox; motor shaft size and type, and the gearbox output shaft; upper and lower tooth counts and ratio; centre distance; drop height; chain length; wheel diameter and width, tyre; axle diameter and bearings; wheel speed sensor; drop arm material; torque and power needed (not yet derived); brake or hold when stopped (inferred); mass.

### Live axle and bearings (user, 2026-12-09)

The axle is live: the shaft turns with the wheel and the sprocket, carried in bearings. Mounting options given: a 4-bolt flange unit, UCF204 for a 20 mm shaft or UCF205 for a 25 mm shaft, bolted to a 6-8 mm aluminium adapter plate on the 4080 frame (or directly on the drop-arm plate).

| Item | UCF204 | UCF205 |
|---|---|---|
| Shaft (bore) | 20 mm | 25 mm |
| Bolt hole centres | 64 mm | 70 mm |
| Flange | about 86 mm square (from memory, not checked) | 95 mm square, 14 mm thick, 12 mm holes |
| Static / dynamic load | 6.55 / 12.7 kN | 7.8 / 14.0 kN |

Figures are from supplier pages (SKF for UCF204, FAG for UCF205) and vary a little by maker; check the datasheet of the unit actually bought. The 4-bolt pattern does not fit the T-slots directly, which is why the adapter plate is needed.

Checks still to do:
- **One bearing or two per axle?** A single UCF unit carrying a wheel and sprocket cantilevered out from it puts a bending moment on a self-aligning insert bearing, which is not what these units are good at. Two bearings spaced apart on each shaft, for example one in the drop arm and one in an outer plate, is the usual way. This changes the drop arm design (open question).
- **Radial load per wheel.** At the sim masses (trailer 100 kg plus 120 L of water, two wheels) that is about 1.1 kN static per wheel, before shock loads and chain pull. Chain pull = wheel torque / lower sprocket pitch radius, and the thrust is still TBD, so this cannot be finished yet. Compare against the static rating (6.55 kN for the UCF204) with a margin for shocks.
- **Shaft torque and size:** shaft torque = thrust x wheel radius; check the 20 mm and the 25 mm shaft, the keyway and the sprocket and wheel hubs.
- **Locking the shaft:** set screws (as supplied) or eccentric collars on a live axle that reverses direction may loosen; a key, a shaft collar or a clamp hub is more robust (open question).
- **Plate:** the 6-8 mm adapter plate and its bolts into the profile need a strength check, and the plate must stay flat so the bearing seats square (shaft alignment within 1-2 mm already specified).
- **Load path into the profile:** T-nut pull-out and shear.

### Attachment bay below the frame, and axle layout (user, 2026-12-09)

Attachments (pump, sprayer, mower) that sit below the frame should fit around the axles, so the centre of mass is lower. That ties the axle length and the bearing positions to the attachment size and to the attachment strength (what loads it can carry and put into the axles and frame), so the axle layout and the bay are one design.

How the pieces trade off:
- **Space.** The bay is the space between the wheels and the bearing housings. The inboard side is lost to the bearings: a UCF205 flange is 95 mm square and a UCF204 about 86 mm (from memory), so inboard housings cut the bay width by about that much on each side. With the sim's wheel centres 0.32 m out and a tyre half width of 0.05 m (tyre width is TBD) the clear gap between the wheels is about 0.54 m before the housings (read from the sim config, not the build).
- **Bearing spacing.** For a wheel overhanging beyond the outer bearing by a, with bearings s apart: outer bearing load = F x (s + a) / s, inner bearing load = F x a / s (in the opposite direction). A wider bearing spacing s lowers both bearing loads and the shaft bending (M = F x a); a narrow s leaves more bay but loads the bearings harder. That is the central tension.
- **Illustration only** (assumed a = 60 mm, s = 150 mm, F = 1.1 kN from the sim masses of 100 kg plus 120 L of water over two wheels): outer bearing about 1.5 kN and inner about 0.4 kN, before shock factors, chain pull and attachment loads. The UCF204 static rating is 6.55 kN. a and s are placeholders, not a design.
- **Attachment load path.** Decide per attachment whether its weight and working loads go into the frame (4080 profile) or into the axles and bearings. Loads through the axles add to the bearing reactions above and to the shaft bending. Loads through the frame need the frame joints and T-nut connections checked.
- **Centre of mass.** The combined height is the mass-weighted average of heights. Dropping an attachment of mass m from the frame top to below the frame lowers the centre of mass by about m x (height change) / total mass. Needs the real masses to be quantified.

Strength (load cases to define, values TBD):
- Static: the attachment's weight, its fluid (a sprayer tank), mounted loads.
- Dynamic: bumps and ruts, as a load factor on the static weight.
- Stopping: the e-stop and normal deceleration loads on the mounts (mass x deceleration), the same case that sizes the cable drum brake.
- Working loads: for example a mower striking a stone or stump, pump reaction.
- Mounting: how the attachment is held (T-slot profile joints, bolt pattern) and what fails first.

Axle and bearings to size against these: axle length (wheel to wheel, or per-wheel stub), bearing positions, shaft diameter (20 or 25 mm), bearing choice (UCF204 or UCF205), one bearing or two per axle (open), and the drop arm plates that carry them.

TBD: attachment envelope (length, width and height), maximum mass, mounting method, load factors and strength requirements per attachment type, target centre of mass height, axle length and bearing spacing, which loads go through the axles.

### Wheel drive decisions to finalise together

Wheel size, sprocket sizes, gearing and the motor are one set of decisions, not four. Work through them in this order and iterate.

1. **Wheel size.** Sets wheel speed and the torque needed for a given push: wheel rpm = speed / (2 pi x radius), torque = thrust x radius. At the 1.22 m/s cruise speed:

   | Wheel radius | 0.10 m | 0.125 m | 0.15 m (current build) | 0.18 m (sim) | 0.20 m | 0.25 m |
   |---|---|---|---|---|---|---|
   | Wheel rpm | 116 | 93 | 78 | 65 | 58 | 47 |

   A bigger wheel gives more ground clearance and rolls over obstacles better, but needs more torque per newton of thrust and slower gearing. The simulator uses 0.18 m (`wheel_radius_m`), so a change here also means changing the config and re-running the tests.
2. **Thrust needed per wheel.** TBD, and it drives everything below: train drag, slope, soft ground, and attachment loads (mower, sprayer, pump), plus how many chassis each drive has to pull or push. Torque at the wheel = this thrust x wheel radius.
3. **Total reduction.** Motor rpm / wheel rpm. It is the gearbox ratio times the sprocket ratio (lower teeth / upper teeth), and can be split either way. A high gearbox ratio with a near 1:1 chain keeps the sprockets small. A low gearbox ratio with a big chain reduction uses a large lower sprocket.
4. **Sprocket sizes.** Pitch diameter = 12.7 mm / sin(180 deg / teeth):

   | Teeth | 11 | 13 | 15 | 17 | 20 | 25 | 30 | 40 |
   |---|---|---|---|---|---|---|---|---|
   | Pitch dia (mm) | 45.1 | 53.1 | 61.1 | 69.1 | 81.2 | 101.3 | 121.5 | 161.9 |

   Upper sprocket: 13T or more preferred (smoother, less chordal action). Lower sprocket: add about 6-7 mm to the pitch radius for the outside diameter, and check it clears the skid plate and the ground (axle height is the wheel radius). Chain pull = torque at the sprocket / pitch radius, so a small upper sprocket carries the most chain load; check against the chain rating (not yet looked up).
5. **Motor and gearbox.** Pick from torque, speed and power at the chosen reduction, with margin for starts, slopes and stalls. Voltage comes from the 54 V battery packs (4 dual-voltage 18 V / 54 V packs, run at 54 V, two of them for the wheel motors); how the packs connect to each other and to the loads is TBD. Check shaft size and type, the mount on the slotted plate, and the weight at the top of the drop arm.
6. **Packaging.** Centre distance, drop height and chain length follow from the sprocket sizes and the wheel. The 5-10 mm of set-up play and the 10-15 mm slot must fit, and tension is 1-2 percent of centre distance.
7. **Holding and braking.** TBD: what holds the train on a slope with power off (the gearbox may back-drive), and what e-stop does to the wheels. This ties to the cable drum brake decision in section 8.

What each choice sets: wheel size sets rpm and torque; thrust and torque set motor and gearbox; the total ratio sets the tooth counts; tooth counts and the wheel set the drop height and centre distance.

## 5. Drawbar pivot (yaw drive)

Draw: pivot at the trailer edge; sector gear; pinion; gearmotor; mechanical stops; yaw angle sensor.

Specified: sector gear 120T module 2; pinion 15T; 10:1 planetary gearmotor; about 128 N.m at the bar; +-85 deg mechanical stop.

TBD: pivot bearing type and load; gearmotor model, voltage and current; backlash; angle sensor type (there are 2 bar-angle channels per chassis in the CAN frame); stop construction and strength; sealing.

## 6. Drawbar length actuator

Draw: telescoping bar with actuator inside; length sensor.

Specified: tube 44 mm OD, 37.6 mm bore; length 0.8-1.0 m is the sim test range; the three-part design is N to N plus half a trailer length.

TBD: actuator type and model (the 42 mm stepper and 46 mm S200 do not fit the 37.6 mm bore, so tube or placement changes); stroke and force; speed; length sensor (2 bar-length channels per chassis); the three-part geometry; telescoping bearing or bush; end fittings; anti-rotation.

## 7. Drawbar ball joint (started)

Draw: pin, roll swivel, pin; clevis eye and fork; the 158 mm pin spacing.

Specified: axes Y pin, X swivel, Z pin; pin spacing 158 mm (design); pin limit 85 deg (design); swivel range 45 deg (model); swivel singularity 90 deg (derived); worst case 25 deg pitch, 40 deg yaw, 25 deg swivel (derived).

TBD: pin diameter 12 mm and fork gap 14 mm are placeholders (assumed); bearings or bushes; materials; loads and fatigue; locking against rotation; mass.

Option under discussion (2026-12-08): a single AprilTag on the ball joint, read by a camera, to measure the pitch, swivel and yaw-pin angles directly.
- For: it measures the passive angles at the source. The range is short and known (the bar length is measured), so the weak distance axis does not matter.
- Against: the joint is small, so the tag is small, and a small tag a metre away has few pixels; the camera would need to sit close (for example on the near bar tip). A single flat tag is weak at its out-of-plane tilt and loses detection at steep viewing angles, and the joint swings through up to 40 deg yaw, 25 deg pitch and 25 deg swivel. Dirt, cables near the joint and a camera cable to the bar tip all add problems.
- Alternatives: angle sensors (for example magnetic encoders) on the three pin axes, which need no vision; or the four-tag prism on the chassis, which sees the whole chassis-to-chassis pose.
These are not exclusive. Decide which measures the ball angles, and what the other one cross-checks.

## 8. Four-cable assembly (one hitch, 4 cables)

Draw: cable; passive-end attachment (hinge chain, strain gauge, two ring nuts); in-cable strain gauge; fairlead pivot; redirect pulleys; drum with the cable fixed to it; motor and gearbox; brake; shock absorber; encoder; cable guides.

Specified: cable 3 mm (design); minimum bend radius 30 mm (estimate); anchors 200 mm either side and 150 mm above and below the bar axis (design); strain gauge at the passive end, held by two ring nuts (design); active end is a drum with the cable attached to it (confirmed 2026-12-08, matches `design.xml`; "sector pulley" was a misnomer); two redirect pulleys, at least 60 mm, 0.97 efficiency each (estimate); max fleet angle 1.5 deg on a grooved drum (estimate); position sensor assumed on the motor shaft.

TBD: cable construction (7x7 steel or Dyneema), breaking load, working tension nominal and peak (from `t_walk_cable_load` then `cable_sizing.py`); the drum decisions below; fairlead pivot type and range (a bell mouth only covers about +-20 deg, the hitch needs more); pulley type, bearings, guard; strain gauge model, capacity and accuracy; cable terminations and preload (2 mm in the sim); cable accuracy budget share (0.2 estimate).

### Drum decisions to finalise together

These four are linked, so settle them as one set.

1. **Turns vs diameter.** Cable travel = turns x pi x drum diameter, one layer on a grooved drum.
   - Per 100 mm of cable: 0.53 turns at 60 mm, 0.32 at 100 mm, 0.21 at 150 mm.
   - Needed cable travel is still TBD (it depends on the bar length range and the hitch angles).
   - Drum width = turns x groove pitch (a little over the 3 mm cable). The 1.5 deg fleet-angle limit means the first fairlead sits about 38 x (half the drum width) away: a drum 40 mm wide needs the fairlead about 0.76 m off. More turns on a narrow drum are cheap, a wide drum is not, which favours a larger diameter and fewer turns, or a moving fairlead (hence the fairlead pivot).
   - Smaller drum, minimum 60 mm, is limited by the 30 mm cable bend radius; Dyneema may need more.
2. **Motor power and gearing.** Cable tension T and drum diameter D give drum torque T x D / 2: 3.0 N.m per 100 N at 60 mm, 5.0 at 100 mm, 7.5 at 150 mm. Power is cable tension times cable speed. Cable speed needed and peak tension are TBD, so ratio, motor and power cannot be finished yet. The 758 N peak from the stored sim log probably overstates the real load (it is a return-leg jackknife run), so do not size from it.
3. **Shock absorbing.** Options to choose from: a spring or elastomer in series with the cable; a torque-limiting slip clutch or compliant coupling between motor and drum; relying on the motor current limit. Cost to weigh: anything elastic adds length uncertainty, and the whole hitch has about 3 mm of position per 1 mm of cable error (15 mm budget). The in-cable strain gauge helps, because a spring of known stiffness lets the controller correct for stretch. Spring rate, travel and damping are TBD.
4. **Holding with no power, or electric braking.**
   - Power-off holding brake (spring-applied, released by power): holds the drum on loss of power and on e-stop; needs a torque rating above the cable load, and a sudden grab on a moving train sends a shock into the cables and neighbouring chassis.
   - Electric (dynamic or regenerative) braking: no holding without power, so it cannot be the only e-stop; good for controlled normal stops.
   - Self-locking gearing (for example a worm): holds without power but wastes efficiency and cannot yield under shock.
   - Suggested split to evaluate, not decided: use motor torque and the controller for normal stops, and a fail-safe power-off brake for e-stop and parking, with the slip clutch or spring above to absorb the grab. Decide what e-stop means for the train (all four cables per hitch lock, or the whole train) and how stability is kept when only some cables are locked.

## 9. Battery assembly

Draw: battery mounts; cabling; voltage and current sensors; fusing and disconnect (inferred).

Specified (user, 2026-12-09): 4 battery packs per chassis. Each is a dual-voltage 18 V / 54 V pack, run at 54 V (not 9 x 18 V in series; the series-use cautions I wrote for that case do not apply). The fourth pack, added 2026-12-09, supplies the secondary chassis motors, for their own ground and separation; the user believes there is plenty of room. The health frame carries 4 voltage channels, one per pack, at 10 Hz, with 21 spare slots (pack currents, temperatures, status, faults). This replaces the earlier "4 sets of 3 x 18 V" (12 channels).

Cautions to check (general, not verified for your packs):
- **Full-charge voltage:** a 54 V pack of this kind is commonly 15 Li-ion cells, about 63 V at full charge (check the label). Motor drives, contactors and the electronics must accept that. It is over the 60 V touch-safe limit some standards use; check the limit that applies where you use it.
- **How the pack switches to 54 V:** these packs usually go from 18 V to 54 V by the terminals they connect through, not by a switch, so the rover needs the right 54 V interface or adapter. Whether the pack's own protection electronics expect signals from a tool, and how it trips (over-current, low voltage, over-temperature), depends on the brand and needs checking. Tell me the model.
- **Isolated positives, three grounds (user, 2026-12-09):** the four packs have separate positive rails. One is the instrument pack, and it also runs between chassis, so a chassis that loses its own supply (blown fuse) can still power its electronics from the neighbours. Two are the left and right wheel motor packs, used only for the wheel motors (confirmed). The fourth is the secondary motor pack (the cable drum motors, bar yaw gearmotors and bar length actuators; the spray pump is TBD). The secondary pack's negative goes to the chassis like the wheel motors, and its side is opto-isolated from the instrument side (my assumption, to confirm). Grounds are decided (2026-12-09): one star point on the GPS chassis, frames bonded together, motors grounded to the chassis, and the motor side opto-isolated from the instrument side. See section 11.

TBD: battery type, capacity and mass; mounting and retention; current sensors (location, range, rate; the health frame has spare slots for them); fusing; charging method; connector; wiring gauge; protection and temperature sensing; pack model; fuse sizes and positions (per pack, and in the inter-chassis link); the current path to the left motor, right motor and electronics.

## 10. Control assembly

Draw: junction box with PCBs, connectors, wiring.

Specified: CAN FD, 5 Mbit/s data; one controller per chassis running identical firmware; 34 sensor channels per chassis; Node ID by enumeration, 3-bit DIP fallback; firmware-switched termination.

TBD: enclosure and ingress rating; PCB design (sensor interfaces, motor drives, CAN FD controller and transceiver); MCU choice (CAN FD with TDC); connector types and pinouts; power supply and protection; heat; mounting and vibration; e-stop wiring; test and debug port.

## 11. Chassis-to-chassis cabling

Draw: drawbar connector and the cable through the drawbar joints.

Specified: CAN_H, CAN_L, ENUM, power, ground; daisy-chain, not star. Power on the link is the instrument pack's 54 V positive plus the signal ground, as an emergency supply between chassis (user, 2026-12-09). The motor packs stay local to their chassis (confirmed).

Design points for the instrument link (mine, general, to check):
- **Paralleling several packs.** Joining each chassis' instrument rail to its neighbours puts packs in parallel. If their voltages differ, current circulates from the higher to the lower. A diode or ideal-diode OR-ing stage on each chassis' supply input (rated for the 54 V pack's full charge, about 63 V, with margin) lets the highest rail feed the bus and stops one chassis's fault pulling the others down. It costs a diode drop (about 0.5 V for a Schottky, much less for an ideal diode controller).
- **Fusing.** A fuse in each chassis' link connection, so a short in one chassis or in a drawbar cable blows that fuse and not the neighbour's. Blown-fuse detection should be a health channel (the health frame has spare slots).
- **Rating through the joints.** The link carries only the instrument load (electronics, sensors, cameras, sprayer controller; the sprayer pump and motors are separate, TBD), so conductor size and connector rating follow that load times the number of chassis it might have to feed. The conductors pass through the full yaw, pitch and swivel, so flex life matters.
- **Hot plug at 54 V.** Connecting or disconnecting a drawbar under power can arc; sequenced contacts or precharge and a break-before-make arrangement may be needed. Lead swap (caboose becomes lead) must work the same in both directions.
- **Grounds (decided by the user, 2026-12-09):**
  - One star point only, on the GPS (gateway) chassis, where the signal ground is joined to the chassis frame.
  - The chassis frames are bonded together through the drawbars, so the frame of the whole train is one node and the star stays a star.
  - Motor negatives go to the local chassis frame. The motor side is opto-isolated from the instrument side, so there is no common ground between motors and instruments except through the star point on the GPS chassis.
  - The signal ground runs between chassis on the link (with the instrument 54 V) and is tied to a frame only at the star point.
  - Points to design for (mine, general):
    - **Bonding between chassis (user's proposal, 2026-12-09: a cable between chassis instead of straps at each joint).** That is reasonable, with the joints (pins, swivel, yaw pivot, telescoping bar, steel cables) left as an uncontrolled parallel path. The loop is then just the cable and that variable path. It is harmless if the cable's resistance is much lower than the joints' (measure both; the current then mostly takes the cable). Conditions:
      1. Rate it for the fault current. A motor pack fault to the frame returns locally, to the pack negative on the same chassis, so it does not cross the joints. The case that does is the instrument rail: a fault from the instrument 54 V to the frame of any chassis other than the GPS chassis can only return through the frame bonding to the star point on the GPS chassis. That path must be low enough to blow the instrument link fuse quickly. Rough guide: total loop resistance below about 63 V / (3 x fuse rating), so about 2 ohm for a 10 A fuse. A proper cable meets that easily; the joints alone are variable and unproven.
      2. Monitor it, or duplicate it. A single cable through the swinging drawbar is a fatigue risk. If it breaks, the bond falls back on the variable joint path, a fault may not clear, and a frame can stay live. Add continuity monitoring (a resistance or pilot-wire measurement between chassis, reported in the health frame) or run one on each side. With either, straps at every joint are not needed. Straps across the main hinges as a second path are the cheap alternative.
      3. Make it a flexible fine-strand conductor with strain relief and a bend radius that suits the full yaw, pitch and swivel, kept separate from the signal ground conductor (they are different grounds and join only at the star point).
      4. Keep current out of the bearings: motor returns stay local, and the bonding cable should be far lower in resistance than the joint path.
    - The frame as the motor return. Aluminium T-slot joints (T-nuts) are poor and variable conductors, and corrode in wet, chemical conditions. Run a dedicated motor return wire from the motor driver and pack to one bonding point on the frame rather than relying on the profile. Fuse the motor packs' positives close to the pack, since a positive-to-frame fault is a direct short.
    - Unintended extra ties. Any instrument, sensor, camera, antenna or load cell whose metal case touches the frame, or any cable shield landed at both ends, ties the signal ground to the frame on that chassis and makes a second star point. Mount instruments insulated, and land shields at one end. A small capacitor or resistor-capacitor from signal ground to the local frame is common practice for noise and static; it is a deliberate high-frequency tie and breaks the "one point" rule, so decide on it.
    - Floating signal ground on the other chassis: its voltage relative to the local frame is not defined, so check the insulation rating of the isolators and the instrument supply, and the CAN transceivers' common-mode range.
    - Isolating the motor drivers: the signals crossing the barrier are enable, PWM or step and direction, brake, fault, and any encoder or Hall feedback. Check opto-isolator bandwidth against encoder and wheel speed pulse rates, and which side the wheel speed sensor sits on.
    - What powers the other motors? Answered 2026-12-09: a fourth battery pack, for the secondary chassis motors, with its own ground and separation; its negative to the chassis and opto-isolation from the instrument side confirmed 2026-12-10. The spray pump is on the instrument pack (2026-12-10), not this one.
    - Single point of failure: if the tie on the GPS chassis fails, the instrument side floats relative to the frames. It should still work, but check what happens to the e-stop and fault wiring.
- **E-stop.** The e-stop should open the motor pack contactors while leaving the instrument rail live, so CAN and the gateway stay up.

TBD: connector type and sealing; cable type and flex life through the full yaw, pitch and swivel; length; instrument conductor size and fuse rating; the OR-ing method; ground scheme; capacitance across the joints (may force a lower data rate).

## 12. Intra-chassis cabling

Draw: harness inside each chassis from the junction box to sensors, motors, batteries and cameras.

Specified: none.

TBD: harness layout; connector family; wire sizes per motor and battery; sensor cables and shielding; segregating power and signals; routing in the drop arm; grommets and sealing.

## 13a. Main chassis layout (user, 2026-12-09)

Modules on each chassis: 4 battery packs (left wheel motor, right wheel motor, instrument, secondary motors), a left motor, a right motor, the secondary motors (cable drums, bar yaw, bar length), the electronics (junction box with PCBs) and the attachment. Positions are TBD for all of them. What the layout has to balance:
- **Weight low and central:** battery packs and any water are the heavy items; the lower they sit, and the nearer the axle line and the centre, the lower the centre of mass.
- **Axle intrusions:** the bearings, drop arms, chain and sprockets take space at the sides of the lower bay.
- **Motors:** left and right motors sit on the frame above their drop arms (the chain runs down to the axle sprocket), one per side.
- **Electronics:** dry, accessible and away from spray, with short runs to the motors and batteries; the junction box also takes the drawbar and sensor cabling.
- **Attachment:** below the frame and above it (see the spray attachment below); it must not block the bar swing, the cable hitch points or the camera's view of the prism.
- **Independent stub axles:** left and right wheels each have their own motor, so each wheel can have its own stub axle and bearings. That leaves a clear central bay between the inner bearings for the lower tank, instead of a shared axle running through it. (Proposal; the one-or-two bearings per axle question is still open.)

## 13b. Spray attachment (user, 2026-12-09)

Concept: a sprayer for weeds, with a spray boom underneath the chassis and out to the sides, individual sprayer widths and controls, and cameras for spot spraying.

Tank:
- A 100 L tank is too big to fit in one piece below the frame, so use two: one above the frame and one below. The sim currently uses 120 L per trailer; 100 L is the figure to use unless you say otherwise.
- Both are membrane (bladder) tanks, with a plate to reduce splash. A full bladder has no free surface to slosh; the plate presses on the membrane so it stays compact and the contents cannot surge as it empties. Plate guiding, weight or spring loading, and bladder sag when partly empty are TBD.
- **Axle intrusions:** the lower tank must fit around the bearings, drop arms and chain. A bladder can take an irregular shape, which helps. Options: a central lower tank between independent stub axles; two lobes either side of the axle line joined by a hose; or a saddle shape. Which one fits depends on bearing positions (see the attachment bay and axle layout section).
- **Drain order and stability:** if the upper tank gravity-feeds the lower one and the pump draws from the lower, the upper empties first and the centre of mass drops as the tank empties. If the upper and lower are drawn the other way round, the centre of mass stays higher for longer. Decide the order; it also sets which tank's level is the main level signal.
- Also TBD: tank volumes (the split of the 100 L), vent or air path as the bladder empties, filling and draining points, chemical compatibility and UV for the membrane, filter and strainer, pump suction at the lowest point, level sensor (a health-frame channel), mixing (a bladder tank is hard to agitate), cleaning and flushing.

Boom and nozzles:
- The boom sits underneath and extends to the sides; its width must clear the wheels, the drawbars and the cable hitch swing, and it has to keep nozzle height above the ground within the frame ground clearance.
- **Individual sprayer widths to investigate.** Ideal fan width on the ground = 2 x height x tan(fan angle / 2); real patterns taper at the edges and overlap, so this is only a first guide:

| Nozzle height | 40 deg fan | 80 deg fan | 110 deg fan |
|---|---|---|---|
| 0.2 m | 0.15 m | 0.34 m | 0.57 m |
| 0.3 m | 0.22 m | 0.50 m | 0.86 m |
| 0.5 m | 0.36 m | 0.84 m | 1.43 m |

  The nozzle spacing and fan width set the smallest weed patch you can treat, how much off-target spray falls on the ground beside it, and the number of nozzles and valves. Narrow fans and tight spacing give precision at the cost of more nozzles, valves and cameras.
- **Individual nozzle controls:** one valve per nozzle (or per small group) so each can switch on and off. Valve type and response time TBD.
- **Spot spraying:** cameras find weeds and switch the nozzles under them. Open questions: one camera per boom section or per nozzle group, or a wide camera over several; green-on-brown (weeds on bare soil) or green-on-green (weeds among grass or crop) detection, which is much harder; lighting (shade, sun, night), and a hood. This is separate from the AprilTag camera and is TBD.
- **Timing:** nozzle switching lead distance = speed x (image processing time + valve delay + droplet flight time). At 1.22 m/s every 100 ms of delay is 122 mm. The camera must look ahead of the nozzle by at least that distance.
- **Switching rate:** to treat patches with a spatial resolution d along the track the nozzles must update at about v / d: 12 Hz at 100 mm, 24 Hz at 50 mm, 49 Hz at 25 mm (at 1.22 m/s).

Power and grounding of an attachment (user, 2026-12-10). The pump and the sprayer controls run from the instrument pack. All four packs are the same size, so there is room for them; the pump's load in watts is still TBD, and the instrument pack also feeds neighbouring chassis in an emergency, so the load budget has to cover both. There are two ways to power an attachment:
- **Type A, instrument powered (the sprayer):** the attachment's 0 V is the signal ground. It must be isolated from the chassis (my reading of "isolation from chassis common signal ground": the signal ground is tied to the frame at one point only, on the GPS chassis, so nothing on the attachment may tie it to the frame). So: insulated mounts, no 0 V connection to the attachment frame, valve bodies, sensor housings, camera housings, heat sinks or enclosures, shields landed at one end, and an isolated pump motor (windings insulated from its case; a case bonded to the chassis for safety is fine). Use insulation-rated parts for 54 V and about 63 V at full charge. Test it after assembly by checking there is no continuity from signal ground to the frame on any chassis but the GPS one.
- **Type B, self-contained (the mower):** the attachment carries its own battery pack. It is fully isolated from the instrument side, with its negative to the chassis like the wheel and secondary motor packs, and an isolated interface to the instrument side (opto-isolated enable and status, or an isolated CAN transceiver).
- The e-stop must reach both types. A type B attachment should have a hard-wired, isolated e-stop input as well as the CAN broadcast, so a lost CAN link fails safe.
- Open for you: do you mean that, or galvanic isolation of the whole attachment from the signal ground (an isolated supply at the attachment, with its 0 V referenced to the chassis there)? The second would make type A behave like type B but powered from the instrument pack.

Control and CAN:
- Keep the real-time nozzle switching local to a sprayer controller (camera to nozzle valves) rather than going over the chassis CAN bus. The bus carries enable and mode, spot or broadcast, flow or pressure setpoint, tank level, pump status, faults and the e-stop.
- The attachment frame placeholder of 10 Hz is therefore adequate for status and settings. If per-nozzle commands were sent over CAN instead, 50 Hz at about 52 us per 8 byte frame is about 1.6 percent of the bus across 6 chassis, which would still fit; the 8 bytes carry a 64 nozzle mask. Decision needed.
- The e-stop must close the valves and stop the pump on the 0x00x broadcast.

Sim:
- The tank model (`water_liters_per_trailer`, `slosh_mass_fraction`, `slosh_pendulum_len_m`, roll and pitch stiffness and damping) describes a free-surface tank. A membrane tank with a splash plate has much less slosh, but the water mass and its height still matter. Set the 100 L split into two masses at two heights; the `battery_z_m` and `slosh_pivot_z_m` parameters exist for heights. The slosh values for a bladder and plate are TBD; measure or bound them rather than reuse the free-surface values.

TBD: tank volumes and shapes, boom width and height, nozzle type, count, spacing and fan angle, valve type, pump, camera count and type, detection method, plumbing, level sensing, mixing, and the sprayer controller.

## 13. WiFi and GPS mounts (gateway chassis only)

Draw: RTK GPS antenna mount; WiFi antenna mount; cables to the junction box.

Specified: one chassis only carries both; the same hardware on the other chassis is left unused.

TBD: which chassis; antenna models and cable; mounting position and ground plane; clearance from the drawbar, cables and motors; GNSS and WiFi isolation; mast height or protection; RTK correction link (arrives over the same WiFi); WiFi range.
