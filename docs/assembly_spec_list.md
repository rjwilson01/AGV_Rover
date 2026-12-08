# Assemblies to draw and specify

Source: `design.xml` as of 2026-12-08 plus your list. For each assembly: what to draw, what is already specified (value and status), and what is still TBD. Status words follow `design.xml`: design, model (simulator value), assumed, estimate, derived, tbd. Nothing here is new design; items I inferred are marked (inferred).

## 1. Frame

Draw: chassis frame; attachment points (bar pivots, cable anchors, battery mounts, junction box, wheel drive drop arms, camera and alignment target mounts, antenna mounts, attachment interface); lifting and tie-down points (inferred).

Specified: 0.9 x 0.5 m (model); bar pivots 0.40 m from centre (model).

TBD: material and section; mass and centre of mass (sim value exists, build value not); height and ground clearance; attachment-point positions and loads; attachment interface (pump, sprayer, mower) mounting pattern and connector; cable anchor positions on the passive end along the bar axis.

## 2. Cameras

Draw: camera mounts and fields of view; cable or connector route to the junction box.

Specified: camera gives relative x, y, z (3 channels in the slow kinematics CAN frame); sim has an IR camera model.

TBD: camera type and model; number per chassis and which face; field of view and range; frame rate and output rate (30 Hz is a sizing placeholder); interface to the controller; lens protection and cleaning; coordinate frame and scaling; what it measures against (the alignment targets).

## 3. Alignment targets

Draw: targets and their mounts on the chassis the camera looks at.

Specified: none.

TBD: all of it. Type (passive marker, IR LED, reflector), size, position on the chassis, number per chassis, visibility through the full pitch, yaw and swivel range, dirt and sun tolerance, accuracy needed (the in-row tolerance is +-15 mm).

## 4. Wheel drive unit (one per wheel, 2 per chassis)

Draw: wheel; axle; lower (axle) sprocket; chain; upper (drive) sprocket; motor and gearbox with its shaft; drop arm and slotted mount; skid plate; chain shield.

Specified: wheel radius 0.18 m (model); dropped axle; 08B-1 chain (pitch 12.7 mm, roller 8.51 mm, inner width 7.75 mm); sprocket tooth thickness 7.2 mm; upper sprocket 13T or more preferred, 11-12T allowed; clearance 6-7 mm over pitch radius; shaft alignment within 1-2 mm; tension 1-2 percent of centre distance by slotted mount (10-15 mm slots, 5-10 mm play); open chain, dry PTFE or wax lube; wheel about 65 rpm at the 1.22 m/s cruise.

TBD: motor and gearbox; motor shaft size and type, and the gearbox output shaft; upper and lower tooth counts and ratio; centre distance; drop height; chain length; wheel diameter and width, tyre; axle diameter and bearings; wheel speed sensor; drop arm material; torque and power needed (not yet derived); brake or hold when stopped (inferred); mass.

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

## 8. Four-cable assembly (one hitch, 4 cables)

Draw: cable; passive-end attachment (hinge chain, strain gauge, two ring nuts); in-cable strain gauge; fairlead pivot; redirect pulleys; sector pulley (or drum) and motor; encoder; cable guides.

Specified: cable 3 mm (design); minimum bend radius 30 mm (estimate); anchors 200 mm either side and 150 mm above and below the bar axis (design); strain gauge at the passive end, held by two ring nuts (design); two redirect pulleys, at least 60 mm, 0.97 efficiency each (estimate); max fleet angle 1.5 deg on a grooved drum (estimate); position sensor assumed on the motor shaft.

Check: `design.xml` currently says the active end is a drum; your list says sector pulley. Which one is intended? A sector pulley would change the drum diameter, travel and fleet angle items below.

TBD: cable construction (7x7 steel or Dyneema), breaking load, working tension nominal and peak (from `t_walk_cable_load` then `cable_sizing.py`); drum or sector pulley diameter (60 mm or more), groove pitch, travel; exit points for all four cables; fairlead pivot type and range (a bell mouth only covers about +-20 deg, the hitch needs more); pulley type, bearings, guard; motor, gearbox and drive per cable; encoder type; strain gauge model, capacity and accuracy; cable terminations and preload (2 mm in the sim); cable accuracy budget share (0.2 estimate).

## 9. Battery assembly

Draw: battery mounts; cabling; voltage and current sensors; fusing and disconnect (inferred).

Specified: 3 x 18 V in a set, 4 sets per chassis (12 voltage channels in the health frame, 10 Hz).

TBD: battery type, capacity and mass; mounting and retention; current sensors (location, range, rate; the health frame has spare slots for them); fusing; charging method; connector; wiring gauge; protection and temperature sensing; how the four sets connect (series, parallel or separate loads).

## 10. Control assembly

Draw: junction box with PCBs, connectors, wiring.

Specified: CAN FD, 5 Mbit/s data; one controller per chassis running identical firmware; 34 sensor channels per chassis; Node ID by enumeration, 3-bit DIP fallback; firmware-switched termination.

TBD: enclosure and ingress rating; PCB design (sensor interfaces, motor drives, CAN FD controller and transceiver); MCU choice (CAN FD with TDC); connector types and pinouts; power supply and protection; heat; mounting and vibration; e-stop wiring; test and debug port.

## 11. Chassis-to-chassis cabling

Draw: drawbar connector and the cable through the drawbar joints.

Specified: CAN_H, CAN_L, ENUM, power, ground; daisy-chain, not star.

TBD: connector type and sealing; cable type and flex life through the full yaw, pitch and swivel; length; power conductor size; capacitance across the joints (may force a lower data rate); strain relief; quick disconnect; how a lead swap is handled.

## 12. Intra-chassis cabling

Draw: harness inside each chassis from the junction box to sensors, motors, batteries and cameras.

Specified: none.

TBD: harness layout; connector family; wire sizes per motor and battery; sensor cables and shielding; segregating power and signals; routing in the drop arm; grommets and sealing.

## 13. WiFi and GPS mounts (gateway chassis only)

Draw: RTK GPS antenna mount; WiFi antenna mount; cables to the junction box.

Specified: one chassis only carries both; the same hardware on the other chassis is left unused.

TBD: which chassis; antenna models and cable; mounting position and ground plane; clearance from the drawbar, cables and motors; GNSS and WiFi isolation; mast height or protection; RTK correction link (arrives over the same WiFi); WiFi range.
