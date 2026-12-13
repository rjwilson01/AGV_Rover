# Build checklist: draw, source, manufacture

Built from `design.xml` (as of 2026-12-08). Tick as you go. Quantities are per unit shown; totals depend on the final train (up to 6 chassis, so 5 hitches of 4 cables each, 2 wheels per chassis) and on the bar count per chassis, which I have not confirmed. Items marked **TBD** are blocked on a design decision (see Blockers).

## Blockers (decide first)

- [ ] Drawbar tube bore (37.6 mm) does not fit the 42 mm stepper or 46 mm S200 actuator: change tube or actuator placement
- [ ] Cable construction (7x7 steel vs Dyneema), breaking load, working tension (run `t_walk_cable_load`, then `cable_sizing.py`)
- [ ] Cable drum diameter (60 mm or more), groove pitch, exit points, and redirect pulley type (swivelling likely)
- [ ] Wheel motor and gearbox, then sprocket tooth counts, ratio, centre distance, drop height
- [ ] Strain gauge model, capacity, accuracy
- [ ] Kinematics loop rate (sets CAN FD bus load; see `docs/can_fd_comms.md`)

## 1. Draw (CAD / drawings)

Chassis and wheel drive
- [ ] Chassis frame, 0.9 x 0.5 m, with bar pivots 0.40 m from centre
- [ ] Spray attachment: upper and lower membrane tanks with splash plates, boom, nozzles and valves, spot-spray cameras, pump, plumbing (see docs/assembly_spec_list.md 13b)
- [ ] Attachment bay below the frame, fitted around the axles (envelope, mounts, load path); axle length and bearing spacing sized against it
- [ ] Drop arm (dropped axle), wide enough to shield one face of the chain; **drop height TBD**
- [ ] Axle, lower sprocket mount, wheel hub (wheel 300 mm diameter; see docs/wheel_size_evaluation.md)
- [ ] Slotted motor / gearbox mount, 10-15 mm slots along the chain run, jackscrew tab
- [ ] Skid plate under the lower sprocket
- [ ] Chain layout: 08B-1, upper and lower sprocket, centre distance, chain length (**TBD**), clearance 6-7 mm over pitch radius

Drawbar and hitch
- [ ] Drawbar tube (44 mm OD, 37.6 mm bore), 0.8-1.0 m now, three-part telescoping version still to be drawn
- [ ] Yaw pivot and sector gear (120T, module 2) with 15T pinion, 85 deg mechanical stops
- [ ] Hinge chain: pin, roll swivel, pin, 158 mm between clevis pins (used on the drawbar and at each cable hitch)
- [ ] Clevis eye and fork (replace the 12 mm pin and 14 mm gap placeholders once actuator chosen)
- [ ] Cable hitch anchors: 200 mm either side, 150 mm above and below the drawbar axis
- [ ] Passive end bracket (trailer B): hinge chain, strain gauge, two ring nuts; position along bar **TBD**
- [ ] Active end (trailer A): 4 drums with grooves, motor mounts, 2 redirect pulleys per cable; exit points **TBD**

Electrical
- [ ] Wiring harness and drawbar connector: CAN_H, CAN_L, ENUM, power, ground
- [ ] Gateway chassis layout: RTK GPS antenna and WiFi antenna placement (clear of drawbar, cables and motors)
- [ ] Sensor mounting: accelerometer / gyro, camera, drawbar length and angle sensors, wheel speed, 4 x 54 V battery packs (4 voltage channels)
- [ ] Attachment interface (pump, sprayer, mower): mounting and connector **TBD**

## 2. Source (buy)

Drive
- [ ] Wheel motor and gearbox, one per wheel (**TBD**)
- [ ] 08B-1 chain (12.7 mm pitch, 8.51 mm roller), with connecting link
- [ ] 08B-1 sprockets: upper 13T or more preferred (11-12T minimum), lower per ratio
- [ ] Wheels and axle bearings (puck or pillow blocks), keys, shaft collars
- [ ] Dry PTFE or wax chain lube
- [ ] UHMW-PE or nylon block (spare tensioning option)

Drawbar and hitch
- [ ] Tube stock 44 x 3.2 mm (44 mm OD, 37.6 mm bore), length per bar
- [ ] Yaw gearmotor, 10:1 planetary, 128 N.m at the bar; 15T module 2 pinion
- [ ] Bar-length actuator (42 mm stepper and S200 do not fit current bore)
- [ ] Clevis pins (12 mm), bearings and swivel parts for the hinge chain
- [ ] Cable, 3 mm, 4 per hitch plus spare (construction **TBD**)
- [ ] 4 cable drum motors per active end, with encoders (assumed on motor shaft)
- [ ] 2 redirect pulleys per cable, 60 mm or more (swivelling type)
- [ ] 4 strain gauges per hitch, 2 ring nuts each (model **TBD**)

Electronics
- [ ] CAN FD controller, one per chassis, with transceiver rated for 5 Mbit/s (SIC if possible); MCU with TDC
- [ ] 120 ohm switchable termination, drawbar connectors (CAN_H, CAN_L, ENUM, power, ground), 3-bit DIP strap
- [ ] IMU (BMI088 in the sim), camera, drawbar length and angle sensors, wheel speed sensors, 4-cable strain amplifiers
- [ ] 4 x 54 V packs (dual-voltage 18 V / 54 V, used at 54 V; left wheel, right wheel, instrument, secondary motors), pack interface or adapter for 54 V, voltage sense and current sense per pack
- [ ] RTK GPS receiver and antenna (gateway chassis only), WiFi radio and antenna (same chassis)
- [ ] Skid plate material (aluminium or HDPE strip)

## 3. Manufacture (make in-house)

- [ ] Chassis frames
- [ ] Drop arms (plate wide enough to shield the chain)
- [ ] Slotted motor mounts and jackscrew plate
- [ ] Skid plates and mud flaps
- [ ] Drawbar tubes: cut, bore, end fittings; sector gear mount and pivot
- [ ] Sector gear 120T module 2 (cut or buy; check availability)
- [ ] Hinge chain brackets and clevis forks
- [ ] Cable drums with grooves and mounts, pulley brackets
- [ ] Strain gauge brackets
- [ ] Wiring harnesses and drawbar connector assemblies
- [ ] Antenna mounts, attachment brackets
- [ ] Spare: eccentric bearing puck (5-8 mm offset) if the motor cannot slide
