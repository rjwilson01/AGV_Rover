# Hitch concept B: no cables, yaw drives plus a pitch brace

Proposed by the user 2026-12-10. This is my reading of it, an evaluation, and a list of what to confirm. Nothing is modelled or built, and `design.xml` keeps the four-cable design until you decide.

Names used from here on follow `docs/nomenclature.md` (set 2026-12-10): c1 and c2 are the front and rear chassis of an adjacent pair, c1rdb is c1's rear drawbar, c2fdb is c2's front drawbar, c1rdby and c2fdby are their yaw joints, c1rdbp the pitch joint, c2fdbo the roll freedom, c1bb the brace bar. They are positions in the train, not leader and follower roles, so they still hold after a lead swap.

## My reading (please check)

Between a front chassis (leader) and the chassis behind it (follower), with the four cables removed:

```
 leader chassis ---[yaw pivot, driven]---[ leader's rear bar ]---(pitch joint)---[ follower's front bar ]---[yaw pivot, driven + roll freedom]--- follower chassis
                                              |                                       (rolls about its own axis)
                              variable-length brace (pitch actuator), attached to the bar by a sliding ring
```

- Leader's rear bar: yaw is controlled (driven pivot on the leader chassis). It has a pitch joint, and a variable-length brace controls the pitch. The bar is telescoping and the brace attaches through a sliding ring, so the bar can change length without the brace getting in the way.
- Follower's front bar: yaw is controlled (driven pivot on the follower chassis). Pitch is fixed. It can rotate about its own long axis, which is how roll is accommodated.
- The two bars meet at the joint on the leader's bar, through the pitch joint.

To confirm: (1) the only joint between the two bars is the pitch hinge (no yaw or roll between them); (2) the brace runs from the leader chassis to the leader's bar; (3) where the sliding ring rides (on the outer tube or the moving tube); (4) the follower's bar length is also controlled, or only the leader's.

## Why it can work

A two-wheeled chassis is held in roll by its wheels on the ground, so the hitch should let it roll freely. Pitch it cannot hold itself (it would tip about its axle), so the hitch must hold pitch. Yaw is the controlled steering. So controlled yaw, held pitch and free roll is the right set. The earlier cable design held all of them with four cables.

## The roll, yaw and pitch coupling you described

The follower's bar rolls about its own axis, which is yawed by an angle psi from the follower chassis axis. A roll about that axis acts on the chassis as a roll of rho x cos(psi) plus a pitch of rho x sin(psi). To give the chassis the roll phi the ground demands, the bar must roll by rho, where sin(rho) = sin(phi) / cos(psi). That also tilts the chassis in pitch by asin(tan(psi) x sin(phi)), and the brace must change the pitch by that much to hold pitch. This is the effect you described, worked out (my calculation, first principles, not checked against a model):

| Hitch yaw psi | Chassis roll 5 deg: bar roll needed, brace pitch change | Chassis roll 10 deg: bar roll needed, brace pitch change |
|---|---|---|
| 0 | 5.0, 0.0 deg | 10.0, 0.0 deg |
| 20 | 5.3, 1.8 | 10.6, 3.6 |
| 40 | 6.5, 4.2 | 13.1, 8.4 |
| 60 | 10.0, 8.7 | 20.3, 17.5 |
| 70 | 14.8, 13.9 | 30.5, 28.5 |
| 75 | 19.7, 19.0 | 42.1, 40.4 |
| 80 | 30.1, 29.6 | not possible |
| 85 | not possible | not possible |

**Correction after modelling (2026-12-11).** I checked the table above against the FreeCAD macro's kinematics (`Subdesigns/hitch_brace/hitch_brace.fcmacro`, solved in plain Python, not yet run in FreeCAD). The "brace pitch change" column above is only the pitch the chassis picks up if the brace is left alone (rolling the bar by asin(sin(phi)/cos(psi)) with the brace fixed). It matches the macro for that case (40 deg yaw, 5 deg roll: 4.2 deg; 10 deg roll: 8.4 deg). It is not the brace movement needed to hold the chassis level, because the bar's own pitch also tilts the chassis through the yaw angles. The macro solves the full chain so that the follower chassis gets the demanded roll and zero pitch in the world frame (the formula sin(pitch) = sin(theta)/cos(psi) - tan(psi) x sin(phi) was verified against the frame composition to rounding). Results, with psi the follower-end yaw, all in degrees, treat as the working numbers:

| Hitch yaw psi | Roll 5: bar roll, brace pitch change | Roll 10: bar roll, brace pitch change | Brace force multiplier 1/cos(psi) |
|---|---|---|---|
| 0 | 5.0, 0.0 | 10.0, 0.0 | 1.0 |
| 20 | 4.7, 1.7 | 9.4, 3.4 | 1.06 |
| 40 | 3.8, 3.2 | 7.7, 6.4 | 1.31 |
| 60 | 2.5, 4.3 | 5.0, 8.7 | 2.0 |
| 75 | 1.3, 4.8 | 2.6, 9.7 | 3.9 |
| 85 | 0.4, 5.0 | 0.9, 10.0 | 11.5 |

So with the full chain the brace pitch change is smaller than the first estimate, and the bar roll shrinks as yaw grows (the sign convention is that the bar roll is opposite to the chassis roll; magnitudes shown). The roll freedom limit near 85 to 90 degrees still stands: the bar roll goes to zero and the brace takes all of the tilt. I have not found the cause of the first table's different bar roll column; the macro definition is the one I would trust, but please check it against the model in FreeCAD.

Consequences:
- Roll freedom needs cos(psi) larger than sin(roll). A 5 degree roll is impossible near 85 degrees of yaw, and 10 degrees fails past 80 degrees. At 90 degrees of yaw the bar axis is across the chassis and rolling about it is a pure pitch, so there is no roll freedom left.
- The brace has to keep up. A rough stroke: brace length change is about the lever arm times the pitch change. For a 0.3 m lever, 8.7 deg of pitch (40 to 60 deg yaw, 5 deg of roll) is about 46 mm, and 15 deg is about 79 mm. The lever arm is TBD, so these are only examples.
- So either the yaw range for hitches on rough ground is limited (the planner already uses +40 to 50 deg allowed hitch yaw, where the coupling is small: under 5 degrees of pitch for 5 degrees of roll), or the roll joint is moved so the coupling goes, for example a second roll freedom at the leader end. Tight U-turns on rough ground are where it matters.

## The brace's sliding ring: why a linear bearing does not work, and the options (user, 2026-12-10)

The user's point: a linear bearing is not feasible, because yaw rotates the incident angle of the brace. I agree for a brace whose top end is fixed to the chassis away from the yaw axis. As c1rdb yaws about c1rdby, the angle between the brace and the bar, seen from above, changes. A linear bearing holds the ring square to the bar, so it would bind, and the brace's sideways force would load the bar and go into the yaw drive (side force = brace force x sin(out-of-plane angle), and the torque on the yaw drive is that times the ring's distance from the yaw axis).

Options (mine, to evaluate in the model):
1. **Loose ring with a spherical (rod end) joint to c1bb.** Takes the angle change, but the sideways force and ring friction remain.
2. **Mast on the yaw axis that turns with the bar.** If the brace's top end sits on the c1rdby yaw axis and rotates with the bar (a mast on the turntable or the sector plate, not on the fixed chassis), the brace is always in the bar's vertical plane. The incident angle then does not change with yaw, and a ring with a linear bearing works. Costs: a taller mast that sweeps with the bar through the full yaw range, and its clearance with the rest of c1.
3. **Brace from a fixed chassis mount on the yaw axis with a rotating head**, the same result as 2 with the head carried on a bearing above the pivot. The ring must then drag the head round, so it takes a small yaw load.

Option 2 removes the brace's coupling into the yaw drive, so it is the first one to model. Which option fits depends on where the pitch hinge sits and what the brace acts on (see the question at the end).

## What it removes and adds

Removes (if adopted): the four cables per hitch, the drum, drum motor and brake per cable, the fairlead pivots, redirect pulleys, in-cable strain gauges, the shock absorber, the cable error review (`docs/sim_review_cable_error.md`) and the drum decisions in the spec list section 8. The cable drum motors leave the secondary pack's load.

Adds: the brace and its actuator (with a position or load sensor), the sliding ring, a roll bearing on the follower's bar (with an angle sensor), a pitch hinge.

Keeps: the two bar yaw drives (sector gear, 10:1 planetary), the telescoping length actuator, the AprilTag camera (now mostly a cross-check; fewer unmeasured angles), bonding cable.

## Points to settle (mine, general)

1. **Compression and reverse.** The cables kept the hitch in tension. Without them the bars alone carry compression, which means column buckling of the telescoping bar and the length actuator, and the jackknife instability noted earlier (critical force about the lateral stiffness divided by the length). A reverse or braking push needs the yaw drives to hold the bars straight. Needs a stability check before committing.
2. **Pitch stiffness.** The brace is one strut carrying the pitch moment (tongue weight, acceleration and braking). The earlier note says a short pivot bearing span multiplies a tip load 8 to 15 times. Check the brace attachment geometry, the bar's bending (a brace pushing sideways on a telescoping tube loads its bushes), and the clearance sag.
3. **Sliding ring.** A ring that slides along a loaded bar has friction proportional to the brace force; the length actuator must overcome it. It can bind or stick under side load, so a roller ring or a linear bearing is safer than a plain ring.
4. **Yaw loads.** With the cables gone the two yaw drives take all the lateral hitch force. Their stiffness, backlash and holding torque (about 128 N.m at the bar) must be checked against that load. Two drives in series add backlash.
5. **Power loss and e-stop.** What holds yaw and pitch with the power off? A self-locking brace screw and brakes on the yaw drives are the options. The brace holding pitch on power loss is a safety item.
6. **Sensing.** Yaw: the two pivot angle sensors. Pitch: the brace length (check the geometry) or a pitch angle sensor. Roll: a new angle sensor on the bar roll bearing. Length: the telescoping sensor. Add a load cell in the brace and in the length actuator, because the strain gauges go.
7. **Control.** The old controller computed cable lengths from the measured bar yaws. The new one commands yaw directly, holds brace length for pitch with a roll feedforward from the table above, and keeps the length. The planner's hitch angle limits (about +40 to 50 deg) still apply. Whether the brace pitch is open loop (roll sensed) or closed loop on the chassis pitch (IMU) is TBD.
8. **Simulator.** The tendon cables and their actuators go. A new hitch model is needed with the roll hinge, pitch hinge, the brace and the ring, then tests: roll with yaw coupling, rough ground, braking, and compression or reverse.

## Proposed changes to the CAN and electrical design if adopted (not applied)

- Kinematics frame: replace the four cable strain channels with brace length, brace load, bar roll angle and length actuator load (4 to 5 channels).
- Secondary pack: drops the cable drum motors, adds the brace actuators.
- Spare health slots absorb any extra current or temperature channels.

## Reverse direction and stuck recovery (user, 2026-12-10)

With this hitch the train is no longer a mirror image: each chassis has a front bar (roll-free, fixed pitch) and a rear bar (brace-controlled pitch). Requirement as stated: always pull, except for very limited stuck recovery; the code may abandon and either reverse or ask for help by default.

**Reversing by lead swap (still pulling).** The linkage itself is the same chain whichever way the train goes, so the relative motion between two chassis is the same. What changes is which end leads:
- The roll-free bar is now on the leading side of each hitch, and the brace end on the following side. In a steady turn the two end yaw angles are roughly equal (about half the hitch yaw), so the roll-pitch coupling above should be similar either way. That is my reasoning, not a checked result; the simulator should compare the two directions, including transients.
- Each hitch's control assignments flip: which yaw drive steers the chassis path, which bar carries the brace, and which end's yaw sets the roll coupling. Keep separate control gains and limits for each direction.
- Sensors must work in both directions. The AprilTag camera looks one way and the tags face one way, so after a lead swap the follower is on the other side. Cameras and tag prisms at both ends of every chassis, or a swap-aware arrangement, are needed (open item in the camera section).
- **The GPS chassis is no longer the lead after a swap.** It is fixed to hardware at one position in the train. The navigation filter currently feeds the GNSS to the lead; after a swap the lead's position has to come from the GPS chassis plus the chain measurements back along the train, so errors accumulate along it. This is where the 15 mm budget is at most risk and needs analysis.
- CAN: Node IDs re-enumerate from the other end already. Add a direction flag (which end is leading) to the slow kinematics frame or the lead's time-sync frame, so each chassis applies the right gains and roles.
- Lead swap itself is still an open item (swap the lead role at the caboose, re-enumerate, switch control tables, then drive off).

**Pushing, for stuck recovery only.** Each hitch loses its tension and goes into compression, where the problems listed under the compression point above apply (column buckling of the telescoping bar and actuator, the jackknife instability, the roll-free bar unable to resist some moments). Because the two ends differ, the hitch will not push the same way in both directions, so check pushing in each. Suggested limits, all TBD: low speed, short distance, a compression force limit (from the length actuator load cell), a hitch yaw limit, and a time limit.

**Proposed recovery logic (for your decision):**
1. Normal: pull in the direction of travel. A load cell in the length actuator should show tension at every hitch; compression beyond a small threshold is flagged.
2. Stuck detected (wheel slip, motor current at limit with no progress, or hitch compression): stop.
3. Push recovery: allowed only if the push limits above can be held, for a short, capped attempt.
4. If it fails or any limit is exceeded: abandon, and take the default. My suggestion is "ask for help" as the default (stop, hold, alert base through the gateway), because it is the safe state. The alternative, lead swap and retrace the path pulling, is only worth doing automatically if the path behind is known to be clear and the stuck cause was forward-only. Both could be in the code with the default chosen by a setting.
5. The e-stop and a lost link behave as before and are not part of recovery.

## Questions for you

- Is my reading of the layout right (the diagram above)?
- Would you accept a limit on yaw where roll is needed, or do you want the roll freedom to hold at the largest yaw (which needs a different roll joint)?
- Recovery default: "ask for help" or "lead swap and retrace" as the default after abandoning a push?
- Do you want cameras and tag prisms at both ends of every chassis so the sensing works in either direction?

## Pitch hinge location and FreeCAD model (2026-12-11)

Your answer: the pitch joint c1rdbp is at the root of c1rdb, on c1 above the yaw pivot. The brace c1bb runs from c1 to a ring on c1rdb and sets the elevation of the bar. c2fdb joins at the tip of c1rdb; I assumed that tip coupling is rigid (confirm). That gives five relative freedoms: c1rdby, c1rdbp, c2fdby, c2fdbo, and the c1bb length.

Model: `Subdesigns/hitch_brace/hitch_brace.fcmacro` builds c1, c2, c1rdb, c2fdb, the coupling, the pivots, c1bb_mast, c1bb and c1bb_ring from editable parameters at the top (hitch yaw, roll, bar length, chassis size, brace mount). It has not been run in FreeCAD (not installed here); only the maths block was tested.

Brace results from the maths block (mast on the bar's yaw axis, height 400 mm, ring 450 mm along the bar): brace length 675 mm at -15 deg pitch, 602 mm at 0, 519 mm at +15 deg, so about 156 mm of stroke for +/-15 deg. With a top mount fixed on the chassis 150 mm off the yaw axis, the length changes with yaw alone (721 mm at 0, 639 mm at 80 deg yaw) and the brace is out of plane by 4 to 13 deg, so the side load on the yaw drive is brace force x 0.07 to 0.23. This agrees with your point: a linear bearing only works if the brace top rotates with the bar on the yaw axis.

## Decisions confirmed 2026-12-11

- Tip coupling c1rdb to c2fdb is rigid. c1bb acts on both at its point of action when c1rdb is fully retracted, and its mount is high on c1.
- Letters and nomenclature as I read them are right.
- Recovery ladder (it got stuck going forward, so try the low levels first): 1) lower-level recovery while pulling forward: wheel slip, motor over-strain, others tba; 2) lead swap and retrace; 3) ask for help. Limited push recovery stays a separate, very limited option. Recorded in `design.xml` under `stuck_forward_ladder`.
