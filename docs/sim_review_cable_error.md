# Review: does 1 mm of cable error cost 3 mm of position?

Raised 2026-12-08: the claim in `design.xml` (`<tracking>`, "1 mm per cable costs about 3 mm of the 15 mm") may be wrong. The drawbar length is fairly definite, the bar angle is measurable, so a cable length error may show up as a force error rather than a position error. The review below agrees with that doubt. I read the code and configs; I have not run any simulation.

## What the 3 mm per mm figure assumed

It came from a first-order geometry estimate: a cable length error rotates the hitch by (error / 2 x 0.20 m lever) = 2.5 mrad per mm, and the next trailer is about 1.25 m from the hitch, so about 3 mm of position per mm. That treats the cables as the only thing setting the hitch yaw. It is a free-motion upper bound, and two details also make it too high even then: 2.5 mrad per mm is the case where both cables on one side are 1 mm off; a single cable is half of that (about 1.25 mrad per mm, about 1.6 mm of position).

## Why it depends on stiffness (first order)

The cables and the bar chain both locate the next trailer, so the system is redundant. A length error is shared between a small movement and a force:
- Cables resist hitch yaw with stiffness K_c = 4 x k x a^2 (k = axial stiffness of one cable, a = lateral anchor offset, four cables).
- The bar yaw drives resist with stiffness K_b (rear and front tube drives in series).
- Position error = free error x K_c / (K_c + K_b). The remainder is carried as force: cable tension and bar torque.
- If K_b is much larger than K_c, the position error falls toward zero and the cable error appears as tension (about k x error, per cable). If K_b is small, the position error approaches the free value.

So "force error rather than position error" is right whenever the bar yaw is held stiffly, and the real size of each stiffness decides the split. Neither stiffness is known for the real build yet.

## What the simulator does (read from code and configs)

| Item | Simulator | Real design |
|---|---|---|
| Cable axial stiffness | MuJoCo tendon driven by a position actuator, `capstan_kp` = 20,000 N/m (20 N/mm), damping 200, force capped at 6000 N. This is an actuator gain, not rope EA/L. | 3 mm rope, construction TBD. My rough estimate for steel rope: 100 to 400 N/mm per metre (not checked). |
| Cable anchors | `cable_anchor_y_m` 0.24, `cable_anchor_z_m` 0.165 | 0.20 and 0.15 |
| Bar yaw actuator | Position actuator, `yaw_kp` = 400 N.m/rad, `yaw_kv` 20, max torque 200 N.m, labelled PLACEHOLDERS | Sector gear 120T/15T with a 10:1 gearbox, about 128 N.m; stiffness and backlash unknown |
| Where cables attach | Sites on the two trailer bodies, chassis to chassis, in parallel with the bar chain | Same |
| Ball joint | Passive, damping only (pitch pin, roll swivel, yaw pin) | Passive |
| Cable length command | Computed from MEASURED tube yaws and bar lengths, ball yaw = commanded minus tubes, ball pitch and roll held from the IR camera (`make_diagram.py`, `main.py`) | The same idea, but whether the ball angles are measured at all is open |

Numbers from the table, first order: with the sim's values (k = 20 N/mm, a = 0.24 m) K_c is about 4600 N.m/rad, and the two bar yaw actuators in series give K_b of about 200 N.m/rad. So the simulator sits at about 96 percent of the free error: the soft placeholder bar yaw drive lets the cables set the position. A stiff real sector-gear drive would sit at the other end. At the design anchor offset (0.20 m) K_c is 3200 N.m/rad at 20 N/mm and 48,000 at 300 N/mm.

In other words, the current sim is in the "cables set the position" regime mainly because of its placeholder gains, and the claim in `design.xml` was written from that picture. Your reading (bars set the position, cables carry a force) is the other regime, and the sim cannot show it until K_b and k are set from the real parts.

Other points from the review:
- Which DOFs are actually unmeasured? Bar yaw and bar length are measured (2 + 2 sensors per hitch). The ball joint's pitch, swivel and yaw-pin angles are passive and, in the sim, come from the IR camera trim. In the real build they could be measured directly (angle sensors on the three ball axes) or from the AprilTag camera. That is likely where cable and position errors really enter. Worth deciding.
- Preload: the config comment on `t_stiff_cables` says the default preload is about 4 N, but 2 mm x 20 N/mm is about 40 N. Check what the sim really applies.
- The `[bars]` comments still say "the real build drives it with pull/pull cables"; the build now uses the sector gear.
- The requirement is trailer position beside the trees, so lateral error matters most; longitudinal error is a different requirement.

## Proposed simulation review

1. Set the stiffness from the real parts. Cable axial stiffness from the rope (steel and Dyneema cases, per metre of cable) in series with the drum and gearbox compliance, and a shock absorber if one is fitted. Bar yaw stiffness from the sector gear and gearbox windup and backlash. Run low, mid and high cases.
2. Add a cable error injection test: inject a length error on one cable, then on a pair, and add encoder resolution, drum eccentricity, rope stretch, thermal drift and backlash. Record trailer position error (lateral and longitudinal), cable tension change, and bar yaw torque for each stiffness case.
3. Check the sim against the first-order split above (position error = free error x K_c / (K_c + K_b)) before trusting it.
4. Log forces as well as position. The sim already has simulated cable load cells (`loadcell.py`) and `compare_loads.py`; use them to show the force error as well as the position error.
5. Run at the design geometry (a = 0.20, 0.15) and the 0.18 m wheel radius, not the older 0.24 / 0.165 values.
6. Build an error budget by source along the whole chain: bar angle and length sensors, ball angles (or camera), wheel slip and path drift, camera and tag accuracy, cable and drum error. The 15 mm figure applies to the sum, and errors accumulate down the train.
7. Check MuJoCo can run with real (much stiffer) cables at the current timestep. The existing `t_stiff_cables` test uses 60 N/mm and may already be near the limit.

## Decisions this affects

- Whether the cables are positioning the hitch or only carrying a controlled tension. That sets what the strain gauge accuracy, the drum brake and the shock absorber need to do.
- Whether the ball joint axes get angle sensors.
- Real bar yaw drive stiffness: backlash and gearbox windup now matter for the error budget.
