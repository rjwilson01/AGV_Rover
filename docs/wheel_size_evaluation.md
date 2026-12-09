# Wheel size and axle sprocket evaluation

Prepared 2026-12-09. Current wheels are 300 mm diameter (radius 0.15 m). The simulator still uses 0.18 m. Motor and gearbox are treated as fixed, so the axle (lower) sprocket changes with the wheel to keep motor rpm the same. The motor specs have not been given to me, so the sprocket tables use example gearbox output speeds (100, 150, 200 rpm) and upper sprockets of 13 and 15 teeth. Nothing here is built or tested. Where I give a figure from memory or general practice it is marked.

## 1. Check of the power argument

Your reasoning holds for the motor. At the same speed v and the same thrust F the mechanical power is F x v, so the motor torque is the same once the gearing is changed to keep motor rpm the same.

What changes with wheel radius r, with the motor, gearbox and upper sprocket fixed:

| Quantity | Changes with wheel size? | Why |
|---|---|---|
| Motor / gearbox torque and rpm | No | Same power, same rpm |
| Chain speed | No | Set by gearbox output rpm and the upper sprocket |
| Chain pull | **No** | Chain pull = gearbox output torque / upper sprocket pitch radius, and both are unchanged |
| Lower sprocket teeth | Yes, in proportion to r | Reduction must scale with r to hold the speed |
| Axle (wheel shaft) torque | **Yes, in proportion to r** | Axle torque = thrust x r |
| Bearing radial load from the weight | No (unchanged) | Same mass on each wheel |
| Wheel and tyre mass, and inertia | Yes, with the tyre chosen | See below |

One point differs from your third bullet. The extra gear reduction at the wheel sprocket does not raise the chain tension: the chain only carries the motor-side torque over the upper sprocket's small radius, which stays the same. What rises is the torque in the axle, the wheel hub, the key and the lower sprocket hub, in proportion to r. So the chain does not need a higher rating for a bigger wheel, but the shaft, key, hub and sprocket bore do. (This is my reading of the geometry, not a measured result.)

The other two factors:
- Inertia: a wheel's spin inertia acts like extra train mass equal to a fraction of its own mass (about 1x for a ring, 0.5x for a solid disc), whatever its radius. At the sim's 8 kg per wheel that is 4 to 8 kg per wheel, a few percent of a trailer. A bigger tyre matters because it is heavier, not because it is bigger.
- Soft ground and mud: in general a larger diameter lowers rolling resistance in soft ground, and width mostly affects sinkage and scrub. That is general terramechanics practice, not a figure for your tyres. Tyre type and tread decide it in practice, so look for tyre data or test.

A useful result: the lower sprocket pitch diameter divided by the wheel diameter is the same for every wheel size. With pitch p = 12.7 mm, wheel speed v = 1.22 m/s, gearbox output speed n_g (rpm) and upper sprocket N_u teeth:

D_lower / D_wheel = N_u x p x n_g / (60 x v)

Examples: N_u = 13, n_g = 150 rpm gives 0.34; N_u = 15, n_g = 200 rpm gives 0.52. So the sprocket never gets proportionally bigger than the wheel as you change the wheel size. What sets how much of the wheel the lower sprocket takes up is the product N_u x n_g, which is a motor and gearbox choice.

## 2. Wheel speed and axle torque, at 1.22 m/s

| Wheel diameter | 250 mm | 300 mm (current) | 350 mm | 400 mm | 450 mm | 500 mm |
|---|---|---|---|---|---|---|
| Wheel rpm | 93 | 78 | 67 | 58 | 52 | 47 |
| Axle torque per 100 N of thrust | 12.5 N.m | 15.0 N.m | 17.5 N.m | 20.0 N.m | 22.5 N.m | 25.0 N.m |

## 3. Lower sprocket for each wheel (example: gearbox output 150 rpm, upper sprocket 13 teeth)

Lower teeth = upper teeth x gearbox rpm / wheel rpm, rounded to whole teeth. Clearance under the lower sprocket = wheel radius - lower pitch radius - 7 mm (your rule for the outside of the sprocket and a margin), before any skid plate thickness. Speed is the actual speed with the rounded tooth count.

| Wheel diameter | Lower teeth (exact) | Lower teeth used | Pitch dia | Clearance under sprocket | Actual speed |
|---|---|---|---|---|---|
| 250 mm | 20.9 | 21 | 85 mm | 75 mm | 1.22 m/s |
| 300 mm | 25.1 | 25 | 101 mm | 92 mm | 1.23 m/s |
| 350 mm | 29.3 | 29 | 118 mm | 109 mm | 1.23 m/s |
| 400 mm | 33.5 | 33 | 134 mm | 126 mm | 1.24 m/s |
| 450 mm | 37.7 | 38 | 154 mm | 141 mm | 1.21 m/s |
| 500 mm | 41.8 | 42 | 170 mm | 158 mm | 1.22 m/s |

Whole-tooth rounding shifts the speed by up to about 2 percent from the 1.22 m/s target. If that matters, change the upper sprocket count or use a gearbox ratio that lands nearer a whole number.

Lower teeth needed (rounded) for other gearbox speeds and upper sprockets:

| Wheel diameter | 100 rpm, 13T | 100 rpm, 15T | 150 rpm, 15T | 200 rpm, 13T | 200 rpm, 15T |
|---|---|---|---|---|---|
| 250 mm | 14 | 16 | 24 | 28 | 32 |
| 300 mm | 17 | 19 | 29 | 33 | 39 |
| 350 mm | 20 | 23 | 34 | 39 | 45 |
| 400 mm | 22 | 26 | 39 | 45 | 52 |
| 450 mm | 25 | 29 | 43 | 50 | 58 |
| 500 mm | 28 | 32 | 48 | 56 | 64 |

The tightest case in these tables is 200 rpm with a 15 tooth upper sprocket on a 250 mm wheel: a 32 tooth lower sprocket (130 mm pitch diameter) leaves 53 mm under it. At 300 mm that case has 64 mm.

## 4. Ground clearance

Two separate clearances:
1. Under the lower sprocket, chain, bearing housing and skid plate, from the table above. It grows with the wheel (about 3 to 4 mm more clearance for every 10 mm of wheel diameter, in the 150 rpm, 13T example) and is set by the N_u x n_g product.
2. Under the frame. With a dropped axle, frame underside clearance = wheel radius - D, where D is how far the axle centre sits below the frame underside (the drop height, still TBD; please confirm this is how you define the drop):

| Wheel diameter | D = 0 | D = 50 mm | D = 100 mm | D = 150 mm |
|---|---|---|---|---|
| 250 mm | 125 mm | 75 mm | 25 mm | not feasible |
| 300 mm | 150 mm | 100 mm | 50 mm | 0 |
| 350 mm | 175 mm | 125 mm | 75 mm | 25 mm |
| 400 mm | 200 mm | 150 mm | 100 mm | 50 mm |
| 450 mm | 225 mm | 175 mm | 125 mm | 75 mm |
| 500 mm | 250 mm | 200 mm | 150 mm | 100 mm |

So the 300 mm wheel with a drop of 100 mm leaves 50 mm under the frame, which is a tight figure for a field. A bigger wheel buys either more clearance or more drop (a lower frame and centre of gravity) for the same clearance. The drop also sets the chain centre distance (the chain run is about the drop plus the motor offset), so it feeds into chain length and tension setting.

## 5. Other effects of changing the wheel size

- Simulator: `wheel_radius_m` is 0.18 and `wheel_z_offset_m` is -0.14, so the wheel centre sits 0.14 m below the chassis centre and the ground contact is 0.32 m below it. Setting the radius to 0.15 with the same offset would lower the chassis by 0.03 m. Set `wheel_z_offset_m` to keep the chassis height of the real build (read from the config, not run). Rerun the packaging checks and the cable load tests after changing the wheel.
- The wheel centre offset sideways is 0.32 m in the sim, outside the 0.5 m wide chassis, so even a 500 mm wheel (0.25 m radius) fits along the 0.9 m length; check the bar swing against the wheel at large yaw.
- Wheel speed sensing: the same sensor resolves less speed per pulse on a smaller wheel; check resolution against the 1.22 m/s target.
- Centre of gravity rises with a larger wheel only if the frame rides higher; with the drop, it need not.

## 6. What decides it

Missing numbers, in order of importance:
1. **Motor and gearbox output rpm and rated torque.** This fixes N_u x n_g, so the lower sprocket count and how much of the wheel it fills.
2. **Thrust per wheel** (train drag, slope, soft ground, attachment loads). With the wheel radius this gives the axle torque; check the 20 mm and 25 mm shafts, the key and the hubs.
3. **Required clearance** under the frame and under the chain and sprocket (a number for the field conditions), and the drop height D.
4. **Tyre**: width, mass and tread for the soil.

From the figures so far: clearance under the lower sprocket is not the limit at 300 mm for the example gearboxes (92 mm at 150 rpm and 13T, 64 mm at the 200 rpm, 15T extreme). The frame underside clearance depends on the drop and is the number to watch. Please send the motor and gearbox specs and the drop height and I will turn these tables into a sprocket and wheel choice.
