# AGV_Rover: snake AGV simulation

MuJoCo simulation of a "snake" farm AGV: several two-wheeled trailers (water tank + battery on each) joined by telescoping
drawbars and cables, driven by a leader / follow-the-leader controller. Controllers are named by **algorithm number** (A1, A2, A3)
and chassis builds by **letter** (A, B, C), not by what they are made of (see `docs/nomenclature.md`):

* **A1** (`A1Controller`, preset `A1`, chassis A): fixed-length, fixed-yaw drawbars, passive ball joint, steering by skid steer only.
* **A2** (`A2Controller`, preset `A2`, chassis B): telescoping bars with commanded length and hinge angle, four cables on the ball joint.
  The variable bar was introduced for two reasons: **(1) tighter, faster turns** (shorten the bars in a sharp curve) and
  **(2) less tyre skid**. Tyre skid has not been studied yet; stabilise first.
* **A3** (chassis C, brace bar and no cables): design only (`design.xml`), no controller and no model yet.

The old names `FixedDrawbarController` and `VariableDrawbarController` still work as preset names (mapped to A1 and A2), and
`drawbar.mode = fixed / variable` is read as chassis A / B, so existing command lines keep working.

> This file is kept up to date as the project changes. The sections between `<!-- BEGIN:x -->` and `<!-- END:x -->` are
> generated: run `make docs` (or `uv run make_readme.py`) after changing any TOML, test file or command-line option. `make help` lists all targets.

## 1. Running

```
uv run main.py <Preset> [options]
```

On your machine the usual form is the PowerShell wrapper (pulls, tags the build, runs, then commits `sim_log.csv` with the
command as the commit message and pushes):

```
runtest A2 --tests 30-t_wide_uturn,t_ideal_sensors
```

| Mode | Command | Writes |
|---|---|---|
| Normal run (viewer, runs until closed) | `uv run main.py A2` | `sim_log.csv` (if `save_csv_log`) |
| Timed test sequence | `uv run main.py A2 --tests 30-t_real_layout,t_w35_p03` | `sim_test_log.csv` |
| **Manual model review** (physics on, controller off, keyboard set-points) | `uv run main.py A2 --view --tests 1-` | nothing (`--dump-xml FILE` writes the MJCF) |
| **Impulse / step response** (open-loop lead) | `uv run main.py A2 --tests 15-t_two_trailers,t_ideal_sensors --drive 0:3:1.0:0,3:3.5:1.0:0.25,3.5:15:1.0:0` | `sim_test_log.csv` |
| **Sign-convention self-check** | `uv run main.py A2 --selfcheck --tests 1-` | `sim_test_log.csv` (verdicts as `# PASS/FAIL` lines) |
| Headless | add `--no-viewer` | as above |
| PlotJuggler | add `--plotjuggler` (off by default; UDP streaming is always on) | `plotjuggler.log` |

There are two log files, each overwritten by every run: runs given test parameters (`--tests`, `--set`, `--drive`, `--selfcheck`) write `sim_test_log.csv`; a plain run writes `sim_log.csv`; nothing is written if `save_csv_log` is off. Its header records `git_commit`, `build_tag` (from
`$env:BUILD_TAG`), the controller, test names and the sequence.

### Manual sandbox (`--view`)
Builds the model from the preset plus **one** set of test files (only the first group of `--tests` is used) and runs physics
with the **real controller in the loop on manual inputs**. A pop-out Tk window (falls back to an on-screen panel if Tk is not
available) has:

* a **checkbox per algorithm** (wheel law, bar-length law, tube-yaw law, pitch limit, tube geometry in the wheel law, measured vs
  commanded cables, ball pitch/roll hold): checked = the controller's output is used, unchecked = your set-point;
* **steering and lead** (top right): *Set-points* or *Joystick*, and a **Swap lead** button. There is no path follower in the sandbox;
  the lead's speed and curvature come from the set-points, or from the **joystick pad** (drag the red knob: up = forward, down =
  reverse, left = left turn; full-scale speed and curvature are two set-point rows, the curvature defaulting to what the hitches
  can follow). The pad springs back to centre when released unless **Latch** is ticked; **Stop (centre)** centres it; in joystick
  mode the arrow keys move the stick in steps and Backspace centres it. `J` toggles the steering mode, `L` swaps the lead.
  **Swap lead** makes the last trailer (the caboose) the lead: the same controller runs on the mirrored train (`leadswap.py`: bars,
  tube ranges and yaw limits swap ends, left and right swap, own forward is physical -x), so the train is **pulled** the other way, never
  pushed. Swapping stops the lead and centres the stick. The choice survives *Reload XML*;
* **set-points** with -/+ buttons and keys (held keys and held buttons repeat): lead speed, lead curvature, the curvature the followers
  see, an all-wheel speed (for wheel law off), the joystick full-scales, and per hitch the yaw, ball pitch/roll, rear and front bar length;
* a **live readout**: IR hitch angle, bar and tube yaw commanded vs measured, cable commanded vs actual length, wheel commands and the
  follower law's (v, w).

**Sub-windows** (three check boxes under *Windows*; `viewer.show_force_window`, `show_config_window`, `show_param_window` set which
start visible, all `true` by default; closing one just hides it):

* **Forces**: the live force diagram of one hitch. The *Pause on compression* box freezes the physics when any hitch goes into compression.
* **Config files**: every `configs/test/*.toml` with a tick box and an order number. The files load in the listed order, **later
  files win** where two set the same parameter (use the ^ / v buttons to reorder); the window lists those conflicts, shows the
  equivalent `--tests/--set` command line, and can save the current setup (files plus your edits) as a new test file.
* **Parameters**: every parameter the loader reads, with its source (common / controller / test file / manual) in two lists.
  **LIVE** parameters (controller gains, filters, planner, sensors...) apply as soon as you press Enter. **XML-RELOAD**
  parameters change the model itself (geometry, masses, ranges, actuator gains, timestep, friction...); they are only recorded, turn
  orange, and a red *MODEL OUT OF DATE* warning appears until you press **Reload XML**, which rebuilds the model and viewer while
  keeping your set-points and switches. Which list a parameter is in is found by experiment (regenerate the XML with the value
  changed and compare), so it cannot drift out of date. Keys that are in a TOML but never read by the code are marked *unused*
  (usually a typo). Yellow = edited by you; *undo* returns it to the files' value.
  The layout comes from `configs/ui.toml` (the simulator never reads it): parameters are **grouped** (Program control, Path,
  Navigation, Sensors, Controller, Drawbars and cables, Vehicle, Actuators and ground; anything unmatched goes under *Other*),
  booleans get **tick boxes**, parameters with a `[choice]` get **drop-downs** (`controller.active_path` lists the tables under
  `[paths]`; `simulation.integrator`; `drawbar.controller_class`; `drawbar.chassis`), and a `[[link]]` makes parameters move together:
  the algorithm and the chassis type are one choice (A2 commands telescoping bars and yaw tubes that chassis A does not have),
  so picking either sets both. Hover a name (or click a text box) to see the comment from the TOML.
  `[[require]]` rules in the same file are one-way dependencies (e.g. `drawbar.chassis = A` forces `bars.yaw_control = false`;
  ticking `bars.yaw_control` switches to chassis B and A2; `nav.gnss_in_loop` needs `gnss.enabled`), so a combination the code
  rejects cannot be built from the window. **Reload XML** checks the settings first and refuses with the reason (red banner)
  instead of crashing the viewer. Switching the class here does not copy the other preset's own values; use the command line
  for a full preset change.
  `uv run uischema.py` checks `ui.toml` against the real parameter list.

Keys in the window: Left/Right select, Up/Down (or +/-) change, PgUp/PgDn step size, Backspace zero, R reset, Space pause physics.
Default is `--base fixed` (the lead is welded to the world; wheels spin in the air or drive against the hitches). **With the joystick or the lead swap use `--base free`**: with `fixed` the train cannot move, so only the one chassis free to spin shows wheel rotation, whichever end leads, even though every wheel is commanded (the readout and the console say so).
The wheel law only gives different left/right speeds when the lead has a speed: its correction scales with `v`.
See `docs/ALGORITHMS.md` and `docs/architecture.drawio` for what each stage does.

| Option | Effect |
|---|---|
| `--base fixed` (default) | no root joint: the lead trailer is welded to the world, so only the hitches, bars, cables and wheels move |
| `--base planar` | the lead can slide in x and y only (no rotation or lifting) |
| `--base free` | normal free vehicle |
| `--no-friction` | floor friction 0 **and** `condim=1` on every geom. MuJoCo uses the larger friction of the two geoms in contact, so zeroing the floor alone would not be enough |

Example: `uv run main.py A2 --view --no-friction --tests 1-`

### Impulse / step response (`--drive`)
Replaces the lead's path following with an open-loop profile; the follower algorithm runs unchanged. Spec:
`start_s:end_s:speed_mps:curvature_per_m,...` (curvature > 0 = left turn; outside every window the lead stands still).
Handy two-trailer set-up: test file `t_two_trailers`. Examples:

| Experiment | `--drive` |
|---|---|
| Straight, 0.5 s curvature impulse, straight | `0:3:1.0:0,3:3.5:1.0:0.25,3.5:15:1.0:0` |
| Speed step 0.5 → 1.0 m/s | `0:4:0.5:0,4:15:1.0:0` |
| Constant left turn | `0:15:1.0:0.15` |

Watch `joint1/yaw_cmd_deg` vs `joint1/yaw_meas_deg`, `trailer2/*`, `tension/*`. In drive mode the followers use the lead's
steering history (there is no path to take a reference from). Add `--set controller.start_ramp_s=0` for a sharp start.

### Sign-convention self-check (`--selfcheck`)
Short open-loop moves in the real model with PASS/FAIL verdicts: hinge command sign, follower displacement, and a whole-chain
left and right turn. Conventions: x forward, y left, z up, yaw counter-clockwise positive; a follower's yaw relative to its
leader is **negative in a left turn**; in a left turn the **right** wheel is faster.

## 2. Configuration layers

1. `configs/common.toml`: shared hardware, sensors, test courses.
2. `configs/<Preset>.toml`: controller-specific values (deep-merged over common).
3. Test files (`configs/test/*.toml`), in the order named; later files win. A `[test]` table may hold `TestName` (written to the CSV header) and `duration_s`.
4. `--set section.key=value` (TOML syntax, repeatable): beats everything.

### Test sequence grammar (`--tests`)
`<seconds>(-|+)<file>[,<file>...]` groups, comma-joined. `-` resets to defaults before loading the files, `+` keeps the files
from the previous group. Duration = the number, else the file's `[test] duration_s`, else 30 s. Each group runs a fresh model.
Example: `20-20+t_wide_uturn`.

## 3. How the control works

* **What the controller is told about the lead:** by default the simulator's TRUE position and heading (ideal). With
  `[nav] gnss_in_loop = true` (test files `t_gnss_in_loop`, `t_gnss_cheap`, `t_gnss_outage_in_loop`) it gets `navfilter.py`'s
  estimate instead: position dead-reckoned on wheel odometry and pulled towards each GNSS fix (latency-compensated); heading from the
  lead's gyro, corrected by the GNSS course over ground (flipped in reverse), with the gyro offset learned online. A lost fix is
  dead-reckoned. Channels `nav/pos_err_m`, `nav/hdg_err_deg`, `nav/fix_valid` log the estimate's error; `pose/x_m`, `pose/y_m`
  stay the TRUTH, so the path error then includes the sensor error. Start-up alignment is taken from the true pose; skid (course
  not equal to heading) and the antenna lever arm are not modelled.
* **Lead steering:** pure pursuit on the planned path. Lookahead = max(`lookahead_dist_m`, `lookahead_gain_s` × speed).
  The curvature is low-passed and slew-limited in the distance domain (`curv_filter_m`, `curv_rate_limit_per_m`).
* **Path planner:** rounds waypoint corners with arcs and caps curvature at what the hitches can follow
  (`planner_margin` × the hitch yaw range). It warns when waypoints are too tight (e.g. `u_turn_180`; use `u_turn_wide`).
* **Followers follow an idealised path** (`follow_ideal_path`): their hinge commands and wheel law use the curvature of the
  smooth planned path at the lead's smoothed progress along it (monotone, rate-limited, `ref_progress_gain`), not the lead's
  own steering history. The lead's position matters only through that progress, so a wiggling lead does not wiggle the
  train. Before the start and after the end the reference is straight, so a stationary train holds a stable, defined
  posture. `t_follow_lead_history` restores the old behaviour.
* **Follower wheel speeds** (`controller.wheel_law.use_ir_yaw`): from the hitch kinematics and the measured IR yaw; followers never drop
  below `follower_min_speed_frac` of the lead's speed.
* **Follower stall guard:** followers stop if the lead is commanded to move but (by GNSS speed) is not.
* **Sensors (simulated):** IR camera (relative RPY of each trailer; perfect by default), BMI088 IMU per trailer, ZED-F9P-class
  RTK GNSS on the lead. IMU and GNSS are logged; only the GNSS speed feeds the stall guard. Test files
  `t_ideal_sensors` → `t_real_sensors` → `t_rough_field` stage the noise.
* **Mechanical checks at build time:** the build prints `[bars] WARNING` lines for rod/tube overlap and tube packaging.

## 4. Command-line options
<!-- BEGIN:cli -->
<!-- AUTO-GENERATED by make_readme.py (uv run make_readme.py / make docs). Edit the TOMLs, cli.py or make_readme.py, not this block: it is overwritten. -->
| Option | Description |
|---|---|
| `preset` | preset = algorithm and its chassis: A1 (fixed drawbars), A2 (variable drawbars with cables), A3 (brace bar, no cables) or A4 (A2 on the hanging chassis) |
| `--tests SPEC` | test sequence, e.g. 200-a,b,c,100-d,e,100+f,g  (seconds, then - = reset to defaults / + = keep previous files, then files in configs/test/; each group runs once its files are loaded) |
| `--set SECTION.KEY=VALUE` | override one config value (TOML syntax); beats every test file. Repeatable. |
| `--plotjuggler` | launch PlotJuggler (off by default) |
| `--freecad` | animate the FreeCAD train from the simulation (starts FreeCAD; needs make parts first) |
| `--selfcheck` | measure the sign conventions with short open-loop moves, then exit |
| `--no-bug` | with --selfcheck: a failure does not raise a bug issue |
| `--view` | MANUAL review: show the model (preset + the first --tests group) with physics running and every actuator on keyboard hot keys (listed on screen); no controller, CSV or PlotJuggler |
| `--base` | with --view (default fixed): 'fixed' welds the lead trailer to the world (only hitches/bars/wheels move), 'planar' lets it slide in x and y only, 'free' is normal |
| `--no-friction` | with --view: frictionless floor (floor friction 0 and condim=1 on all geoms) |
| `--dump-xml FILE` | with --view: also write the generated MJCF to FILE |
| `--drive SPEC` | open-loop lead profile for impulse/step-response tests: start:end:speed:curvature,... (replaces path following; followers run their normal algorithm) |
| `--ir-camera` | close the cable pitch/roll trim on the simulated IR camera readings (same as --set controller.ball_hold_ir.enabled=true); the sensor model itself is set in [ir_camera] |
| `--speed X` | speed up: runs (--tests, normal) go X times real time (0 = as fast as possible, the 3D view redrawn at [viewer] ui_hz); with --view it is the physics steps per frame (0 = automatic). Same as --set viewer.speed=X / viewer.steps_per_frame=X |
| `--no-viewer` | run headless, faster than real time |
<!-- END:cli -->

## 5. Parameter reference
<!-- BEGIN:params -->
<!-- AUTO-GENERATED by make_readme.py (uv run make_readme.py / make docs). Edit the TOMLs, cli.py or make_readme.py, not this block: it is overwritten. -->
Value shown = `common.toml`; the A2 / A1 columns show an algorithm-specific override (blank = inherits).

### `[geometry]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `num_trailers` | 2 |  |  |  |
| `ball_joint_limit_deg` | 45.0 | 55.0 |  |  |
| `ball_joint_damping` | 12.0 |  |  |  |

### `[tank_slosh]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `water_liters_per_trailer` | 120.0 |  |  |  |
| `slosh_mass_fraction` | 0.60 |  |  |  |
| `slosh_pendulum_len_m` | 0.18 |  |  |  |
| `slosh_roll_stiffness` | 65.0 |  |  |  |
| `slosh_pitch_stiffness` | 35.0 |  |  |  |
| `slosh_damping` | 18.0 |  |  |  |
| `slosh_roll_limit_deg` | 35.0 |  |  |  |
| `slosh_pitch_limit_deg` | 30.0 |  |  |  |

### `[actuators]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `lead_wheel_kv` | 45.0 |  |  |  |
| `trailer_wheel_kv` | 35.0 |  |  |  |
| `capstan_kp` | 20000.0 |  |  |  |
| `capstan_kv` | 500.0 |  |  |  |
| `capstan_max_pull_n` | 6000.0 |  |  |  |
| `bar_slide_damping` | 300.0 |  |  | telescoping bar slide joints, N*s/m |
| `cable_strength` | 1.0 | 1.0 |  | scale on cable force, stiffness and damping: 1 = as built, 0 = no cables |
| `cable_damping` | 200.0 |  |  | hitch cable (tendon) damping |
| `cable_width_m` | 0.005 |  |  | drawn thickness of the cables |

### `[controller]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `active_path` | "u_turn_orchard" | "u_turn_orchard" |  |  |
| `goal_tol_m` | 0.25 |  |  |  |
| `follow_ideal_path` | true |  |  | followers take curvature from the smooth planned path (at the lead's progress), not the lead's own steering history |
| `ref_smooth_m` | 1.0 |  |  | moving-average length of the reference curvature (m) |
| `ref_progress_gain` | 1.5 |  |  | reference progress is limited to this x the distance the lead really travels |
| `lookahead_gain_s` | 2.0 |  |  | lookahead = max(lookahead_dist_m, gain x speed): keeps the steering loop stable |
| `curv_filter_m` | 0.5 |  |  | low-pass on the curvature command, in metres travelled (0 = off) |
| `curv_rate_limit_per_m` | 0.6 |  |  | max curvature change per metre travelled (0 = off) |
| `planner_enabled` | true |  |  | Round waypoint corners with arcs and cap curvature at what the hitches can follow |
| `planner_margin` | 0.85 |  |  | fraction of the hitch yaw range the planner may use |
| `planner_hitch_model` | "legacy" |  |  | "legacy" = hitch_angle formula; "three_part" = tube / yaw pin / tube model (tracking + chassis clearance), yaw-tube build only |
| `planner_spacing_m` | 0.05 |  |  |  |
| `planner_radius_cap_m` | 8.0 |  |  |  |
| `ref_dev_gain` | 1.0 |  |  | share of the lead's deviation from the ideal path passed to followers (0 = pure ideal path) |
| `ref_dev_filter_m` | 2.0 |  |  | distance low-pass on that deviation, m |
| `ref_dev_max` | 0.35 |  |  | clip on the deviation curvature, 1/m |
| `planner_runout_m` | 3.0 |  |  | straight extension past the goal so the lookahead never collapses onto it; the train still stops at the real goal |
| `guard_enabled` | true |  |  | Followers stop if the lead is commanded to move but isn't (blocked/collided) |
| `guard_stall_ratio` | 0.3 |  |  | stalled when measured lead speed < this x commanded ... |
| `guard_stall_time_s` | 0.5 |  |  | ... for this long |
| `guard_release_ratio` | 0.6 |  |  | resume when lead speed recovers above this x commanded |
| `guard_min_cmd_mps` | 0.15 |  |  |  |
| `retension_guard` | false |  |  | COMPRESSION = FAILURE: when a hitch's cable-tension sum drops below its resting value the trailer behind is slowed at once |
| `retension_baseline_s` | 0.5 |  |  | resting cable sum is learned over the first this-many seconds |
| `retension_thresh_n` | 30.0 |  |  | compression declared this many N below the baseline |
| `retension_gain_per_n` | 0.005 |  |  | follower speed scale falls by this per N beyond the threshold |
| `retension_min_scale` | 0.5 |  |  |  |
| `retension_release_s` | 1.0 |  |  | recovery time from the minimum scale back to 1 |
| `guard_ramp_s` | 0.5 |  |  | follower speed ramps to/from zero over this long |
| `start_ramp_s` | 2.0 |  |  | Wheel speed ramps 0 -> full over this long (0 = step). Avoids a launch torque kick. |
| `cross_track_gain` | 0.55 |  |  | Pulls trailing axles onto the path (rad per meter of lateral error) |
| `joint_angle_kp` | 0.35 |  |  | IR-camera joint angle P-trim against cable/tire scrub |
| `joint_yaw_sign` | – | 1.0 |  | follower yaw relative to its leader is negative in a left turn |
| `levels_trail` | – | "measured" |  | the followers' path: "measured" = where the lead really went (breadcrumbs), "commanded" = its commanded-curvature history |
| `levels_kx` | – | 1.0 |  | L3 along-track gain (1/s) |
| `levels_ky` | – | 1.0 |  | L3 cross-track gain (1/m^2) |
| `levels_kth` | – | 1.0 |  | L3 heading gain (1/s) |
| `control_levels` | – | true |  | layered control (snake_levels.py): wheels turn the path, bars from the desired poses; false = old law |
| `v_center_mps` | – | 1.05 | 1.15 |  |
| `lookahead_dist_m` | – | 1.60 | 1.65 |  |
| `max_curvature` | – | 0.55 | 0.42 |  |
| `yaw_gain` | – | -1.00 | -1.35 |  |
| `actuator_lead_offset_m` | – | 0.35 | 0.40 |  |

### `[controller.wheel_law]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `min_speed_frac` | 0.3 |  |  | followers never stall below this fraction of the lead's speed |
| `max_speed_frac` | 2.0 |  |  | ... nor exceed this multiple of it |
| `max_yaw_rate` | 3.0 |  |  | rad/s limit on the yaw rate the  follower wheel law may ask for |
| `use_ir_yaw` | – | true |  | follower wheel speeds from the measured (IR) joint yaw and hitch kinematics |

### `[controller.tube_geometry]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | true |  |  | yaw-tube build: follower wheel speeds use the ball's true (off-axis) position from the tube yaws and bar lengths |

### `[controller.cable_measured]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | true |  |  | yaw-tube build: size the hitch cables for the MEASURED tube angles (false = commanded, the old behaviour) |

### `[controller.pitch_limit]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | true |  |  | chassis B (A2): shorten the bars when hitch pitch would put a bar end on the ground |
| `ground_margin_m` | 0.06 |  |  | clearance kept under the bars, m |

### `[controller.ball_hold_ir]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | false |  |  | true (or --ir-camera) trims cable pitch/roll from the IR camera readings; false = held at zero |

### `[simulation]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `udp_host` | "127.0.0.1" |  |  |  |
| `udp_port` | 9870 |  |  |  |
| `stream_hz` | 50.0 |  |  |  |
| `save_csv_log` | true |  |  |  |
| `launch_plotjuggler` | false |  |  | true (or --plotjuggler) starts PlotJuggler automatically; UDP streaming stays on |
| `plotjuggler_keep_open` | false |  |  | leave PlotJuggler open after a run; the next run reuses it, and restarts it only if its layout changed |
| `post_stop_log_sec` | 2.0 |  |  |  |
| `timestep_s` | 0.002 |  |  | MuJoCo step (needs an XML reload in --view) |
| `integrator` | "RK4" |  |  | RK4, Euler, implicit or implicitfast |
| `gravity_mps2` | 9.81 |  |  |  |

### `[terrain]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `ground_friction` | [0.85, 0.005, 0.0005] |  |  | sliding, torsional, rolling (the floor geom) |
| `rough_height_mm` | 0.0 |  |  | rough ground: height from the bottom of the hollows to the top of the rises (0 = flat). Needs a model reload |
| `rough_spacing_m` | 1.0 |  |  | rough ground: distance between one rise and the next (PLACEHOLDER) |
| `rough_seed` | 1 |  |  | rough ground: which random surface; the same number gives the same ground |
| `climb_height_m` | 0.0 |  |  | slow climb along +x from the start: how much it rises (field: 2 m). Needs a model reload |
| `climb_length_m` | 30.0 |  |  | slow climb: the distance it takes |
| `mound_height_m` | 0.0 |  |  | one mound (field's biggest: 0.75). 0 = none |
| `mound_x_size_m` | 5.0 |  |  | mound: its size along x, the way the train starts off |
| `mound_y_size_m` | 3.0 |  |  | mound: its size across |
| `mound_x_m` | 7.0 |  |  | mound: where its middle is |
| `mound_y_m` | 0.0 |  |  |  |
| `stick_count` | 0 |  |  | sticks scattered over the first 14 m |
| `stick_diameter_mm` | 30.0 |  |  |  |
| `test_blocks` | true |  |  | the three low blocks on the first straight (rut_1 to rut_3) |

### `[viewer]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `camera_distance_m` | 6.0 |  |  |  |
| `camera_azimuth_deg` | 90.0 |  |  |  |
| `camera_elevation_deg` | -45.0 |  |  |  |
| `lead_speed_mps` | 0.0 |  |  | --view starts with the lead at this speed (the wheel law's straightening needs v > 0; raise it in the window) |
| `pause_on_compression` | false |  |  | --view: freeze the physics the moment any hitch is pushed (compression); Space resumes (also a tick box) |
| `meshes` | false |  |  | --view: draw the CAD meshes (STL exported from FreeCAD by Subdesigns/freecad_export_stl.fcmacro) in place of the box chassis and cylinder wheels; collision shapes stay simple. Needs a model reload |
| `mesh_dir` | "" |  |  | folder of the STL files (blank = the 'meshes' folder next to the FreeCAD binaries) |
| `plates` | false |  |  | --view TEST RIG: a tiltable frictionless plate under each chassis, each chassis tethered at its centre. Needs a model reload. Sets the open-loop switches (wheel/bar laws off) |
| `plate_height_m` | 0.12 |  |  | rig: plate surface height at its pivot (the chassis start this much higher) |
| `plate_height_max_m` | 3.0 |  |  | rig: top of the plate height sliders (spacing x tan(slope) for a continuous slope: about 1.4 m for A2 at 20 deg) |
| `plate_height_rate_mps` | 0.10 |  |  | rig: how fast a plate height follows its set-point (m/s) |
| `test_windows` | true |  |  | runs (--tests, normal): open the Forces and Levels windows (F2 / F6 hide or show them) |
| `speed` | 1.0 |  |  | runs (--tests, normal; not --view): speed against real time, 1 = real time, 0 = as fast as possible (3D view redrawn at ui_hz). Set with --speed |
| `plate_rate_dps` | 5.0 |  |  | rig: how fast a plate follows its roll/pitch set-point (deg/s) |
| `plate_friction` | 0.02 |  |  | rig: sliding friction of the plates (their contact priority beats the wheels' mu) |
| `tether_k` | 5000.0 |  |  | rig: horizontal tether at the chassis centre, stiffness (N/m): holds the chassis on its plate, leaves pitch, roll and height free |
| `tether_c` | 600.0 |  |  | rig: ... damping (N*s/m) |
| `tether_yaw_k` | 2500.0 |  |  | rig: yaw tether stiffness (N*m/rad) |
| `tether_yaw_c` | 250.0 |  |  | rig: yaw tether damping (N*m*s/rad) |
| `steps_per_frame` | 0 |  |  | --view speed: physics steps per frame (0 = automatic, as many as keep up with real time). Also set live in the control window |
| `max_steps_per_frame` | 20 |  |  | --view: cap for the automatic setting; the controller runs once per frame, so its period is this x timestep |
| `ui_hz` | 15.0 |  |  | --view: redraw rate of the Tk windows, charts and 3D view (0 = every frame: much slower than real time). Raise it to see more detail |
| `show_force_window` | true |  |  | --view sub-windows: live force diagram, config-file list, all parameters (also toggled in the control window) |
| `show_config_window` | true |  |  |  |
| `show_param_window` | true |  |  |  |
| `show_bar_overlay` | false |  |  | orange/green debug lines for commanded/measured bar direction |

### `[paths]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `paddock_turn` | [ |  |  |  |
| `u_turn_wide` | [ |  |  |  |
| `u_turn_180` | [ |  |  |  |
| `u_turn_orchard` | [ |  |  |  |

### `[imu]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | true |  |  | One 6-axis IMU per trailer (Bosch BMI088). Values are datasheet figures; sample-and-hold at rate_hz. |
| `rate_hz` | 400 |  |  |  |
| `acc_noise_ug_rthz` | [160.0, 160.0, 190.0] |  |  | X, Y, Z (+-3 g range) |
| `acc_bw_hz` | 145.0 |  |  |  |
| `acc_offset_mg` | 20.0 |  |  |  |
| `acc_range_g` | 6.0 |  |  |  |
| `gyro_noise_dps_rthz` | 0.014 |  |  |  |
| `gyro_bw_hz` | 116.0 |  |  |  |
| `gyro_offset_dps` | 1.0 |  |  |  |
| `gyro_g_sens_dps_per_g` | 0.1 |  |  |  |
| `gyro_range_dps` | 500.0 |  |  |  |
| `vibration_g_rms` | 0.0 |  |  | add broadband accelerometer vibration (engine / cutter blade) |
| `seed` | 1 |  |  |  |

### `[loadcell]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | true |  |  | Cable load cells at the fixed end of each cable (signed, N). The optional bar cell measures axial force through the bar. |
| `noise_n` | 1.0 |  |  | rms noise |
| `resolution_n` | 0.5 |  |  | quantisation step |
| `range_n` | 1000.0 |  |  | saturates beyond +-this |
| `bw_hz` | 50.0 |  |  | one-pole low-pass |
| `seed` | 3 |  |  |  |
| `bar_enabled` | false |  |  | optional bar axial-force reading, computed from the simulator's interaction force (nothing is added to the model); yaw-tube build only |
| `bar_force_sign` | 1.0 |  |  | -1 if a pull on the hitch reads negative (confirm with a tow test; compare_loads.py reports the slope sign) |

### `[gnss]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | true |  |  | Lead-trailer RTK GNSS (u-blox ZED-F9P class). Feeds the follower stall guard's speed; with [nav] gnss_in_loop = true it also gives the controller its position and heading. |
| `rate_hz` | 10 |  |  |  |
| `latency_s` | 0.1 |  |  |  |
| `pos_noise_m` | 0.014 |  |  |  |
| `bias_m` | 0.01 |  |  | slowly varying position error (std) |
| `bias_tau_s` | 10.0 |  |  |  |
| `vel_noise_mps` | 0.05 |  |  |  |
| `outages_s` | [] |  |  | e.g. [[10.0, 14.0]] = no fix from t=10 to 14 s |
| `seed` | 2 |  |  |  |

### `[nav]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `gnss_in_loop` | false |  |  | false: the simulator's true pose (ideal). true: the GNSS + gyro + odometry estimate |
| `use_gyro` | true |  |  | heading from the lead's gyro, corrected by the GNSS course; false = course only |
| `min_course_speed_mps` | 0.15 |  |  | below this speed the GNSS course is ignored (too noisy) |
| `course_tau_s` | 2.0 |  |  | how fast the GNSS course corrects the gyro heading |
| `pos_gain` | 0.5 |  |  | share of each GNSS fix blended into the position estimate |

### `[ir_camera]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `noise_std_deg` | 0.0 |  |  | Gaussian noise per axis (deg) |
| `latency_s` | 0.0 |  |  | measurement delay (s) |
| `quantization_deg` | 0.0 |  |  | output resolution (deg); 0 = none |
| `seed` | 0 |  |  |  |

### `[mass_layout]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `battery_mass_kg` | 0.0 |  |  | part of trailer_dry_mass_kg, modelled as its own block (kg) |
| `water_rigid_z_m` | 0.06 |  |  | height of the non-sloshing water block above the chassis centre (m) |

### `[bars]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `min_engagement_m` | 0.10 |  |  | build check: minimum rod-in-tube overlap at full extension (m) |
| `yaw_control` | – | true |  | Each drawbar sits in a tube that pivots (yaw) near the trailer edge. The simulation commands the tube yaw angle directly (the real build drives it with pull/pull cables); the bar length is the separate slider actuator. The ball joint between the two bar tips is passive, and the 4 trailer-to-trailer cables are kept as on chassis A. Values below are PLACEHOLDERS - replace with the real build. |
| `rear_yaw_range_deg` | – | [-25.0, 25.0] |  | commanded yaw range of each rear tube (rear bar of trailer n) |
| `front_yaw_range_deg` | – | [-25.0, 25.0] |  | commanded yaw range of each front tube (front bar of trailer n+1) |
| `pivot_inset_m` | – | 0.05 |  | tube pivot sits this far inside the chassis end |
| `tube_outward_m` | – | 0.60 |  | TOx: tube length outward of the pivot. Bar reach from the pivot: TOx .. 2*TOx + Cx - pivot_inset - min_engagement (bars 1.00 .. 1.90 m from the chassis centre; was a fixed 1.00 .. 1.50) |
| `pin_spacing_m` | – | 0.158 |  | coupling part: pitch pin to yaw pin (Balljoint part.fcmacro). 0 = the old single ball joint. Bar lengths are measured to the YAW pin |
| `coupling_yaw_range_deg` | – | 85.0 |  | yaw pin travel either side of straight |
| `coupling_swivel_range_deg` | – | 45.0 |  | roll swivel travel either side of straight |
| `yaw_kp` | – | 400.0 |  | tube yaw position actuator gain (N*m per rad) |
| `yaw_kv` | – | 20.0 |  | tube yaw actuator damping (N*m per rad/s) |
| `yaw_max_torque_nm` | – | 200.0 |  |  |
| `yaw_damping` | – | 2.0 |  | passive hinge damping |
| `yaw_hinge_margin_deg` | – | 5.0 |  | hinge stop sits this far beyond the commanded range |

### `[drawbar]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `controller_class` | – | "A2Controller" | "A1Controller" |  |
| `chassis` | – | "A2" | "A1" |  |
| `yaw_angle_range_deg` | – | [-40.0, 50.0] | [-38.0, 38.0] | rear_bar_range_m / front_bar_range_m are not used: [bars] tube_outward_m derives them (config.derived_bar_range_m). Limit on the commanded trailer-to-trailer yaw per hitch (rear bar yaw + front bar yaw + ball yaw). The per-bar tube limits are in [bars] below; ball_joint_limit_deg is the physical stop on the ball. |
| `telescoping_kp` | – | 18000.0 | 15000.0 |  |
| `telescoping_kv` | – | 900.0 | 800.0 |  |
| `telescoping_max_force_n` | – | 8000.0 | 8000.0 |  |
| `hitch_joint` | – |  | "yaw_roll" | yaw hinge at c1rdby, rigid bar, roll hinge at c2fdbo (design.xml A1-chassisroll); "ball" = old passive ball joint |
| `rear_bar_range_m` | – |  | [0.80, 0.80] |  |
| `front_bar_range_m` | – |  | [0.80, 0.80] |  |

### `[controller.pose_corr]`

| Key | Default | A2 | A1 | Description |
|---|---|---|---|---|
| `enabled` | – | true |  | L3: also null the measured-vs-desired pose error (needs measured poses: --view sandbox only so far; always on while the Levels window is in manual mode) |

<!-- END:params -->

Parameters that exist only in `[mass_layout]` when set: `battery_z_m` (battery height; unset = axle height) and
`slosh_pivot_z_m` (slosh pendulum pivot; unset = chassis top + pendulum length).

## 6. Test files
<!-- BEGIN:tests -->
<!-- AUTO-GENERATED by make_readme.py (uv run make_readme.py / make docs). Edit the TOMLs, cli.py or make_readme.py, not this block: it is overwritten. -->
| File | What it does | Overrides |
|---|---|---|
| `example_softstart_off` | Hard launch (no soft start).  | controller.start_ramp_s=0.0 |
| `example_stationary` | Stationary, level cables. Example test file: any section/key from common.toml or the controller toml can be overridden here. [test] is special: TestName is written to the CSV header; duration_s is how long to run (an explicit seconds value in --tests, e.g. 200-example_stationary, takes precedence). | controller.v_center_mps=0.0, controller.ball_hold_ir.enabled=false |
| `soft_start_on` | Soft start on (2 s ramp). Wheel speed ramps from 0 to full over 2 s instead of stepping (avoids the launch torque kick). Compare against example_softstart_off. If it works it is already the default in common.toml. | controller.start_ramp_s=2.0 |
| `t_axle_above_cg` | Axle above CG (+0.06).  | geometry.wheel_z_offset_m=0.06 |
| `t_axle_at_cg` | Axle at chassis centre. Axle at chassis-centre height instead of 0.14 m below it (CG above the axle is pitch-unstable per cart). The trailer body height follows automatically. Try +0.06 for CG below the axle (pendulum-stable). | geometry.wheel_z_offset_m=0.0 |
| `t_ball_damping` | Ball damping 200. Heavy damping on the ball joint (default 12) to damp relative pitch/roll between carts. | geometry.ball_joint_damping=200.0 |
| `t_batt_low` | Batteries on the chassis floor (-0.10). Batteries mounted low on the chassis floor (-0.10 m) instead of following the axle height. Lets the axle stay higher without raising the CG. Use together with t_real_layout and a wheel file. | mass_layout.battery_z_m=-0.10 |
| `t_batt_under` | Batteries slung low (-0.15). Batteries slung low, under the axle line and between the wheels (-0.15 m from the chassis centre) so the 65 kg sits as low as the ground clearance allows. Use with t_real_layout and a wheel file. | mass_layout.battery_z_m=-0.15 |
| `t_big_wheels_marginal` | Wheels 0.25 m, axle +0.04 (axle at CG). Axle just at the CG height (neutral pitch stability): body height 0.21 m. | geometry.wheel_radius_m=0.25, geometry.wheel_z_offset_m=0.04 |
| `t_big_wheels_r30` | Wheels 0.30 m, axle +0.08 (CG below axle, 0.10 m clearance). Same idea as t_big_wheels_stable but with ground clearance for the 5 cm ruts (chassis bottom was only 0.05 m up and snagged on them). Radius 0.30, axle +0.08 above the chassis centre: body height 0.22 m, chassis bottom 0.10 m off the ground, CG ~0.04 m below the axle. | geometry.wheel_radius_m=0.30, geometry.wheel_z_offset_m=0.08 |
| `t_big_wheels_stable` | Wheels 0.25 m, axle +0.08 (CG below axle). Each cart's CG is ~0.04 m above the chassis centre; the default axle is 0.14 m BELOW it, so a cart is an inverted pendulum. Bigger wheels let the axle sit ABOVE the CG without the chassis touching the ground: body height = radius - offset = 0.17 m, chassis bottom 0.05 m off the ground, CG ~0.04 m below the axle. | geometry.wheel_radius_m=0.25, geometry.wheel_z_offset_m=0.08 |
| `t_follow_lead_history` | Old follower reference: replay the lead's own steering history instead of the smooth planned path (A/B). | controller.follow_ideal_path=false |
| `t_gnss_cheap` | GNSS in the loop, cheap receiver (10-30 cm). GNSS in the loop with a cheap standalone receiver (10-30 cm class): 10 cm white noise plus a 20 cm slowly wandering bias. The bias moves the whole path sideways (the train keeps its shape); the white noise is what disturbs the steering. | nav.gnss_in_loop=true, gnss.pos_noise_m=0.10, gnss.bias_m=0.20, gnss.bias_tau_s=30.0, gnss.vel_noise_mps=0.10 |
| `t_gnss_in_loop` | GNSS in the loop (RTK). The controller is told the lead's position and heading from the simulated RTK GNSS + gyro + odometry (navfilter.py) instead of the true pose. Compare the tail swing and path error with the same run without this file. | nav.gnss_in_loop=true |
| `t_gnss_outage` | Lead GNSS fix lost 8-12 s: guard must hold (not trip) and the run should carry on. | gnss.outages_s=[[8.0, 12.0]] |
| `t_gnss_outage_in_loop` | GNSS in the loop, fix lost 8-12 s. GNSS in the loop with the fix lost from 8 s to 12 s: dead reckoning on odometry and the gyro (the gyro drifts). | nav.gnss_in_loop=true, gnss.outages_s=[[8.0, 12.0]] |
| `t_ideal_hitch` | ideal light hitch rig. "Ideal" hitch-mechanics rig: nearly massless trailers, no water, light wheels. Use with  --view --base fixed --no-friction. Mass cannot be exactly zero: MuJoCo rejects zero-mass moving bodies, and a near-zero mass against stiff actuators makes the integration stiff. These are the lightest values that stay sensible with the default actuator gains (untested in MuJoCo). | geometry.lead_dry_mass_kg=10.0, geometry.trailer_dry_mass_kg=10.0, geometry.wheel_mass_kg=0.5, tank_slosh.water_liters_per_trailer=0.0 |
| `t_ideal_sensors` | Stage 1: perfect instruments. Any steering/path-following problem seen with this file is a control or physics problem, not a sensor problem. | ir_camera.noise_std_deg=0.0, ir_camera.latency_s=0.0, ir_camera.quantization_deg=0.0, imu.acc_noise_ug_rthz=[0.0, 0.0, 0.0], imu.acc_offset… |
| `t_no_dev` | Return-leg experiment: followers follow the pure ideal path (no share of the lead's deviation from it). | controller.ref_dev_gain=0.0 |
| `t_no_slosh` | Slosh cut 60x. Is the sloshing water driving the pitch mode? The moving mass is cut 60x (72 kg -> 1.2 kg) and its stiffness/damping are cut by the same factor, so the pendulum keeps its time constants (a tiny mass with the default damping is numerically unstable at a 2 ms step) but barely pushes on the carts. The water is not removed: the other 98% becomes fixed mass. | tank_slosh.slosh_mass_fraction=0.01, tank_slosh.slosh_roll_stiffness=1.08, tank_slosh.slosh_pitch_stiffness=0.58, tank_slosh.slosh_damping=… |
| `t_old_cables` | Return-leg experiment: size the hitch cables for the COMMANDED tube angles (behaviour before 24bcc2e). | controller.cable_measured.enabled=false |
| `t_planner_off` | Old behaviour: raw waypoint polyline, curvature clipped only by max_curvature. | controller.planner_enabled=false |
| `t_real_layout` | Real mass layout (batt at axle, water mid). Real mass layout, per cart: 110 kg dry INCLUDING a ~65 kg battery (10 kWh Li, 54 V) in a layer at axle height; 100 L of water spread over the full chassis footprint, so its centre is about the chassis centre. Water is nearly a full tank, so only 30% is modelled as slosh, hanging from a pivot at +0.12 m (bob at the centre). stiffness/damping scaled with the smaller slosh mass (30 kg vs 72 kg) so the pendulum stays well-conditioned | geometry.trailer_dry_mass_kg=110.0, mass_layout.battery_mass_kg=65.0, mass_layout.water_rigid_z_m=0.0, mass_layout.slosh_pivot_z_m=0.12, ta… |
| `t_real_sensors` | Stage 2: realistic instruments (IR camera noise, delay and quantisation; BMI088 and ZED-F9P figures are the defaults). Compare against t_ideal_sensors: the difference is what the sensors cost you. | ir_camera.noise_std_deg=0.3, ir_camera.latency_s=0.05, ir_camera.quantization_deg=0.1 |
| `t_rough_field` | Stage 3: add engine/cutter-blade vibration on the IMU on top of t_real_sensors. | imu.vibration_g_rms=0.3 |
| `t_short_bars` | short tube 0.40 m. Shorter telescoping bars: a shorter tube (TOx 0.40 m instead of 0.60 m). The range is derived from the tube geometry (config.derived_bar_range_m): pivot 0.40 m from the centre, so bars 0.80 .. 1.50 m from the chassis centre. Needs a rebuild: set at startup only. | bars.tube_outward_m=0.40 |
| `t_slow_unwind` | Return-leg experiment: slower and with gentler curvature changes, so the chain has time to unwind after the U. | controller.v_center_mps=0.7, controller.curv_rate_limit_per_m=0.3 |
| `t_stiff_cables` | Stiff + preloaded cables. Stiffer cables and ~900 N preload so top AND bottom cables stay taut (currently ~4 N, top cables go slack). | geometry.cable_preload_offset_m=0.015, actuators.capstan_kp=60000.0 |
| `t_twitchy_old` | Old steering: fixed 1.6 m lookahead, raw curvature, followers may stall. For A/B against the smoothed default. | controller.lookahead_gain_s=0.0, controller.curv_filter_m=0.0, controller.curv_rate_limit_per_m=0.0, controller.wheel_law.min_speed_frac=0.0 |
| `t_two_trailers` | Two-trailer train: the simplest set-up for impulse / step-response studies (use with --drive). | geometry.num_trailers=2 |
| `t_w30_p03` | Wheels 0.30 m, axle +0.03 (clearance 0.15). Wheels 0.30 m, axle 0.03 m ABOVE the chassis centre (batteries ride with the axle): body height 0.27 m, chassis clearance 0.15 m. Use together with t_real_layout. | geometry.wheel_radius_m=0.30, geometry.wheel_z_offset_m=0.03 |
| `t_w35_p03` | Wheels 0.35 m, axle +0.03 (clearance 0.20). Wheels 0.35 m, axle 0.03 m ABOVE the chassis centre: body height 0.32 m, chassis clearance 0.20 m (= original). | geometry.wheel_radius_m=0.35, geometry.wheel_z_offset_m=0.03 |
| `t_walk_cable_load` | Walking pace 4.4 km/h, cable sizing (anchors 200/150 mm, bar load logged). Cable-actuator sizing run: walking pace plus 10 % (4.4 km/h = 1.22 m/s) round the orchard U-turn, with the cable anchors at the planned hitch dimensions (200 mm either side of the bar, +-150 mm above/below it) and the bar axial load logged. Read the result with:  uv run cable_sizing.py sim_test_log.csv Logs per hitch: joint<N>/bar_axial_true_N (noise-free) and bar_axial_N (through the load cell), the four cable tensions (joint<N>/tension_<corner>_N, loadcell_<corner>_N) and the cable lengths (joint<N>/cable_<corner>_meas_m). | controller.v_center_mps=1.22, geometry.cable_anchor_y_m=0.20, geometry.cable_anchor_z_m=0.15, loadcell.bar_enabled=true |
| `t_wheel_ir` | Wheel speeds from IR yaw. Follower wheel speeds from the MEASURED joint yaw (IR camera) via the hitch kinematics, instead of from the commanded yaw. Lead follows the pure-pursuit curvature. | controller.wheel_law.use_ir_yaw=true |
| `t_wide_uturn` | Wider U-turn (radius >= ~3.4 m) that the hitch-limited planner can follow without saturating. | controller.active_path="u_turn_wide" |
| `t_yaw_cables_only` | yaw-only cables (anchors at bar height). Cables at bar height: the top and bottom anchors coincide (z = 0), so the four cables become two yaw-only pairs. Cable length then barely depends on ball pitch/roll (about 4 mm and 1 mm per 10 deg instead of ~30 mm for pitch), but the cables no longer restrain pitch or roll at all. Compare the return leg and cable tensions against t_real_layout. | geometry.cable_anchor_z_m=0.0, geometry.cable_anchor_z_low_m=0.0 |
| `t_yaw_flip` | Yaw command sign flipped. Flip the sign of the commanded hinge/ball yaw. The planar kinematics say a follower's yaw relative to its leader is NEGATIVE in a left turn, but the controller yaw is positive for a left turn and was sent to the hinges unchanged, bending the hitch the wrong way. | controller.joint_yaw_sign=-1.0 |
<!-- END:tests -->

## 7. The CSV log

Header lines start with `# ` (`log_version`, `git_commit`, `build_tag`, `started`, `controller`, `TestName`,
`test_sequence`, `segment_N`, then the configuration). Columns (a row per sample):

| Prefix | Content |
|---|---|
| `timestamp`, `test/segment`, `test/name` | time and which test segment |
| `pose/*` | lead position and heading |
| `joint<N>/*` | commanded vs measured hinge yaw/pitch/roll, bar lengths, tube yaw and torque |
| `trailer<N>/*` | commanded speed and yaw rate, wheel commands/speeds/torques, pitch, roll, height |
| `lead/*`, `ref/*` | raw and shaped curvature, lookahead; reference-path progress and curvature |
| `imu<N>/*` | simulated accelerometer/gyro and accelerometer tilt |
| `gnss/*` | simulated lead GNSS position, speed, validity, error |
| `guard/*` | follower stall guard scale and lead speed command/measured |
| `tension/*` | cable tension |

## 8. Known issues / open items

* The hinge actuators reach only part of a commanded angle with wheels held (about 10° of a 46° command in `--selfcheck`);
  the chain does not yet turn in the whole-chain self-check. Under investigation with `--view` and `--drive`.
* Telescoping bars keep only ~8 cm of rod in the tube at full extension (build warning); tubes cannot be housed inside the
  chassis (they would meet).
* The IMU is logged only; it does not yet feed control.
* Tyre-skid reduction (a purpose of the variable bar) is not yet studied.

## 9. Change log (newest first)

* **Tyre contact forces in the CSV and PlotJuggler** (`telemetry_pack.wheel_contact_metrics`, used by `main.py` runs and the `--view` recording). Per wheel, summed over its contacts with the ground, from the force MuJoCo solved: `trailerN/wheel_normal_{l,r}_N` (load), `wheel_long_{l,r}_N` (friction along the rolling direction, + = pushing the trailer forward), `wheel_lat_{l,r}_N` (sideways, + = left), `wheel_mu_{l,r}` (the sliding coefficient MuJoCo used: the larger of tyre and ground, so the tyre's default 1.0 beats the ground's 0.85) and `wheel_util_{l,r}` = friction force / (mu x load), about 1 meaning at the friction limit (slipping), 0 with no contact. Read with the existing `wheel_speed_*`, `wheel_cmd_*` and `wheel_torque_*`: high torque, near-zero speed and util well below 1 is a wheel held by the chain; util near 1 with the wheel turning is a tyre skidding. Only sliding friction is active (the tyre geoms are `condim 3`), so the ground's torsional and rolling terms do nothing. `test_wheel_contact.py` checks the force signs and axes against a stand-in for MuJoCo (both geom orders); the real solver values are not yet seen.

* `--view` sandbox: the readout (and the console at start-up) now says when `--base fixed` or `planar` is holding trailer 1. User run, 2026-12-18: with the joystick only the lead's wheels turned, and after Swap lead the same chassis' wheels still turned. Cause: the default `--base fixed` welds trailer 1 to the world, so the train cannot move; all wheels were commanded (the smoke test `test_every_wheel_is_commanded...` checks 6WD with either lead) but only the free-spinning welded chassis shows it, and it is the same chassis after a swap. Not a controller fault; use `--base free`. Whether the followers then roll correctly in real MuJoCo is still to be seen.

* `make animate` no longer passes `-FreeCadPath`, `-AnimateScript` and `-SenderScript` to `animate.ps1`: all three were character-for-character the script's own defaults. The unused `SIM_SCRIPT`, `ANIMATE_SCRIPT`, `SENDER_SCRIPT`, `FREECAD` variables and a stray empty `animate:` line went with them; the recipe is now just the script call (pass the parameters again only to override, e.g. another FreeCAD install). Checked with `make -n animate`; the PowerShell run itself was not (Windows only). Not changed, your call: `animate` still regenerates `Subdesigns/mjmodel.xml` first, which the animation does not read (`mujoco_sender.py` builds the model in memory unless `--model` is given); it is only a gitignored dump for inspection.
* design.xml `A1-chassisroll` confirmed (user, 2026-12-18): roll freedom at c2fdbo, rigid c1rdb-c2fdb join, plus a passive yaw hinge at c1rdby. Expected to adapt to pitch with two chassis; three chassis later. Modelled for A1 (2026-12-18) as `hitch_joint = "yaw_roll"` in `configs/A1.toml` (`yaw_hitch_N`, rigid bar, `roll_hitch_N`; no pitch); `hitch_joint = "ball"` restores the old ball joint. XML built and tested; MuJoCo dynamics not yet run.

* **Joystick steering and lead swap in the `--view` Tk window.** *Steering* selector (Set-points / Joystick), a 200 px joystick pad (up/down = speed, left/right = curvature, spring return or Latch, Stop button, arrow keys move it, `J` toggles), and a **Swap lead** button (`L`): the caboose leads and the train is pulled the other way. The swap runs the unchanged controller on the mirrored train (`leadswap.py`, mapping table in its docstring) and turns its outputs back into physical commands; `sandbox.py` rebuilds the controller on a swap, `manual.py` holds the stick, latch and lead state (kept over *Reload XML*), and recordings get `view/lead_swapped`, `view/steer_joystick`, `view/joy_x`, `view/joy_y` with the per-trailer and per-hitch controller channels put back into physical numbering. `test_leadswap.py` integrates the train kinematically under the real controller, led from either end, and checks every hitch point stays joined (1.8 mm worst gap; each wrong mapping tried tears it apart by 200 mm or more); `test_sandbox_smoke.py` runs `Sandbox.step` against a stand-in model. **Not run in MuJoCo or Tk** (neither is available in the cloud copy): the dynamics of a pulled-from-the-back train, the pad's feel, and a swap while the train is bent are for your run.
* **Names are algorithm numbers and chassis letters.** `FixedDrawbarController` -> `A1Controller` (preset `A1`, `configs/A1.toml`, chassis A), `VariableDrawbarController` -> `A2Controller` (preset `A2`, `configs/A2.toml`, chassis B); `[drawbar] mode = fixed / variable` -> `[drawbar] chassis = A / B` (`AGVConfig.drawbar_mode` -> `chassis_type`); chassis C (brace bar, A3) is rejected with a clear message until it is modelled. The old preset, class and mode names are still read (`config.LEGACY_*`). Reason (user, 2026-12-17): the names tried to say what is free and what is controlled and that does not fit in a name, so the number and the letter stand for the whole description in `design.xml`. `ui.toml` drop-downs, link and require rules, `Makefile` (`CONTROLLER ?= A1`), the README generator columns and the docs follow. Update any local wrapper (`runtest`, the make menu) when convenient.

* Fix: `--view` / runs failed with `mass and inertia of moving bodies must be larger than mjMINVAL` (element `t2_pitch_pin`). The coupling part's pitch-pin and swivel bodies had hinge joints but no geom, so zero mass; each now has a small explicit `<inertial>` (0.05 kg, 1e-5 kg m2, `COUPLING_LINK_*` in `xml_builder.py`). XML generation checked; MuJoCo compile not run here.
* `--ir-camera` command-line flag: same as `--set controller.use_ir_camera_feedback=true` (appended last, so it beats test files and earlier `--set`), so the cable pitch/roll trim runs on the simulated IR camera readings. The sensor model (`[ir_camera]`) was already in `main` (the `ir-camera` branch commit 2988b79 is superseded by it), so that branch was not merged.
* `electronics/um982/`: UM982 RTK GNSS board, one `um982_board.json` driving a KiCad symbol and footprint, a KiCad check script (ground, power, UART pairing, antenna shields) that exports a WireViz loom, and `UM982_Enclosure.FCMacro` (FreeCAD enclosure with standoffs, cut-outs and cable runs, WireViz export with lengths from the run geometry). Pin names and dimensions are placeholders until checked against the board; the FreeCAD macro and the KiCad script on a real schematic have not been run yet.
* `make design` (`make_design_html.py`, standard library only) renders `design.xml` to `docs/design.html`: a table per section with value, unit, status badge and source, the XML comments as notes, and a list of the `tbd` items at the top. It is part of `make docs` and fails if the XML does not parse; it warns about a value with no status. The page is generated: edit `design.xml`.
* `design.xml` (replaces `design.toml`): single source of truth for the hardware (chassis, drawbar and yaw drive, pin / roll swivel / pin hinge chain, cable, strain gauge, the four-cable hitch with passive and active ends, tracking tolerances). XML so every value can carry a comment, a unit, a `status` (design / model / assumed / estimate / derived / tbd) and a `src`. Unknowns are empty `tbd` elements. Corners use the simulator's tl / tr / bl / br; the old FL/FR/RL/RR "hitch points" were really the four cables of one hitch. Nothing reads it yet.
* README.md and `make_readme.py` are now UTF-8. The file had been a mix (hand-written text UTF-8, generated blocks written as Windows cp1252 because `read_text()`/`write_text()` used the locale encoding). `make_readme.py` now names `encoding="utf-8"` on every read and write, so it behaves the same on Windows and Linux. Generated blocks carry an AUTO-GENERATED comment.
* Cable sizing: new test `t_walk_cable_load` (4.4 km/h = 1.22 m/s round the orchard U-turn, cable anchors 200 mm / +-150 mm, `loadcell.bar_enabled = true`) and `cable_sizing.py`, which reads a run log and prints per-cable peak tension, travel and peak speed (plus drum rpm / turns / torque with `--drum-dia-mm`) and the bar axial range. New CSV channel `joint<N>/bar_axial_true_N`: the bar force straight from the interaction force, without the load-cell filter, noise or quantisation (logged alongside `bar_axial_N`). Not yet run in MuJoCo.
* Planner: three-part drawbar model (`ThreePartHitch`, `three_part_closure` in `planner.py`) for the `Balljoint part.fcmacro` coupling (tube pivot - 158 mm part with one vertical yaw pin - tube pivot). Steady-state closure reduces to `hitch_angle` for straight tubes. With +-85 deg hinges (the sector-drive mechanical stop) the pair hitch angle no longer limits the turn; the limit is path tracking plus whole-train chassis clearance (R_min about 0.6-0.95 m for 3 trailers, 1.1-1.7 m for 5). Kinematic only, not yet wired into `chain_curvature_limit`; 85 deg pin limit still to confirm on the part.
* `--view` **Record telemetry** tick box: streams the same channels as a normal run (UDP for PlotJuggler, which launches with `--plotjuggler` or `simulation.launch_plotjuggler`) and writes `sim_view_log.csv`, from the sandbox state, plus `view/*` channels with the set-points and algorithm switches. Untick to save. The sandbox has no GNSS / IMU / guard models, so those channels are absent. The telemetry gathering that `main.py` did inline now lives in `telemetry_pack.py`, shared by both (a stand-in run of `main.py` gives byte-identical rows). `--plotjuggler` is no longer ignored in `--view`.
* Parameters window: dependencies. Choosing `Fixed` (class or mode) also sets `bars.yaw_control = false`, which fixes the `[bars] yaw_control = true requires drawbar mode = "variable"` crash on reload; `[[require]]` rules in `ui.toml`; Reload XML validates first and refuses with the reason instead of exiting.
* `--view` windows can always be brought back: closing any window (including the controller) only hides it. Tick boxes under *Windows* (they follow a window closed with its X), a **Show all** button, and keys in the MuJoCo viewer: **F1** controller, **F2** forces, **F3** config files, **F4** parameters, **F5** all.
* Parameters window: new `configs/ui.toml` (+ `uischema.py`) gives groups (program control together, **Path** as its own section with the active path as a drop-down and every course listed), tick boxes for booleans, drop-downs (`active_path`, `integrator`, `controller_class`, `mode`), and linked parameters (controller class + drawbar mode move together). Stand-in tested only.
* **GNSS in the loop**: `[nav] gnss_in_loop` feeds the controller a GNSS + gyro + odometry estimate (`navfilter.py`) instead of the true lead pose, so receiver noise, bias, latency, outages and gyro drift show up in the path tracking and the tail swing. New test files `t_gnss_in_loop`, `t_gnss_cheap` (10 cm noise + 20 cm bias), `t_gnss_outage_in_loop`; new channels `nav/*`; the lead IMU gyro is now used (it was only logged). Off by default. Stand-in tested (synthetic run: RTK about 4 cm / 3 deg worst case, cheap about 50 cm / 5 deg, outage 10 s about 10 cm); not run in MuJoCo.
* `--view`: **Pause on compression** tick box (`viewer.pause_on_compression`, default off). The physics freezes the moment any hitch is pushed (the force window's compression test, after the resting-tension baseline is known) and says which hitch; Space resumes with a 1 s grace.
* `--view` gains a Config-files window (tick/order test files, conflicts, save as a test file), a Parameters window (LIVE vs XML-RELOAD lists, edit, source, undo, unused keys) with a **Reload XML** button and an out-of-date warning, and `viewer.show_*_window` switches (all on by default). New `configsession.py`. Hard-coded constants moved into TOML (XML unchanged at the defaults): `simulation.timestep_s/integrator/gravity_mps2`, `terrain.ground_friction`, `actuators.bar_slide_damping/cable_damping/cable_width_m`, `controller.follower_max_speed_frac/follower_max_yaw_rate`. Stand-in tested only (no Tk or MuJoCo in the cloud copy).
* Test file `t_yaw_cables_only` (`geometry.cable_anchor_z_m = 0`): the top and bottom cable anchors coincide at bar height, so the four cables act as two yaw-only pairs and cable length no longer depends on ball pitch/roll. Not run yet.
* PlotJuggler layout file renamed `pj_auto_layout.pj4.xml`: PlotJuggler 4's Load Layout dialog only accepts `*.pj4.xml`, so the old `pj_auto_layout.xml` could not be picked in the dialog (delete the old file).
* FIX: reversing. The follower wheel law clamped every follower speed to be positive, so with the lead in reverse the trailers still rolled forwards and bunched up (found in the `--view` sandbox). The clamp now follows the sign of the lead speed. `--plotjuggler` is ignored in `--view` (the sandbox streams no telemetry); a message now says so.
* `Makefile` (GNU make, e.g. `winget install ezwinports.make`): `make docs` regenerates the README auto sections and both drawio diagrams; also `make compile`, `selfcheck`, `view`, `clean-logs`; `make PYTHON=py docs` to change the interpreter.
* Force window: slack cables are labelled SLACK, and an INTERNAL FIGHT banner appears when the cables carry far more than the resting sum while the bar pushes back (the two cancel in N). `--view` readout gains a 'formula check' per hitch: the cable-length formula evaluated at the measured pose minus the real tendon length (mm); ~0 means the formula includes the angles correctly.
* `--view` opens a second window with a LIVE force diagram of one hitch (`forceview.py`): cable tensions, bar axial force, wheel thrust, net force on the trailer behind and a COMPRESSION banner; buttons pick the hitch, tare the resting tension and scale the arrows. `--view` now starts with the lead at `viewer.lead_speed_mps` (default 0).
* Test files `t_short_bars` (bars 0.80-1.00 m instead of 1.00-1.50; tightest turn radius 2.62 m vs 3.27 m, no packaging warnings) and `t_ideal_hitch` (light trailers, no water). Bar ranges are read at startup only, so they are set in TOML.
* Simulated cable load cells (`loadcell.py`, `[loadcell]`; channels `jointJ/loadcell_*_N`, `cable_sum_N`, yaw/pitch moments), an optional bar axial-force reading computed from the simulator (no model element), `compare_loads.py` (is a bar sensor worthwhile?), and an optional compression guard `retension_guard` (default off) that slows the trailer behind a hitch that is being pushed. `docs/hitch_forces.drawio` shows the forces on one hitch; `docs/ALGORITHMS.md` covers the spring-oscillation question.
* `--view` is now a sandbox: the real controller runs on manual inputs, each algorithm has an on/off switch, pop-out Tk window with key/button repeat and a commanded-vs-measured readout (`sandbox.py`, `tkpanel.py`, `manual.py`); default `--base fixed`.
* Wheels carry a white cross so rotation is visible. `docs/ALGORITHMS.md` and `docs/architecture.drawio` (`make_diagram.py`) describe the algorithms.
* Follower wheel speeds now use the true hitch geometry of the yaw-tube build (`wheel_use_tube_geometry`): the ball is off the trailer axis when a tube is yawed, so the velocity-matching recursion uses its position from the tube yaws and bar lengths (reduces to the old law at zero tube yaw; verified against the rigid-body geometry).
* Hitch cables follow the MEASURED telescoping-bar lengths as well as the measured tube yaws (`cable_use_measured_tubes`), in the controller run and in `--view`.
* Return-leg experiment test files: `t_slow_unwind`, `t_old_cables`, `t_no_dev`.
* `--view --base free|fixed|planar` and `--view --no-friction` for hand-testing the hitches with the lead pinned and/or a frictionless floor.
* Hitch cables are sized for the MEASURED tube angles (`cable_use_measured_tubes`, default on) so a lagging tube no longer makes the cables fight it and swing the passive ball (ball yaw reached -52 deg on the return leg). `false` restores the old behaviour.
* `--view` is now a manual review with keyboard hot keys and an on-screen panel (`manual.py`); test-parameter runs write `sim_test_log.csv`, plain runs `sim_log.csv`.
* Variable build shortens the bars when hitch pitch would put a bar end on the ground (`bar_pitch_limit`, `bar_ground_margin_m`): max length = (axle height - margin) / sin|IR pitch|, never below the minimum.
* Followers now follow the ideal path plus the lead's smoothed deviation from it (`ref_dev_gain`, `ref_dev_filter_m`, `ref_dev_max`), so a lead that cuts a corner and corrects back no longer drags the chain the wrong way (return-leg jackknife). `ref_dev_gain=0` restores the pure ideal path.
* Return-leg fix: planned path gets a straight run-out (`planner_runout_m`, 3 m) past the goal so the lookahead and reference curvature don't collapse at the end; the train stops on arc-length progress to the real goal (not a geometric test), so the followers keep their reference until the lead actually arrives.
* Idealised reference path for followers (`follow_ideal_path`); `--view`, `--dump-xml`, `--drive`; this README and `make_readme.py`.
* `--selfcheck`; passed-end stop; speed-scaled lookahead and curvature shaping; follower speed floor.
* Steering-sign fix in the IR wheel mode; `joint_yaw_sign` back to 1.
* Simulated lead GNSS; follower stall guard; BMI088 IMU; curvature-limited path planner; staged sensor test files.
* Build tag (`BUILD_TAG`) in the CSV header; bar packaging checks; overlay and PlotJuggler off by default.
