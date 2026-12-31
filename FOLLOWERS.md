# Following the leader: the next piece of work

Status: **design, not yet built** (2027-01-01). Issue: see `issues/README.md`.

## Where it sits

| Level | Content |
|---|---|
| L4 | **Following algorithm**: decides the turn of every chassis. Two to choose from, below |
| L3 | **Turns**: a radius (curvature) for **each chassis**. A turn reaches each chassis at a different time, so there is no common radius |
| L2 | Yaw angle of each chassis to its drawbar |
| L1 | Wheel speeds |

Memory of Turns gives L3 its turns **directly**. Memory of the Path (breadcrumbs) gives them **indirectly**: each chassis steers for a
point on the trail, and the turn comes out of that.

## Algorithm 1. Memory of Turns (arc-length shift register)

This method treats the robot like a physical train on an invisible track. Instead of tracking where the robot is in the world, it
records what the lead module did at each increment of travel.

- **How it works:** as the lead module moves forward by a fixed distance step (Δs), it logs its steering angle, curvature, or yaw rate
  into a first-in, first-out (FIFO) buffer.
- **Playback:** each trailing module reads the buffer at an index offset equal to its physical distance behind the leader
  (d_offset / Δs).
- **Differential drive / drawbar adaptation:** for articulated rovers with passive yaw joints and differential steering, the buffer
  stores the lead chassis's curvature (κ = ω / v) or target heading changes. Trailing modules use their differential drive to match
  that historical curvature when they reach that arc-length distance, while joint angle sensors verify the drawbar alignment.
- **Pros:** immune to GPS dropouts and global localization drift; computationally lightweight; works well in tight, cluttered spaces.
- **Cons:** wheel slip or uneven terrain causes the arc-length index to drift, so trailing modules can gradually cut corners or swing
  wide over long distances.

## Algorithm 2. Memory of the Path (spatial breadcrumbs / pure pursuit)

This method decouples the modules spatially. The leader acts as a path generator, and each trailing module acts as an independent
autonomous vehicle tracking that path.

- **How it works:** as the leader moves, it drops 2D or 3D waypoints (x, y, ψ) in a shared coordinate frame (visual-inertial odometry,
  SLAM, or RTK-GNSS) whenever it travels a minimum distance.
- **Playback:** each trailing chassis runs its own path-tracking controller (Pure Pursuit, Stanley, or Model Predictive Control),
  targeting a lookahead point on the leader's recorded breadcrumb trail.
- **Differential drive / drawbar adaptation:** because each chassis independently steers toward its lookahead point on the path, the
  drawbar joints naturally articulate to accommodate the geometry, while joint encoders feed back into the controller to prevent
  jackknifing or fighting between modules.
- **Pros:** automatically compensates for side-slip on slopes or rough terrain, because each module actively corrects back onto the
  true spatial line.
- **Cons:** requires accurate local or global pose estimation for every module; if localization jumps, trailing modules may fight the
  drawbar.

## What the code has today

- The controller already has a form of each, chosen by `controller.levels_trail`: `commanded` reads the lead's past curvature by
  distance travelled (close to algorithm 1); `measured` uses where the lead really went (breadcrumbs), but takes curvature from the
  trail and does **not** run pure pursuit on each follower.
- On `measured`, each follower runs: a place on the lead's real trail where the fixed bar reaches; wheel difference fed forward from
  the trail's curvature there; and a pose correction (Kanayama-style: speed from the along-track error, turn rate from the sideways and
  heading errors). The correction needs every chassis's pose, so it runs in the sandbox only, using the simulator's exact poses.
- The Pose window's L3 takes a radius for **each** chassis. Its yaw angle comes from its own radius (exact in a steady turn, an
  approximation while radii differ).
- **Different radii cannot be held.** With the bar rigid, constant yaw angles make the whole train turn as one body, so in the
  simulation both chassis end up turning at the same rate, about the average of what was asked. Each chassis has its own radius only
  while its yaw angle is changing, as a turn passes down the train. So the following algorithm must give each chassis a yaw angle that
  changes with distance travelled, as well as its radius.
- Pure pursuit is used for the lead only (Pose window L4 path).

## To build

1. ~~Pose window L3: a turn per chassis~~ done.
2. L4: choose Memory of Turns or Breadcrumbs; both write the L3 turns.
3. Compare them in simulation: off-track distance on the same path, with and without wheel slip and slope.
