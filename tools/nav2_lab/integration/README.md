# SCROBOT Nav2 Integration Lab

A real Gazebo/ROS 2 Jazzy experiment comparing RPP against one selected SMC
(Tracker Lab parameters), for three Nav2 global planners and three court
environments: **18 runs per batch**.

Open http://127.0.0.1:8772/integration using the existing Nav2 server:

```bash
git switch feat/nav2-integration-lab-outline
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 tools/nav2_lab/server.py
```

## Architecture

The Integration Lab reuses the Planner Lab's calibrated court, static map,
three real Nav2 planners (NavFn A*, Smac State Lattice, Theta*), scene
editor/obstacle geometry, moving-cylinder Gazebo plugin and occupancy raster.
It combines them with Tracker Lab's physical drivetrain, calibrated motor,
ground-truth feedback, 100-sim-Hz wheel envelope, Nav2 RPP and three selectable
SMC modes in **one isolated ROS/Gazebo simulation**. It does not launch
two competing simulators or publish settings to production.

The local navigation action sequence is
`ComputePathToPose -> FollowPath`. The pair's first path is computed
during the RPP run, saved with complete waypoint poses and reused in the
paired SMC run. Each trial starts a fresh Gazebo world, so there is no
previous wheel/motor state. In the dynamic case, new paths may differ after
the initial path because each controller moves the robot differently.

The first time the robot enters XY goal tolerance, periodic replanning is
disabled for the rest of the run. Goal heading alignment continues using
the active path and the controller's configured goal checker. If a global
planner replan fails, its previous accepted path remains in effect.

## Experiment setup

The default challenging pose is start **(3, 0, 0 deg)** and goal
**(1, 0, 0 deg)**, directly behind the robot on the same half-court.
Start and goal are shared across all runs.

Save independent **Empty**, **Static** (cubes), and **Dynamic**
(cubes and moving cylinders) presets in
`tools/configs/labs/nav2_integration.yaml`. The court editor retains
Planner Lab's click-to-place / drag-to-orient controls. The initial start
and goal are identical in all saved cases.

Controller A is always RPP; Controller B is any one of SMC-y1, SMC-x1,
SMC-x2. All gains, initial/terminal SMC heading phases, wheel limits,
goal tolerances and progress settings come from the current Tracker Lab
settings at batch start. Integration YAML saves only the SMC selection.

The disturbance is a **single optional batch-wide toggle** (not an
additional 18-run dimension). It applies a world-frame planar force
`F=(|F| cos θ, |F| sin θ)` in newtons and signed yaw torque in N.m,
after a delay in simulated seconds for a specified simulated duration.
Gazebo Harmonic's `ApplyLinkWrench` system applies and clears a
persistent wrench to the spawned `scrobot` model's canonical link.
Force and torque are applied at the model's link origin and are not
wheel-slip emulation.

The saved shared RTF cap (normally **0.25**) applies to Planner,
Tracker and Integration independently on their next Gazebo start.
Reported topic rates distinguish simulated Hz from wall Hz.

## Metrics and scorecard

Cross-track and heading RMSE / ISE use the **currently accepted active
path** and GT robot pose projected onto its closest segment. Accepted
replanning switches reference for new samples without resetting old
accumulated ISE. Integrals are trapezoidal in ROS simulation time.

The tracking-only error integral excludes initial turn-in-place for
both RPP and SMC; SMC diagnostic initial/terminal heading phases; and
the terminal XY goal tolerance region for both controllers.
Distance travelled and completion time include the entire run.

The table compares the following **nine** lower-is-better quantities
within each matched planner / environment / batch pair:

- cross-track RMSE (m), cross-track ISE (m² s);
- heading RMSE (rad shown in degrees), heading ISE (rad² s);
- ground-truth travelled distance (m), action completion time (sim s);
- accepted-path replans excluding the first plan;
- final position error (m), final yaw error (rad shown in degrees).

Failed/unfinished runs remain in the scorecard but get no metric wins.
Ties count neither way. Results include status, errors and saved paths.
The batch picker prevents mixing experiments from different runs.
Saved runs can be inspected (trajectory, first/latest path, error plots)
or deleted by batch.

Results are saved in
`evaluation_results/nav2_lab/integration/`, including JSON summaries,
event logs, sampled GT error series, accepted path history, individual
controller and calibration snapshots, and the original paired path.

## Controls and diagnostics

`Start` launches a physical Integration simulator for the selected
environment. `Respawn` resets it. `Run batch` executes all 18 runs
sequentially with a fresh simulator per run; `Cancel` requests
cancellation and `Stop` tears down the simulation.
Gazebo GUI / RViz remain closed until explicitly opened.

Diagnostics reuse Planner/Tracker Readiness, topic wall/sim Hz,
host/process CPU/RAM, GPU counters, calibration provenance and
Stack/FollowPath/Gazebo/RViz logs.

## Verification

The focused CI workflow:
```bash
python3 -m compileall -q tools/nav2_lab/integration
node --check tools/nav2_lab/integration/web/app.js
python3 -m pytest -q tools/nav2_lab/integration/tests
```

These checks cover config/scene validation, active-path error metrics,
scorecards and static UI shape. **They do not exercise Gazebo or Nav2.**
Before trusting the experimental scores, perform a real ROS 2 Jazzy +
Gazebo Harmonic end-to-end run on the configured machine, in particular:
planner/controller lifecycle readiness; wheel/odom frames; dynamic costmap
updates; Nav2 path preemption; initial pair path identity; physical
collision and movement; persistent wrench delivery and clearing;
goal-tolerance freeze; and actual RTF synchronization. Keep the PR in
review until physical validation succeeds.

The lab never edits the production
`src/scrobot_navigation/config/nav2_params.yaml`.
