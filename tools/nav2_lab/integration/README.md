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
SMC-x2. All base gains, wheel limits and progress settings come from the
current Tracker Lab settings at batch start. The Integration Lab locally
applies tighter terminal tolerances and activates the SMC terminal-heading
controller; it does not overwrite Tracker settings. Integration YAML saves
only the SMC selection.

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

## Zero-error target and scorecard

Both controllers aim to reach the exact requested goal pose:
`e_position = hypot(x - x_goal, y - y_goal) -> 0 m`, and
`e_heading = abs(wrap(yaw - yaw_goal)) -> 0 deg`.

The Integration Lab provides two editable **Completion tolerance** inputs in
the Controllers panel: position in metres (default **0.02 m**) and heading
in degrees (default **1°**). The position range is 0.005–0.30 m and the
heading range is 0.1–30°. Values are saved in
`tools/configs/labs/nav2_integration.yaml`; older YAML files without the
fields load the defaults. The selected values configure the actual Nav2
goal checker, disable XY latching, and keep RPP's rotate-to-heading capability on. For all SMC variants, terminal-heading mode is enabled
while keeping the corresponding Tracker Lab terminal controller gains
and reaching-law parameters. RPP's minimum approach speed is reduced
to 0.02 m/s for precision near the target. These overrides affect the
Integration Lab only; Tracker Lab tuning and production files are unchanged.

The target is zero. The selected tolerance values are practical *completion
thresholds*, not a substitute target. ROS / Gazebo feedback is sampled
at finite intervals, so exact numerical zero cannot be guaranteed.

**Completion cutoff:** as soon as the *Gazebo ground-truth pose* is within
BOTH the selected position and heading tolerances, the run is **success**.
An active `FollowPath` goal is cancelled and zero wheel command published,
so we do not need to wait for the action server to notice the tolerance.

**Steady-state failure cutoff:** an independent input, **Steady-state
timeout (sim s)**, defaults to **5.0 s** and accepts **1–60 simulated
seconds**. While outside either completion tolerance, the runner checks
whether the robot's ground-truth position remained within **1 cm** and
heading within **0.5°** over the ENTIRE rolling interval. If both are
effectively unchanged for the selected duration, the controller is stopped
and the result is marked `failed` with reason `steady_state_timeout`.
A moving or rotating robot cannot falsely satisfy this stopped-pose test,
even if it later returns to its starting pose. Missing GT updates reset
the candidate window. If one error is within tolerance but the other
is not (e.g. terminal heading correction), the test still applies.
This is not a 5-second limit on the full run: motion or genuine
recovery continues normally. The existing navigation maximum duration,
Nav2 failures and safety monitoring remain separate cutoffs.

Both thresholds and the timeout are saved in the Integration Lab YAML
and frozen in each run snapshot. Previous saved YAML without the timeout
loads the 5-second default. The UI and saved records show a distinct
`Failed · steady state` result, final position/heading errors, and the
measured stopped-pose spread.

Replanning still stops permanently once the robot enters the **selected
position completion tolerance**, allowing the final controller to finish
without new path interruptions.

Removed RMSE / ISE from all new Integration Lab metrics and comparisons.
The scorecard now compares **five** lower-is-better quantities within
each matched planner / environment / batch pair:

- final position error relative to the goal (m);
- final heading error relative to the goal (degrees);
- physical ground-truth travelled distance (m);
- total completion time (simulated seconds);
- replans, excluding the initial plan.

The complete ground-truth trajectory contains per-sample position and
heading errors to the *fixed goal pose*, rather than errors to the
latest active path. Replan versions are retained only to replay the
current/original planned trajectory. Results also contain success/error
status and the full saved paths. Successful navigation wins over a
failed run before comparing numerical metrics. Ties receive no score.
The batch picker prevents mixing different experiments.

Results are saved in
`evaluation_results/nav2_lab/integration/`, including JSON summaries,
event logs, the ground-truth goal-error time series, accepted path history,
controller and calibration snapshots, and the original paired path.

## Failure reason and source

The scorecard and Saved Runs Manager show **Status**, **Error by** (the
reporting subsystem), and **Reason** (a short cause) next to the final
position/heading errors. The live experiment view shows the last failure's
original diagnostic message. Selecting **Inspect** opens the full message,
Nav2 FollowPath action status, and Nav2 error code when available. If a
trial failed before recording a trajectory, its saved error remains
inspectable instead of displaying a misleading empty plot.

Failure categories distinguish: out-of-tolerance steady-state timeout,
Nav2 planner/FollowPath errors, overall simulated-time or wall-clock
timeouts, Gazebo clock problems, disturbance force/torque delivery,
goal-pose validation, missing ground-truth feedback, initial-path pairing,
simulator startup, user cancellation, and unclassified runtime errors.
The original exception text is always retained for diagnosis; a
generic failure is never automatically labelled as a collision.

Run results save `failure_reason` (machine-readable), `failure_source`,
`failure_label`, `failure_detail`, and the existing Nav2 action status
and error code where available. Successful runs have no failure reason.
Older saved runs still display their original error text even when
they lack the new structured fields.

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

These checks cover config/scene validation, goal-pose errors and convergence,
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
