# SCROBOT Nav2 Integration Lab

A real Gazebo/ROS 2 Jazzy experiment comparing RPP against one selected SMC
(Tracker Lab parameters), for three Nav2 global planners and three court
environments: **18 runs per batch**.

Open http://127.0.0.1:8772/integration using the existing Nav2 server:

```bash
git switch main
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 tools/labs/nav2_lab/server.py
```

## Architecture

The Integration Lab reuses the Planner Lab's calibrated court, static map,
three real Nav2 planners (NavFn A*, Smac State Lattice, Theta*), scene
editor/obstacle geometry, moving-cylinder Gazebo plugin and occupancy raster.
It combines them with Tracker Lab's physical drivetrain, calibrated motor,
ground-truth feedback, 100-sim-Hz wheel envelope, Nav2 RPP and four selectable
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
`tools/labs/configs/labs/nav2_integration.yaml`. The court editor retains
Planner Lab's click-to-place / drag-to-orient controls. The initial start
and goal are identical in all saved cases.

Controller A is always RPP; Controller B is any one of SMC-y1, SMC-y2,
SMC-x1, or SMC-x2. The Integration Lab uses **the saved Tracker Lab YAML as its single
source of truth** for RPP parameters, all SMC gains, motor limits, shared
speeds, and both optional heading controllers. Press **Save YAML** in the
Tracker tab after changing its parameters. Integration displays the saved
source, RPP rotate-to-heading status, SMC initial/terminal status and gains,
and the selected SMC coefficients; this preview reloads every three seconds.

When **Run batch** is pressed, Integration reads Tracker YAML again and
freezes a validated copy for all 18 experiments so the RPP/SMC comparisons
remain reproducible. The complete Tracker snapshot and generated Nav2
controller YAML are saved with each run. RPP's native rotate-to-heading
setting and SMC's `heading_initial_enabled` and
`heading_terminal_enabled` are **not forced on or silently retuned**.
They follow exactly what was saved in Tracker; disabled modes remain
disabled, which the Integration UI makes explicit.

Integration-specific overrides are the Nav2 goal checker's position and yaw
completion tolerances (and non-latching position acceptance), and the optional
RPP predictive collision-check switch. The RPP switch defaults **OFF** in
Integration for this experiment, even if the saved Tracker Lab has collision
detection enabled. Other Tracker tuning and production settings are unchanged.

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
`tools/labs/configs/labs/nav2_integration.yaml`; older YAML files without the
fields load the defaults. The selected values configure the actual Nav2
goal checker and disable XY latching. RPP rotation-to-heading,
approach speed, and SMC initial/terminal heading enable flags, gains,
saturation terms, and phase tolerances follow the saved Tracker Lab YAML.
Completion tolerance is an acceptance rule, not an extra controller gain.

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

## Full-run goal-relative RMSE and ISE

Integration uses the **fixed requested goal**, not the planned path, PP carrot
or instantaneous reference tangent:

- Position error: `e_p(t) = hypot(x(t)-x_goal, y(t)-y_goal)` in metres.
- Heading error: `e_h(t) = abs(wrap(yaw(t)-yaw_goal))` in radians.
- ISE: trapezoidal integral of the squared corresponding error against
  **ROS simulation time**; position ISE is m²·s, heading ISE is rad²·s.
- RMSE: `sqrt(ISE / observed_error_duration_s)`, time-weighted using
  those exact same samples. Long missing-ground-truth intervals are not
  extrapolated, and missing metrics remain unavailable rather than zero.

**All phases are included**, from the first accepted FollowPath trial sample
through completion or failure. This includes the initial in-place heading
correction, main motion, terminal position/heading alignment, and path
replanning. Replanning never resets the integrated error or changes the goal
reference. For reproducibility, the complete goal-relative GT error series
and phase labels are saved.

The scorecard now compares **11 lower-is-better quantities** for each
matched planner/environment pair: goal position RMSE, goal position ISE,
goal heading RMSE, goal heading ISE, final position error, final heading
error, travelled distance, successful completion time, replans,
initial-heading alignment duration, and terminal-heading alignment duration.
Successful runs outrank unsuccessful ones; numeric values are compared only
when both runs succeed.

Heading-window durations are independently derived from **ground truth** for
both controller types, not from an SMC-only diagnostic: the initial window
is before the robot first translates 0.04 m from its spawn, and the terminal
window is after it first enters the position completion tolerance. Both
windows remain part of RMSE/ISE; these durations are included in the score.
The exact SMC internal phases are additionally recorded using the plugin's
diagnostic codes: 1 initial heading, 0 main control, 2 terminal heading,
and 3 legacy endpoint rotation if terminal SMC is disabled. RPP's own
rotate-to-heading is used according to Tracker settings, but has no
SMC-style phase diagnostic; ground-truth windows provide the common
RPP-versus-SMC timing comparison.

The batch picker prevents mixing distinct saved experiments. Historical
path-relative RMSE/ISE cannot be mixed with goal-relative scores; missing
fields in older saved runs appear as unavailable.

Results are saved in
`evaluation_results/nav2_lab/integration/`, including JSON summaries,
event logs, the ground-truth goal-error time series, accepted path history,
controller and calibration snapshots, and the original paired path.

## RPP collision-check experiment and physics contact logging

The Controllers panel offers **RPP predictive collision checking**, default
OFF. This overrides only generated Integration Nav2 params; it does not modify
Tracker Lab YAML. The value is frozen and recorded with each run. With the
toggle OFF, RPP can continue to command motion even if its predicted trajectory
intersects an obstacle, so **physical collisions are possible**.

Every Integration world injects Gazebo Harmonic contact sensors into the
actual cube/cylinder collision models and loads the Contact system. A dedicated
`ros_gz_bridge` bridges `/nav2_lab/integration/contacts` to ROS as
`ros_gz_interfaces/msg/Contacts`. The runner counts *robot versus fixture*
contacts only (not ground/obstacle contacts), merges repeated contact messages
into one episode, and writes both `contact_events.json` and fields in
`summary.json`: `collision_detected`, `collision_count`,
`collision_monitor_samples`, and `collision_monitor_available`.

Collision counts are independent of RPP/SMC and success/failure. A trial may
report *success with collision*. The two scorecards and live performance strip
show collision counts; Run Inspector overlays contact markers on trajectory
and vertical event lines on timed charts. If fixture sensors send no messages,
the result explicitly says *No sensor data* instead of assuming zero contacts.
Empty scenes contain no fixture sensors and report zero by construction.
Existing historical results lack these measurements.

A working simulator/bridge is needed for verified collision-free results.
To inspect the raw data during an active nonempty case:

```bash
ros2 topic echo /nav2_lab/integration/contacts
```

This log records Gazebo physics contacts, not predicted near-misses and not
external collisions with objects outside Integration's configured fixtures.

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

### Always-on SMC singularity guard and run outcome

The three full-SMC modes (SMC-y1, SMC-x1, SMC-x2) now always use
sign-preserving denominator regularization. For a raw denominator
`D` (SMC-y1: `e_x`; SMC-x1/x2: `1+lambda*e_x`), the inverse uses
`copysign(singular_guard, D)` when `abs(D)<singular_guard`.
The controller **does not abort solely because of a near-zero
denominator or a sign crossing**. Wheel speed and acceleration limits
remain enforced. This is a numerical continuation, not proof of
Lyapunov stability or guaranteed convergence.

Each SMC plugin publishes cumulative guard event, denominator clamp,
and sign-crossing counts in the appended diagnostic fields (indices
28, 29, 30); existing diagnostic fields retain their indices. Integration
stores `singularity_encountered`, `singularity_events`,
`singularity_clamps`, and `singularity_crossings` in the run summary,
whether the trial succeeds, fails steady-state, or aborts for another
reason. The scorecard and Saved Runs Manager display **Singularity**
independently of **Status**. Inspect shows the detailed counts.
RPP has no SMC denominator, so its Singularity cell is N/A. Historical
runs without the new telemetry show unavailable rather than zero.

The Tracker Lab's old `ignore_singularity` opt-in is now a
read-only always-on guard indicator; legacy saved YAML is migrated
to mandatory regularization.

### FollowPath status 6 / error 100

Nav2 action status **6** means ABORTED, and FollowPath error code
**100** means UNKNOWN (the Jazzy controller server caught a generic
`ControllerException` or `std::exception`). The action may contain
no explanatory `error_msg`, but the controller_server logs the original
exception text. Error 100 alone is **not** proof of a collision, sensor
issue, or a particular controller bug.

On an UNKNOWN=100 failure, the runner now extracts only
`controller_server` ERROR/FATAL messages produced since that trial
started, and saves them as `controller_log_evidence` and
`controller_log_excerpt` inside the run summary. The live and Inspect
diagnostics display these errors. Explicit messages identifying the SMC
singular denominator or a missing goal/progress checker are reflected in
`failure_reason`, `failure_source`, and `failure_label`. Otherwise
the cause is kept as UNKNOWN and no diagnosis is invented.

For a previous run made before these diagnostics were added, inspect
the corresponding stack log on the SCROBOT workstation:

```bash
grep -hE '\[controller_server[^]]*\].*\[(ERROR|FATAL)\]' \
  evaluation_results/nav2_lab/integration/_active_*/stack.log | tail -n 30
```

When using an SMC variant with the goal behind the robot, one possible
source is a runtime singularity. The C++ plugin intentionally throws
at `D=e_x` (SMC-y1) or `D=1+lambda_y*e_x` (SMC-x1/x2) near its
singular surfaces. Enabling **Initial heading SMC** in Tracker Lab,
saving that YAML, and then restarting Integration can prevent a direct
backward-carrot approach from entering such regions; it is not guaranteed
to resolve every error 100. Verify the captured stack message first.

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
python3 -m compileall -q tools/labs/nav2_lab/integration
node --check tools/labs/nav2_lab/integration/web/app.js
python3 -m pytest -q tools/labs/nav2_lab/integration/tests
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
