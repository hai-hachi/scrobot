# SCROBOT Nav2 Tracker Lab — Phase 2

Branch: `real-comparison`. This lab compares **real Nav2 `FollowPath`
actions** using the **same calibrated physical Gazebo drivetrain**, reference
paths, initial pose and simulated-time clock. It is not a 2D kinematic toy.

## Lifecycle startup diagnostic fix

The SMC controller now accepts floating-point rounding at the exact
100-RPM wheel-speed boundary when checking shared `linear_speed`
against its wheel geometry limit. Accepted boundary speed is clamped
to the physical maximum before use. Other invalid SMC tuning fields
produce a named parameter and value instead of the generic
`Invalid full SMC tuning parameters` exception.

**Rebuild required:** this changes
`src/scrobot_tracker_controller/src/smc_controller.cpp`; restart the
Tracker simulation after building and sourcing the new overlay.
The generic error alone does not prove that the speed boundary was the
cause for a particular saved configuration; if startup still fails,
the new error should identify the exact rejected parameter.

## Launch

```bash
cd ~/scrobot_ws
git switch real-comparison
git pull --ff-only origin real-comparison
colcon build --symlink-install --packages-up-to scrobot_tracker_controller scrobot_simulation
source install/setup.bash
python3 tools/labs/nav2_lab/server.py
```

Open **http://127.0.0.1:8772/tracker** or select **Tracker** in the Planner
Lab top navigation. Planner Lab stays at the root URL. Planner uses ROS
domain 77; Tracker **prefers domain 78, but automatically selects a free
domain from 78–89** if an earlier Tracker/Gazebo process or another ROS
participant is still active. Each Tracker session receives a distinct
`GZ_PARTITION`. The Tracker status shows the selected domain, and it does
**not** kill unrelated or orphaned ROS processes automatically.

The preflight probes `ros2 topic list --no-daemon` separately for each
candidate, avoiding false positives from ROS 2's cached discovery daemon.
If all candidate domains are occupied, the error names the domains and
observed topics rather than giving a generic "active simulator" message.

**If a previous run was interrupted:** Stop the old simulation from its
original Tracker UI if that server still exists. Otherwise inspect ROS domain
78 before cleaning up any processes:

```bash
ROS_DOMAIN_ID=78 ros2 topic list --no-daemon
ps -eo pid,ppid,pgid,cmd | grep -E 'tracking_world|tracker_|controller_server|gz sim'
```

Only stop process groups that you have positively identified as the old
Tracker launch. Never use a broad `pkill gz` or `killall ros2`, because
that would also affect the Planner and other simulation labs. Domain fallback
lets the new Tracker proceed without destroying someone else's run, but
orphaned processes still consume CPU/RAM until explicitly terminated.
When you press **Stop** in a server that still owns a Tracker session, the
lab now attempts to clean up any surviving descendants **only when both**
their randomized Gazebo partition and ROS domain match that particular
session. This protects Planner, Performance, and all other Gazebo instances.
An old session abandoned by an already terminated lab server has no retained
owner token in the new server, so it is left untouched and isolated instead
of being killed without verification.

**Important:** the Tracker requires the Performance Lab's verified
Nav2 Jazzy ROS-clock controller overlay, because stock Jazzy uses
`rclcpp::WallRate` for the controller loop. If the overlay is not installed
and sourced, starting the simulator fails with actionable instructions
instead of silently running 25 wall Hz at 0.25 RTF:

```bash
python3 tools/labs/performance_lab/prepare_nav2_sim_clock.py --build
source install/setup.bash
```

## Setup tab and pose presets

The Setup tab uses one equal-X/Y-scale 900:450 SVG preview that auto-fits the
selected path and initial robot pose.
The map includes 1 m major grid lines and thinner 0.2 m minor grid lines.
Its toolbar offers Place robot, Zoom box (drag a rectangle), Pan (drag),
Zoom in/out, Autoscale and Reset view. The mouse wheel zooms around the
cursor. Every zoom mode preserves equal X/Y metres; pose/trajectory updates
keep the current viewport, while changing the reference path autosizes it.
 Click to set X/Y and drag to specify yaw.
Only the explicit X, Y and theta controls are displayed. Old random/path-
relative configuration fields are retained internally for compatibility but
new trials from the Setup screen use a manual initial pose.

Use **Save as next letter** to store X/Y/theta as A, B, C, ..., Z, AA...
in the browser's local storage. **Load selected** applies a stored pose and
refreshes the preview; **Delete selected** removes it. Browser presets
persist across reloads in the same browser profile, but are independent
from the Tracker's Save Lab YAML and do not sync to other browsers.
Loading a pose updates the requested starting configuration; a running
Gazebo robot still requires Reset/Respawn for a new trial.

The Tracker's simulation action bar stays fixed to the bottom of the page,
including when switching between the six tabs.

## Tracking environment

The experiment creates `evaluation_results/nav2_lab/tracking/_tracking_active/
tracking_flat_world.sdf`. It contains a **single flat floor** and no
badminton court, net, shuttlecocks, expensive light array, camera rendering,
or scene complexity. Its contact physics matches the original court floor:
**0.020 m collision thickness at Z=0, mu=mu2=1.0, physics step 1 ms**.
The flat floor is widened to 30 × 30 m to contain all test paths and spawn
offsets; floor material color does not affect the physics.

The robot is the real `scrobot_simulation` xacro with unchanged mass,
inertial properties, wheel/caster joints, friction, contact width and
`gz_ros2_control` drivetrain. The lab reads saved Mobility and Odometry Lab
calibration YAMLs (explicit published fallback when unsaved), independent of
Camera, Lighting and AprilTag saves. It also reuses the existing
`scrobot_simulation/sim_motor_response` first-order wheel RPM response
surrogate with the saved `tau_left`, `tau_right`, and gain values whenever
the Mobility Lab's motor model is `first_order`. The `baseline` model
bypasses that surrogate and sends safe commands directly to ros2_control.
Both RPP and SMC pass through the **same selected motor model**.
The physical wheel feedback stays 100 simulated Hz.

**Deliberate isolation:** both controllers use a perfect simulation ground-
truth TF `odom -> base_footprint`, published from Gazebo's independent
`/evaluation/ground_truth_odom`. This isolates *controller tracking*
from localization error. The independent ground-truth stream also evaluates
RMSE. It is **not** proof of how production EKF performs; validate feedback
from estimated odometry later in a separate integration experiment.

No planner, BT navigator, global costmap, depth processing or YOLO is started.
The local costmap is free space and has **two valid Nav2 plugin IDs**:
`obstacle_layer` (with no observation sources and no depth subscriptions)
and `inflation_layer`. An empty `plugins: []` list causes a Jazzy
`InvalidParameterValueException` at ControllerServer startup; never
use it for the tracker. This compares following a known geometric
path, not collision avoidance.
The reference path is published in `odom`, with visualization overlays in
RViz's odom fixed frame.

## Four fixed paths

- Straight from (0,0) to (8,0) m.
- Circle: radius 3.0 m (6 m diameter), **open 300-degree arc** starting at (0,0),
  parameterized as (3 sin t, 3(1-cos t)). The open path avoids
  Nav2's early start==goal completion on a closed loop.
- Sine: x in [0,8] m and y=0.75 sin(pi*x/2), sampled by arc length.
- Rectilinear: (0,0) -> (2,0) -> (2,2) -> (4,2) -> (4,0) -> (6,0),
  four exact **90-degree corners** without rounding.

All paths start at (0,0) and are **discrete waypoint polylines with
<= 0.05 m spacing**, following the Python SMC study's geometries
(except the deliberately open 300-degree circle). Yaw follows the local tangent.
The user can click/drag the preview map to pick x/y and yaw manually,
set path-relative progress/lateral/heading errors, or select a seeded
random initial pose. A seed reproduces the exact same pose.

**For RPP-vs-SMC fairness:** select one path, the same random seed or manual
pose, the same desired speed and physics, run RPP, then run SMC.
Each subsequent run respawns a fresh world at the same start rather than
teleporting the displaced robot without resetting wheel/odom state.

## Controllers

- `RPP`: genuine
  `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`,
  with the published `FollowPath` production settings as the baseline
  (and the explicitly chosen test speed). Collision detection is disabled
  solely because the empty test world has no obstacles.
- `SMC_1S`: existing single-surface Legacy SMC controller.
- `SMC_EX_1ST`: Python II.2 first-order longitudinal-error SMC.
- `SMC_EX_2ND`: Python I.3 derivative-surface SMC with an integrated
  linear-velocity command.
- All four are hosted by one Nav2 ControllerServer at **25 simulated Hz**,
  using identical `FollowPath` action semantics, progress/goal checkers
  and a 100 simulated Hz `diff_drive_controller`. All send their
  `TwistStamped` commands through **the same** safety router, enforcing
  `|v| + 0.21|omega| <= 0.5236 m/s`; the router scales linear and angular
  velocities together to preserve curvature. The number of raw requests
  requiring clipping is reported separately.

The lab uses the same `use_sim_time` synchronization contract as the
Performance Lab. The **Planner and Tracker tabs share one Gazebo speed cap**
in `tools/labs/configs/labs/simulation_speed.yaml` (the canonical `nav2`
entry, default **0.25**). Both tabs display the **same control above the Lab
heading**. Saving in either tab updates the common value, but a running
Planner or Tracker keeps its own applied RTF cap until that specific Gazebo
simulation restarts. The panel shows both applied caps and highlights a
pending restart; it never restarts the other tab implicitly. Existing saved
`tracking` entries are supported for migration. The other labs' speed
settings remain independent. Controller/sensor settings stay in **simulation
Hz**, not divided by four.

The saved controller YAML under
`evaluation_results/nav2_lab/tracking/_tracking_active/tracking_controller.yaml`
is lab-only. **No controller is automatically published to production.**
The SMC algorithm and gains need real-world/controller-stability validation
before considering it for the normal mission stack.

## Tracker not moving / startup diagnostics

If Gazebo and the differential-drive controller are active but the robot
doesn't move, inspect the Tracker **Tracking simulation stack** log.
The `controller_server` subprocess can crash while the Gazebo process
continues, making a running simulator an invalid readiness indicator.

The Tracker now detects a fatal `controller_server` crash, shows it in
the interface, disables Run, and fails active trial startup immediately
instead of waiting 160 wall seconds. The trial also reports the live
`/evaluation/ground_truth_odom` and wheel-odom message counts and whether
the `/follow_path` action server is ready.

**FollowPath goal rejected right before activation:** Nav2 Jazzy advertises
the action endpoint while `controller_server` is still in the lifecycle
`activating` transition, so `ActionClient.server_is_ready()` is not enough
to safely send the goal. If the simulation logs show
`Action server is inactive. Rejecting the goal.` followed by
`Managed nodes are active`, this is a launch synchronization race, not
a failed RPP or wheel controller. The Tracker now polls
`/controller_server/get_state` (`lifecycle_msgs/srv/GetState`) and
requires lifecycle **ACTIVE**, adequate Gazebo ground truth and wheel odom,
and action endpoint availability before dispatch. It includes one bounded
retry if a lifecycle transition races that check. The trial view displays
the lifecycle state alongside the advertised action availability. It does
**not** alter configured control Hz or the 0.25 RTF synchronization.

For the previously observed error
`parameter_value_from failed for parameter 'plugins': No parameter value set`,
update the branch, **Stop** the old tracker, then **Start / Reset** so
`_tracking_active/tracking_controller.yaml` is regenerated with valid
free-space costmap plugins. Merely refreshing the browser does not regenerate
the YAML or revive a crashed Nav2 controller.

## Batch workflow and production controller publish

The four workflow tabs are **Setup**, **Controllers**,
**Experiments / trajectory / compare**, and **Single-run analysis**.
Setup allocates 65% of its two-column space to the court and 35%
to pose management. Its checkbox matrix combines saved letter-labelled
poses (rows) with the four test paths (columns); Current uses the
manual pose. The **same four top-right checkboxes** in Controllers
choose which controllers participate in the batch; the most recently
checked controller remains the focused parameter preview.
The short UI names are **RPP**, **SMC-y1**, **SMC-x1**, and **SMC-x2**;
their internal Nav2 plugin IDs have not changed.

The third tab groups each batch by **(batch ID, initial-pose letter,
path)**. Every individual controller trial records group metadata
in `batch_group.json`; it remains selectable after reloading the
page. Clicking a group loads that group's controller trajectories,
body error overlays and RMSE/ISE/settling metrics, while keeping the
saved-run table focused on that group. Older ungrouped runs are
organized by their saved pose and path as legacy groups.

The **footer Run batch** button is the only launcher. One selected
pose×path×controller produces one trial; multiple selections execute
sequentially using the same Tracker `/api/tracker/run` safety path.
**Footer Cancel** aborts the active trial and stops queueing further
trials. The browser must remain open during the batch.
Every trial starts from its own fresh Gazebo/ROS state.

New run-folder IDs begin with **controller-path-initial pose**, followed
by a compact timestamp and uniqueness suffix, for example
`sy1-str-A-261207093000-abcd`. `M` means Current/manual pose.
Old timestamp-first run folders remain readable.

The **Trajectory inspector** has a **25% left run legend** and a
**75% trajectory plot** on desktop. Clicking a saved pose–path group
automatically loads only its runs (up to eight); there is no global
trajectory checkbox picker. Every run has a distinct color used for its
robot trail, filled robot marker, hollow lookahead carrot marker, left
legend entry and error plots. Clicking an individual run focuses its
telemetry and time slider without hiding the other group runs.
The reference path remains neutral and the X/Y map has equal scale.
The three body error plots overlay the same inspected runs. The analysis tab selects exactly
one saved run to display body tracking errors, sliding `s_1/s_2`,
the singularity denominator `D` with `±δ_D` and estimated surface
rates. The five original phase-portrait and saturation plots have been
removed. These series require telemetry from a run recorded with the
current Tracker runner.

The simulation footer includes **Publish to Main**, with a dropdown
for exactly one RPP/SMC controller. Confirmation, validation, a
timestamped backup and atomic YAML replacement occur before
`src/scrobot_navigation/config/nav2_params.yaml` is changed.
Production's controller ID remains `FollowPath` so its behavior trees
do not need edits; for SMC this now carries `FollowPath.smc_variant`
to distinguish the three full-law plugins. Publishing never changes
the running Main stack; restart Main to apply it. **SMC publishing
requires rebuilding `scrobot_tracker_controller`** after updating
this branch; RPP-only publishing needs no plugin changes. The optional
heading pre/post phases are Runner-side lab experiments and are
*not* published into Main.

## Initial and terminal heading SMC phases

The Tracker Controllers tab has two optional heading SMC panels, both
**disabled by default**. They each expose reaching gain `k`, boundary
width `phi` (radians) and saturation strength `eta` (rad/s), with
LaTeX/MathML equation displays. A heading controller commands zero
linear velocity and angular rate
`omega = k * wrap(theta_target - theta) + eta * sat(e_theta/phi)`.

Both heading states are inside the main C++ SMC controller at the same
25 simulated-Hz control rate, with one FollowPath action for the entire
experiment. The initial target is the bearing of the current carrot.
Switch to path tracking as soon as the absolute bearing error is within
the independently tunable initial handoff tolerance (default 15 degrees).
No braking prediction, angular-speed gate or fixed hold is required.
Initial SMC uses its reaching law directly, subject to the existing
physical velocity and acceleration limits, without an additional
error-dependent braking cap. The predicted bearing error remains
diagnostic telemetry only. Terminal SMC retains its angular braking cap:
w*T + w*w/(2*a) <= abs(e_theta), for speed magnitude w.
The main path SMC retains its tangent-based heading reference and
original control law.
At the shared XY tolerance, terminal SMC replaces endpoint proportional
alignment when enabled; Nav2 completes using the shared yaw tolerance.
The non-stateful goal checker rechecks XY, so tracking can resume if
remaining forward motion leaves the goal region. When terminal SMC
is disabled, the existing proportional endpoint fallback is retained.
RPP is unchanged.

All three states share the same wheel-safe acceleration and velocity
pipeline, retaining previous command history at transitions.
**The full recorded GT timeline, cross-track and heading metrics,
ISE, settling and total duration include the enabled heading phases.**
Measurements start at action acceptance. The C++ diagnostic stream
includes active phase, tolerance and simulation timestamp. Phase
durations are recorded separately in summary.json; the main tracking
duration excludes the optional heading phases. The shared action timeout
and progress checker apply to the entire run. These heading parameters
are lab-only and are not published to the production FollowPath config.

The RPP Description checkbox starts **unchecked** on page load.
The first SMC controller has the user-facing label **e_y 1st order**,
while retaining the compatible ROS plugin ID `SMC_1S`.
The Setup path selector uses the concise label **Path**.

Tracker Runtime logs have an explicit 100%-width override matching
its other panels, with no inset maximum-width rule.

## Unified Planner / Tracker visual sizing

Planner and Tracker now share an 1800px maximum main content width,
the same desktop side padding, and consistent full-width panels. The
Tracker Runtime logs panel has the same width as other Tracker panels
rather than its former inset/narrower layout. The four SMC/RPP
controller cards are grouped inside one bordered **Controllers** panel;
the run-controller radio selector belongs to that panel's header.
The four cards remain equal width and wrap responsively.

SMC Single/Coupled tabs now render RPP-like equation guides and
parameter panes, with matching panel colors, corners, typography, math
symbol color, input background, tab height and borders. Controller
selection still only affects which Nav2 controller runs; all four
parameter cards remain present.

## Shared hardware limits and consistent controller styling

The **Controller to run** bar now contains only its four radio buttons
(no repeated text heading). All SMC cards use the RPP card's title size,
parameter label size, teal math symbols, borders, dark input fields, and
equation-panel color scheme.

The three SMC controllers no longer expose independent angular velocity,
linear acceleration, or angular acceleration controls. Their internally
required `max_angular_cmd`, `max_linear_accel` and
`max_angular_accel` fields are derived from the same URDF/Mobility Lab
wheel geometry and motor ratings displayed in Shared. The
per-wheel command router still enforces the coupled instantaneous
wheel velocity and acceleration envelopes. Old saved Lab YAML files are
migrated by replacing their former controller-specific caps with the
current physical values; they are not treated as tunable overrides.
The reference forward speed remains the Shared `v_R` setting.

Runtime logs now have an inset margin on both sides, the same
bordered details styling and text sizing as Planner Lab.

## Single / Coupled SMC tuning views

Each SMC controller card now follows the RPP two-stage layout: a
**Single** or **Coupled** tab, equations for the selected channel, then
only the relevant parameter fields with math-symbol annotations.

Single selects the longitudinal / first sliding-surface channel.
Coupled selects the lateral-heading / second sliding-surface channel,
including the controller's angular and singularity limits. The
Legacy SMC's longitudinal `R_1(e_x)` and coupled `R_2(s)` each retain
their original gain names. The first- and second-order ex controllers
show their separate `R_1` and `R_2` equations and parameters.

Each channel presents the controller-wide saturation toggle
immediately above its corresponding eta/phi parameters. The two tab
switches are synchronized to the same saved `use_saturation` value.
With saturation disabled, only the saturation eta/phi numeric fields
are grayed out and disabled; all remaining gains are editable and
their values are preserved for later re-enabling.

The former RPP parameter count tagline has been removed. The
**Controller to run** radio group is now positioned between Shared
parameters and the four controller tuning panels.

## Four-controller side-by-side tuning and mathematical basis

All four controller tuning panels (RPP, SMC-1s Legacy, e_x first order,
e_x second order) remain visible simultaneously and each takes one
quarter of the available width on wide screens; the layout reflows to
two or one columns as screen space narrows. The previous four
controller-selection cards were removed. A single radio-style
**Controller to run** toggle at the top-left of Controllers selects
the active Nav2 mode without hiding or resetting any parameter panel.

The Shared velocity and acceleration constraint cards now render their
equations using offline-native MathML and optional KaTeX, using the same
math renderer as SMC; they show coupled wheel-speed envelope,
proportional speed remapping, coupled acceleration envelope, discrete
left/right wheel clamping, and chassis velocity reconstruction.
The SMC-1s Legacy math uses the same shorthand `R_j(z)` for the two
reaching channels with explicit mapping back to its original tunable
gains. The expandable **Mathematical basis** section arranges
related formula groups in three columns.

Runtime logs (tracking stack, FollowPath, Gazebo GUI and RViz) are
now a single persistent section after all tab content and before the
simulation action bar, as in Planner Lab.

## Controller tab layout and shared physical constraints

The simulation button bar matches Planner Lab styling and spans the entire
viewport, including the sidebar width. The four controller selector buttons
each occupy one quarter of their row.

Shared parameters are organized into four equal columns at desktop width:
(1) vertically stacked controls for reference speed `vR`, shared lookahead
`L`, position tolerance `epsilon_rho`, heading tolerance
`epsilon_theta`, fixed 25 sim-Hz controller frequency `f`, and
trial duration `T`; (2) read-only wheel diameter, wheel RPM, wheel base
and acceleration rating; (3) velocity wheel envelope and proportional
command remapping; (4) acceleration envelope, individual wheel-rate
clamping, and chassis velocity remapping.

**Shared `lookahead_radius_m` now sets both SMC lookahead and
RPP's `lookahead_dist` fixed carrot radius**; the RPP lookahead field
is displayed but read-only, and older saved RPP-specific fixed-distance
values migrate to Shared L. RPP adaptive mode still uses its own
speed-dependent min/max/time controls. Progress checker parameters remain
editable under a collapsed section.

The RPP equation box appears above the parameter inputs, the six category
tabs form a 2x3 grid, and the Description checkbox now correctly hides
small descriptions via the card-level CSS selector.

## Four-controller tuning

The **Controllers** tab has four choices: **RPP**, **SMC-1s Legacy**,
**SMC e_x 1st order (II.2)**, and **SMC e_x 2nd order (I.3)**.
A shared full-width settings card is followed by only the selected
controller's tuning panel. Independent reset buttons, Save Lab YAML,
and per-controller saved gain blocks remain available.

**RPP editor:** all 30 Jazzy plugin parameters are exposed in six
switchable categories (Lookahead, Curvature, Cost regulation, Heading,
Goal approach, Collision). Original ROS parameter keys and mathematical
symbols are shown for every field; the top-right **Description** checkbox
hides/reveals concise explanations. Every group has an offline MathML
equation and where helpful a live calculated example. Parameter labels
and values are light gray if they equal the native Jazzy defaults, and
white when they differ. Inactive dependent fields are dimmed but their
saved values are preserved.

**Reset all params** in RPP restores native Jazzy plugin defaults for
its 29 independently stored fields, while leaving the shared desired
forward speed unchanged. That speed appears read-only in the RPP
Lookahead group under its native name `desired_linear_vel`, and
remains editable in Shared settings. RPP lookahead uses the measured
robot speed, not the shared desired-speed demonstration value.
The auto/default `max_robot_pose_search_dist` is represented as a
blank field; generated YAML omits that key to let Nav2 compute its
costmap-derived value. Explicit `-1` instead asks Nav2 to search
the entire path.

All RPP fields are saved in `tracking_lab.yaml` and forwarded to
generated Nav2 parameters with double/bool ROS types. The original
`rotate_to_heading_min_angle` is in radians; old YAML with the
lab-only `rotate_to_heading_min_angle_deg` is migrated to radians.
The incompatible rotate-to-heading and reversing toggles are
mutually exclusive. Collision prediction is now genuinely selectable
rather than hard-coded off, although the Tracker costmap has no
obstacle observations. Cost-based scaling has no useful obstacle
signal in this empty test world; the local costmap inflation factor
is 5.0 and may differ from the native RPP default 3.0.

The original SMC-2s Legacy is no longer a selectable controller or
an active ROS plugin. Previously saved tracking YAML files with
`smc_2s` fields are migrated by dropping the obsolete tuning block;
an old selection of `SMC_2S` maps to `SMC_EX_1ST` with independently
defined Python defaults, not its legacy numerical gains. Historical
experiment snapshots and labels are retained.

Shared settings specify desired reference speed, lookahead radius,
goal/progress checkers and trial duration. The physical wheel envelope
is fixed across all four controllers. RPP keeps Nav2's own regulated
lookahead, speed regulation, and heading options.

Both new controllers use the same path-segment/circle carrot and
P[i-2],carrot,P[i+2] curvature as Legacy. Python `smc_lab.study`
provides their reaching and inversion laws:

- **e_x 1st (II.2):** `s1=ex; s2=etheta+lam*ey`.
  Reaching parameters `lam,k_x,k_s,eta1,phi1,eta2,phi2`, an
  optional saturation switch (off by default), singular denominator
  guard, and controller-specific velocity/acceleration limits.
  Directly computes commanded v and omega.
- **e_x 2nd (I.3):** `s1=dot(ex)+c_x*ex; s2=etheta+lam*ey`.
  Reaching parameters `c_x,lam,k_d,k_a,eta1,phi1,eta2,phi2`
  with saturation disabled by default. It calculates omega
  directly, computes v_dot using measured odometry v/omega and
  the Python I.3 differentiated angular command, and integrates
  v_dot over ROS simulation-time controller updates.

Both new modes use their original Python gains (1st: lam=2, k_x=1.2,
k_s=2; 2nd: c_x=1, lam=2, k_d=1.8, k_a=2) and independent settings
namespaces `SMC_EX_1ST` and `SMC_EX_2ND`.
Their original ideal-law output is logged before downstream actuator
clamping. The actual Tracker also keeps its forward-only and
terminal-goal-heading behavior, and always enforces the same
wheel-speed/acceleration envelopes. These physical policies can
change the resulting motion relative to the ideal Python simulation.

SMC equations have native MathML fallbacks for offline viewing and
optional KaTeX enhancement. Existing SMC-1s Legacy equations and
settings remain unchanged. The generated Nav2 controller YAML is
lab-only; no production Nav2 controller gets modified automatically.

## Metrics and performance

Each run saves ground-truth samples, reported Nav2 action success/failure,
cross-track RMSE, heading RMSE, maximum error, travelled distance,
simulated duration, wheel-speed envelope checks and the full time series.
The cross-track error uses the nearest **path segment projection**, not
closest waypoint. Error integrals are weighted by actual simulation time
increments. A discontinuous path has undefined tangent precisely at a
90-degree corner; we use a deterministically selected adjacent segment.

The **Performance** tab reports measured simulation/wall Hz for `/clock`,
ground truth, wheel odometry, wheel joint states and safe controller command,
plus measured Gazebo RTF and per-process CPU/RSS. No configured frequency
is mistaken for observed throughput.

Results automatically save to `evaluation_results/nav2_lab/tracking/
YYYYMMDD_HHMMSS_tracking_xxxxx/`, containing calibration snapshots,
reference path, Nav2 controller YAML, configuration, summary, trace,
time series and trial logs. The Results tab compares RPP and SMC runs,
supports individual deletion and Delete all, while preserving active
`_tracking_active` and other labs' results.

**Buttons:** Save Lab YAML, Load Saved YAML, Start, Reset/Respawn, Run,
Cancel, Stop, Open/Close Gazebo, Open/Close RViz; all four log windows are
at the bottom. Saved settings live in
`tools/labs/configs/labs/tracking_lab.yaml`.

## Saved runs manager and comparison

The third tab contains **Batch experiments**, **Trajectory inspector**,
and **Full-run comparison**. The collapsible **Saved runs manager** now
belongs inside Batch experiments instead of occupying an independent
panel. It groups all saved runs by their persisted batch ID and supports
deleting individual runs or the entire batch (confirmed, metadata-scoped
deletion). Runs without batch metadata remain isolated legacy records.
There are no duplicate Plot/Select/Inspect buttons or repeated RMSE
columns in the manager; choosing a pose–path group controls the plot
overlays automatically. Single-run analysis has its own explicit
run picker for in-depth diagnosis.

The comparison table includes controller, path, starting pose,
cross-track RMSE/ISE/settling, heading RMSE/ISE/settling, total
simulated duration and trial status. The heading metrics come from
the same saved **ground-truth path-tangent heading error** used by
the Tracker (radians for ISE, degrees for RMSE). Heading settling
uses the **saved yaw tolerance from that run's configuration**, not
the current pose–path comparison's XY tolerance. An older run that
lacks heading GT samples displays a missing value, not an invented
zero. The total duration includes any enabled initial and terminal
SMC phases; hovering the duration shows the three phase durations.
Results for different paths or start poses need task-difficulty
qualification before ranking controllers.

**Nav2 status 6 / error 105:** An aborted FollowPath action with
`FAILED_TO_MAKE_PROGRESS` means Nav2's progress checker did not
observe sufficient progress within its movement timeout. SMC often
rotates in place before moving laterally, so Tracker SMC experiments
use Jazzy's `PoseProgressChecker`, which accepts either a configured
linear movement or a 0.12 rad heading change. RPP retains the standard
`SimpleProgressChecker`. The Shared movement time allowance still
applies, so a true stall is still reported rather than hidden; the
runner includes the symbolic error name, Nav2 message, final path
progress and last wheel-safe command in its failure summary.

## SMC carrot and control equations

The Tracker operates four Nav2 FollowPath controller IDs:
`RPP`, `SMC_1S`, `SMC_EX_1ST`, and `SMC_EX_2ND`.
The three SMC variants share one C++ Nav2 plugin implementation,
a robot-centered fixed-radius circle/segment carrot, and nominal
`omegaR=vR*kappaR`. The curvature circle is fitted through the
interpolated carrot and waypoints P[i-2] and P[i+2]. RPP uses
its own Nav2-regulated lookahead.

With body-frame tracking errors ex, ey, etheta and the shared
`D=1+lambda*ex`, the first-order law uses:

```text
s1 = ex
s2 = etheta + lambda*ey
R1(s1) = k_x*s1 + (sat_on ? eta1*sat(s1/phi1) : 0)
R2(s2) = k_s*s2 + (sat_on ? eta2*sat(s2/phi2) : 0)
omega = (omegaR + lambda*vR*sin(etheta) + R2(s2)) / D
v = vR*cos(etheta) + ey*omega + R1(s1)
```

The second-order law replaces the first surface with
`s1=dot(ex)+c_x*ex`; it uses `k_d` for R1 and `k_a` for R2.
Its differentiated dynamics are copied from Python I.3:

```text
dot(ex) = vR*cos(etheta) - v_actual + omega_actual*ey
dot(etheta) = omegaR - omega_actual
Fx = -vR*omegaR*sin(etheta) + 2*vR*omega_actual*sin(etheta)
     - omega_actual^2*ex
omega = (omegaR + lambda*vR*sin(etheta) + R2(s2)) / D
dot(omega)_alg = (lambda*vR*cos(etheta)*dot(etheta)
                  - R2'(s2)*R2(s2) - lambda*omega*dot(ex)) / D
dot(v)_cmd = Fx + ey*dot(omega)_alg + c_x*dot(ex) + R1(s1)
v_cmd += dot(v)_cmd * dt_sim
```

The `v_cmd` integrator is reset at the beginning of every new
Nav2 plan and when the plugin resets. The actual odometry velocity,
rather than a finite difference of commanded velocities, enters
the second-order surface. Both use strict denominator guarding;
their original Python reaching defaults disable saturation.

**Critical theoretical limitation:** because a robot-centered PP carrot is
not guaranteed to satisfy the assumed unicycle reference kinematics, the
nominal `(vR,omegaR)` are not generally the actual carrot pose derivatives.
Even when it does satisfy those kinematics, actuator saturation invalidates
the ideal reaching behavior `ex_dot=-gx`, `s_dot=-q(s)`. The displayed
phase portraits plot *observed* motion and theoretical curves distinctly;
they are for comparison and diagnosis, not a proof of stability.

### Timeline telemetry and diagnostic portraits

New run directories include `timeline.json` with samples at about 10
simulated Hz. Each contains the robot pose and commands, carrot pose and
radius, nominal velocities, body-frame errors, and for SMC the actual
controller-computed surfaces, reaching terms, denominator `D`, and
pre-limiting commands. The SMC controller publishes
`/tracker/smc_carrot` and `/tracker/smc_diagnostics`; RPP publishes
`/lookahead_point`, which is transformed to world coordinates from the
robot's ground-truth pose. If the RPP topic is unavailable, the inspector
labels its geometric position and nominal reference fields as **estimated**,
not as the exact Nav2 carrot.

Click a pose–path group in the Experiments tab to load its
saved runs. The left legend shows the controller of each run; clicking
one focuses it. Scrub the time slider to display all robots and
individually colored carrots at the same elapsed simulation time.
The map uses **equal metres per SVG unit** on X/Y and auto-fits only
the selected group's recorded paths and trajectories.
The five historical phase-plane plots were removed; the Single-run
analysis tab retains errors, surfaces, singularity guard and surface
rates. Older saved experiments without `timeline.json` can still
contribute ground-truth error traces, but no fake carrots or measured
telemetry are fabricated.

## Cross-track RMSE: consistent with the saved plot

The **signed** nearest-*segment* cross-track error is computed in the
robot's world/odom frame from each ground-truth pose. A signed curve may
appear lower on the chart while having a *larger magnitude*: RMSE always
squares the error, so positive and negative deviations of equal
magnitude are treated equally. The Results chart defaults to
**absolute error |e|**, and its checkbox can switch back to signed
error to show which side of the path the robot follows.

**Live and final metrics now use the same cumulative ground-truth
samples**, starting at the first FollowPath tracking observation. The
former live metric used only the most recent 250 GT samples, whereas
the final value covered the full run; the old trace also used every
fifth GT sample, with further stride decimation. Those disjoint data
windows could make chart/metric interpretation confusing.

Current mathematical definition:

```text
e_i   = signed nearest-segment cross-track distance at GT sample i
dt_i  = t_i - t_(i-1), where t is ROS simulation time
I     = sum[ (e_(i-1)^2 + e_i^2) * dt_i / 2 ]
T     = sum[ dt_i ]
RMSE  = sqrt(I / T)
```

The rule includes only valid increasing GT intervals shorter than
0.6 simulated seconds. Larger gaps are counted and reported rather
than silently integrated. The heading RMSE uses the same trapezoidal
simulation-time rule for the squared wrapped heading error. Every
accepted GT cross-track observation is written to `series.json` for a
new experiment, and the saved run records `plot_series_rmse_m`,
`plot_rmse_verified`, `elapsed_sim_s`, `duration_sim_s`, and
`excluded_gt_gaps`. The plot only down-samples **its rendering**, with
per-bucket positive and negative extrema plus first/last samples.
Narrow spikes are not dropped by stride sampling. The table continues
to use the full-resolution integrated RMSE.

### Full-run position and heading RMSE, ISE and settling time

The combined **Experiments / trajectory / compare** view computes all
three metrics from the complete saved signed ground-truth cross-track
error series of **each run**, without truncating runs to a common time
window:

1. **RMSE (m):** square root of trapezoidal ISE divided by covered
   simulated time. Each run retains its own duration.
2. **ISE (m²·s):** integral of squared signed cross-track error,
   excluding ground-truth gaps of 0.6 sim-s or longer. Unlike RMSE,
   ISE includes duration, so path length and speed affect comparisons.
3. **Settling time (sim-s):** earliest time the signed cross-track error
   enters `±ε` and remains there through that run's own end, including
   at least 1.0 sim-s of continuous dwell. An excursion or missing
   measurement restarts settling; otherwise **Not settled** is shown.

The interface labels differing paths and initial poses as comparability
cautions. Error-over-time charts use the saved diagnostic robot-frame
`e_x`, `e_y`, `e_theta` telemetry; the RMSE/ISE calculation uses the
independent signed ground-truth cross-track series, not the estimated
carrot-relative errors. Legacy experiments without saved detailed
telemetry cannot fabricate those three time-series.

The convergence/settling threshold is **not** independently tunable.
Both the lateral error chart's ± tolerance lines and the comparison
API use Shared → **Goal XY tolerance** (`goal_xy_tolerance_m`).
Changing that Shared parameter refreshes settling-time comparisons;
the full-duration RMSE and ISE remain unchanged.

For meaningful comparisons, select runs with the same reference
path, starting pose and requested speed; mismatches produce warnings.

**Historical experiments are not silently rewritten.** Older
`series.json` was already decimated and older summary files used a
right-endpoint squared-error integration rule. Their original table
RMSE is kept for reproducibility. Same-duration comparisons involving
older data are explicitly marked as estimates from sparse samples.
Rerun RPP and both SMCs to obtain the verified full-resolution values.

## Tests and limitations

```bash
python3 -m pytest -q tools/labs/nav2_lab/tracking/tests
python3 -m compileall -q tools/labs/nav2_lab/tracking
node --check tools/labs/nav2_lab/tracking/web/app.js
```

The offline checks cover path geometry, random seed reproducibility,
coupled command limits, time-weighted RMSE, world contact physics,
planner settings, C++ plugin registration, REST and UI contracts.
The separate ROS Jazzy colcon workflow checks plugin compilation.
**Actual Gazebo controller integration, start/stop behavior and RPP-vs-SMC
tracking quality require an on-machine run; offline tests are not proof of
successful physics tracking.**

### Physical 100 RPM speed and acceleration limits

The robot's source URDF defines drive wheel radius **0.050 m** and
wheel-centre separation **0.420 m**. Each motor reaches **100 RPM** from rest
in **0.25 simulated seconds**. The corresponding wheel speed and
acceleration limits are:

```text
wheel_max_speed = (100 RPM)*(2*pi*0.050 m)/(60 s/min)
                = 0.5235987756 m/s
wheel_max_accel = wheel_max_speed / 0.25 s
                = 2.0943951024 m/s^2 = 400 RPM/s

max_straight_speed = 0.5235987756 m/s
max_pure_spin      = 2*wheel_max_speed / 0.420
                   = 2.4933275028 rad/s
max_linear_accel   = 2.0943951024 m/s^2
max_pure_spin_accel= 2*wheel_max_accel / 0.420
                   = 9.9733100118 rad/s^2
```

**Both wheels must satisfy the coupled inequalities**, not four
independent chassis-coordinate clamps:

```text
left_wheel  = v - 0.210*omega
right_wheel = v + 0.210*omega

|v - 0.210*omega| <= 0.5235987756 m/s
|v + 0.210*omega| <= 0.5235987756 m/s

|delta_v - 0.210*delta_omega| <= 2.0943951024*delta_t
|delta_v + 0.210*delta_omega| <= 2.0943951024*delta_t
```

The shared **100 sim-Hz** command router applies the speed envelope,
limits each individual wheel's change at **400 RPM/s**, converts back to
`v,omega`, and publishes `/tracker/cmd_vel_safe` to either
`diff_drive_controller` or the calibrated motor response model.
A command that stops arriving for 0.25 simulated seconds is replaced
by a zero target and the wheels ramp down at the rated acceleration.
ROS simulated time is used even when the Gazebo RTF is 0.25.

If the Mobility Lab chooses `first_order` motor response, the *Tracker
launch only* configures its downstream simulator with 100 RPM and
400 RPM/s. The first-order motor gain/filter cannot violate the physical
command limits after it filters the target. The independent production
simulation and other labs retain their existing 95 RPM motor model
defaults unless explicitly configured separately.

The old 0.50 m/s figure is no longer used as an additional physical
hard cap: it was a conservative nominal speed, whereas 100 RPM with
a 10 cm diameter wheel corresponds to 0.5235988 m/s. The RPP and
SMC per-controller acceleration tuners are limited to these physical
values; the final wheel-space limiter is applied to all three
controllers regardless of those preferences.

**Hardware deployment distinction:** the existing real robot ROS 2
hardware-interface URDF (`scrobot_description/urdf/ros2_control_real.xacro`)
still specifies a conservative `max_wheel_rpm=95.0`. The Tracker Lab's
new motor rating does not modify that real-hardware protection. A separate
hardware calibration/review is required before changing the real driver's
limit to 100 RPM.



### SMC-y2 (Python I.4)

The fifth Tracker controller, `SMC_EY_2ND` (`SMC-y2`), is the second-order lateral-error law from `hai-hachi/smc` `smc_lab/study.py` controller I.4, not a retuning of II.3. Its surfaces are `s1 = dey + c_y*ey` and `s2 = etheta + lam*ex`, with `dey = vR*sin(etheta) - w*ex`. The controller computes `F_y = vR*wR*cos(etheta) - 2*vR*w*cos(etheta) + w*v - w*w*ey`, then `wdot_cmd = (F_y + c_y*dey + R1(s1)) / D` with a signed, mandatory guard `D=e_x`. It integrates `omega_cmd += wdot_cmd*dt` at the controller period and bounds the angular integrator to rated wheel-speed limits. Longitudinal velocity is direct: `v_cmd = vR*cos(etheta) + wR/lam + (ey - 1/lam)*omega_cmd + R2(s2)/lam`. Here `R1=k_d*s1 + sat_enabled*eta1*sat(s1/phi1)`, and `R2=k_a*s2 + sat_enabled*eta2*sat(s2/phi2)`. The integrator resets on a new path and initializes from measured angular velocity when returning from a heading phase; the existing wheel velocity/acceleration limits apply afterward. These limits and the robot-dependent moving carrot mean ideal sliding identities are diagnostic, not guaranteed under saturation or at `e_x=0`. The tuning card and phase portrait show the lateral derivative recorded by the plugin; the controller participates in batch and saved-run comparisons with prefix `ey2`.


### Commanded vs actual velocity plots

The final **Analysis** tab now contains two Plotly time-series overlays:
linear speed `v (m/s)` and angular speed `omega (rad/s)`. The cyan trace
is the last received `/tracker/cmd_vel_safe` (command after the coupled
wheel-velocity and acceleration router); the amber trace is the **independent
Gazebo ground-truth odometry twist** from
`/evaluation/ground_truth_odom` (not the Nav2 raw request or the
wheel-odometry estimate). Each new replay frame, sampled nominally at
10 simulated Hz, includes `velocity.cmd_v`, `velocity.cmd_w`,
`velocity.actual_v` and `velocity.actual_w` with the same simulated
timestamp as the pose. A command is omitted until the first safe-command
message arrives. Both charts join the Analysis **Link time** zoom group.
Historical frames retain their original `v,w` fields as commanded-only
data; unavailable historical actual velocities are not inferred or invented.
Re-run an experiment to obtain measured velocity traces.
