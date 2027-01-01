# SCROBOT Mission Lab

Standalone validation environment for the production autonomous robot stack. The first case is **Case A — Global Localization**.

## Start

From the repository root in a sourced ROS 2 Jazzy workspace:

    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    python3 tools/labs/mission_lab/server.py

Open http://127.0.0.1:8775. Use --no-browser to suppress browser launch. The Lab Hub also lists Mission Lab under Navigation.

## Frontend reuse

Mission Lab reuses the Nav2 Planner stylesheet from
`tools/labs/nav2_lab/planning/web/style.css` and loads the canonical
`lab-theme.css`, `lab-components.css`, `lab-components.js` and court-map
assets through the shared browser asset router. It must follow the same
canonical shell in `tools/labs/docs/FRONTEND.md`: one `.sc-shell` containing
exactly one `main.sc-content`, with no nested generic `.content` wrapper.

The current Mission HTML has `class="content sc-content"` on the same main
element. The `.content` token is a legacy compatibility alias, not a second
container and not part of the canonical markup. Remove it only after all
selectors have moved to `.sc-content`. Do not add another `div.content`
around the Mission workspace.

Mission uses Nav2's hero, metrics, section-tabs, planner-view, panel, between,
scene-layout, scene-controls, scene-map, scene-subsection, triplet, quad, btn,
actionbar, action-status and actions patterns. It loads the exact Nav2
`rtf_control.js` script; the only adapter is the `/api/sim-speed` endpoint,
which reads/writes the Mission Lab-specific cap. The script accepts a
page-level scope label so its save feedback correctly identifies Mission Lab.
Mission-specific CSS is limited to case controls, the six-column
published-configuration grid, telemetry and the Case A action/status layout.

The shared section-tab row uses twelve equal desktop tracks with left-aligned
labels; telemetry retains the shared equal-width responsive auto-fit grid.
The fixed action bar uses the shared two-line status slot in the leftmost 25%
of the full desktop bar, with its divider fixed at that boundary and grouped
actions using the remaining 75%. The Case A controls follow the shared order:
**Session** — Start Sim, Stop Sim; **Configuration** — Save YAML, Load YAML;
**Viewers** — Gazebo, RViz; **Utilities** — Refresh. Case A currently has no
separate lab-run button in this setup view. Viewer toggles are independent of
the simulation lifecycle.

## Runtime ownership

The web server starts without launching Gazebo. Press **Start** to launch the production scrobot_bringup sim.launch.py composition in ROS domain 81 and a Mission Lab-specific Gazebo partition. Mission autostart is disabled, YOLO is disabled, and no shuttles are spawned. Mission Lab stops only the process group it owns. It does not attach to or terminate another lab's simulation.

The world is a derivative of the production court with the Mission Lab RTF cap applied. Production world and ROS parameter files are never edited. A live ROS launch process is not treated as proof that all nodes, topics, TF or sensors are ready.

## Case A configuration and starting poses

Settings are stored in `tools/labs/configs/labs/mission_lab.yaml` through
the shared versioned lab configuration registry. The positioner supports
named initial poses A–Z. Save, load and delete operations persist directly to
Mission Lab YAML; they do not change Tracker Lab's browser cache or its pose
library. Select one or more saved poses (or Current/M) to form a pose batch.
A batch is a collection of different starting poses: each selected pose is
run exactly once in its own fresh production simulation. A batch is capped
at 100 selected poses/trials; there is no repeat-count setting.

The spawn pose is passed to Gazebo only. It is never passed to the EKF,
`/approach_tag` or `/relocalize`. Case A uses the production global
localization launch and action servers:

1. `/approach_tag` performs the production full-rotation AprilTag search
   and stationary observation/selection. Mission Lab enables the controller's
   opt-in `hold_after_lock` mode: after selecting a tag, it publishes a
   `locked` phase and keeps zero velocity until the evaluator cancels the
   action. The normal production launch retains its existing approach behavior.
2. `/relocalize` requests stationary samples from the selected tag, then uses
   the production outlier rejection and `map -> odom` commit.
3. The evaluator observes `map -> base_footprint` and independently samples
   `/evaluation/ground_truth_odom`. Ground truth is never fed into either
   production action or estimator.

The configured stable-sample count is passed to `/relocalize`. After
localization, the configured stable-duration window samples time-aligned
estimated and ground-truth poses. A trial is accepted only when both the
position and heading RMSE, and the final sample errors, meet the configured
tolerances.

## Published full-simulation configuration

The configuration panel is read-only and reports the settings actually
consumed by the full simulation: Camera Lab color/depth resolution and rates,
AprilTag detector and localization/approach limits, Odometry Lab topic rates
and EKF frequency, and Mobility Lab plant settings. It reads the installed
ROS package-share YAML first because the launch files consume those installed
files. When an installed file differs from the source workspace, the panel
shows a build-parity warning. This panel does not display unpublished lab
drafts as though they were active simulation settings.

## Batch execution and records

Each selected pose contributes exactly one isolated trial: Mission Lab
stops its owned simulation process group, launches a fresh production
simulation at that pose, runs the production actions, records the result, and
tears the stack down before moving to the next pose. The optional global-localization actions are enabled only for
Mission Lab; the normal full-simulation entrypoint keeps them disabled unless
explicitly requested.

Each batch directory under
`evaluation_results/mission_lab/batches/<batch-id>/` contains:

- `manifest.json`: frozen Mission Lab settings, selected poses, production
  configuration, and Git SHA;
- one directory per trial, with its exact config snapshot, action/metric
  summary, time-aligned `trajectory.json` (estimated pose, independent truth
  and per-sample errors) and runner log;
- `summary.json`: accepted/failed counts and aggregate position/heading
  errors, plus all individual trial records.

The Experiments tab displays pose progress, acceptance count, per-trial
status and aggregate errors. Live telemetry reports measured RTF from
`/clock`, CPU normalized to one logical core, Mission Lab process-tree RSS,
and simulated time. Aborting stops the active runner and Mission Lab-owned
simulation. Starting the simulation alone is not a localization pass; only a
completed action sequence with a passing independent ground-truth check is
accepted.

The runtime uses ROS domain 81 and a Mission Lab-specific Gazebo partition.
Mission Lab stops only its owned process groups and does not attach to or
terminate another lab's simulation.

## Case A execution scope

This initial implementation covers named starting poses, published
full-simulation configuration inspection, production AprilTag approach and
relocalization, independent ground-truth evaluation, sequential batch
execution, and durable per-trial/aggregate records. Trajectory visualization,
cross-case A/B/C orchestration, and richer statistical plots remain outside
this first backend slice.

## Planned case boundaries (not implemented)

The intended Mission Lab suite is divided into three independently testable
cases. Only Case A is implemented in the current backend slice.

- **Case A — Global Localization (implemented):** exercise the production
  AprilTag search/approach and relocalization actions, then compare the
  estimated robot pose with independent ground truth. Current acceptance
  uses position and heading RMSE plus final-sample tolerances.
- **Case B — Sweep Path Following (planned):** begin after the robot has
  acquired a tag and a goal has been placed in front of it. Evaluate the
  planner/tracker path from that point to the final goal pose. The discussed
  metrics are path-tracking RMSE, ISE (integral squared error), and total
  completion time. The exact error signal, coordinate frame and settling
  window must be fixed in the experiment specification before implementation.
- **Case C — Local Collection (planned):** isolate and validate the local
  collection behavior as its own case. Its acceptance metrics and execution
  contract still need to be specified; do not infer them from Case A or B.

A related planned diagnostic is AprilTag pose-estimation quality while a tag
is visible: record estimate error against independent ground truth as a
function of robot-to-tag distance. The expected trend is decreasing error
(increasing accuracy) as the robot approaches the tag, but this is a test
hypothesis, not an implemented acceptance claim.

These planned cases must remain separate from the current Case A backend and
must not be described as complete until their runner, records, metrics and
acceptance tests exist.
