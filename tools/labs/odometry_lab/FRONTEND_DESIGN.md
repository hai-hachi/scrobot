# ODOMETRY Lab Frontend Design

**Status:** Proposed frontend information architecture  
**Scope:** ODOMETRY lab only  
**Target branch:** \`feat/odometry-estimator-configuration\`  
**Design reference:** NAV2 lab and the shared SCROBOT lab shell/message system

## 1. Frontend goals

The frontend should make four things immediately understandable:

1. Which sensor streams are available, healthy, and actually arriving?
2. Which estimator nodes are enabled, and what data flows into each one?
3. Which parameters and measurement fields are currently configured?
4. What experiment is being run, and how does its estimate compare with independent ground truth?

The pipeline is the central mental model. Sensor inventory, estimator configuration, experiment execution, and evaluation are separate concerns; they should not be mixed into one long dashboard.

The frontend should reuse the shared SCROBOT lab design language rather than preserve the legacy ODOMETRY dashboard layout. Keep this work limited to ODOMETRY.

## 2. Global page shell

Use the shared SCROBOT shell in the same order as the other labs:

- Masthead and identity, with applicable status badges aligned in the top-right cluster.
- Lab title and description toggle.
- The shared speed-cap card when applicable.
- The standardized Infrastructure card.
- The shared telemetry row: **RTF**, **CPU**, **RAM**, and **Sim time**, using the same tile structure and spacing as other labs.
- Two primary workspace tabs: **Configure** and **Experiment**. Results and comparison live below the motion/run controls inside Experiment.
- A persistent bottom action bar using the shared group order and 25% desktop status partition.
- The shared colored notification treatment and collapsible runtime diagnostics.

The current values in the telemetry row describe the running simulator/lab processes. Sensor rates and estimator rates belong in the Sources and Pipeline views, not in these four system telemetry cards.

### Persistent action bar

Use the shared action-bar group order:

1. **Session:** Start Sim, Stop Sim, Restart Sim.
2. **Lab Action:** Run, Cancel.
3. **Configuration:** Save YAML, Load YAML. Publish is not available in this design because ODOMETRY has no approved general-purpose production-publication boundary.
4. **Viewers:** Gazebo; RViz only if the ODOMETRY lab provides a meaningful RViz view.
5. **Utilities:** optional secondary/data-management actions, only when needed.

On desktop, the two-line Experiment Status occupies the leftmost 25% of the full action-bar width. Its divider stays fixed at the 25% boundary; the action groups use the remaining 75%. At widths `≤900px`, stack the status slot above the horizontally scrollable action row. Keep configuration dirty state and restart-required state visible independently from simulation state.

Do not expose a general-purpose “Publish to Simulation” action in this redesign. Experiments must continue to use isolated generated configurations; any future publication mechanism must be separately designed, guarded, and explicitly confirmed.

## 3. Configure workspace

The Configure workspace has four secondary tabs:

- Sources
- Pipeline
- Madgwick
- EKF

Open Configure on **Pipeline** by default. This makes the estimator graph the first thing the user sees while keeping the source inventory and parameter editors one click away.

### 3.1 Sources

Purpose: describe the available streams, not which estimator consumes them.

Show one row/card per supported source:

| Source | Initial topic | Message type | Role |
|---|---|---|---|
| Wheel odometry | \`/diff_drive_controller/odom\` | \`nav_msgs/Odometry\` | Available to EKF |
| Raw D435i IMU | \`/imu/data_raw\` | \`sensor_msgs/Imu\` | Madgwick or supported direct EKF variant |
| Simulated magnetometer | \`/imu/mag\` | \`sensor_msgs/MagneticField\` | Optional Madgwick input |
| Gazebo ground truth | \`/evaluation/ground_truth_odom\` | \`nav_msgs/Odometry\` | Evaluation only; never an estimator input |

Each source should expose:

- Enabled/available state where applicable.
- Topic, message type, and frame ID.
- Configured/requested rate, when the source rate is configurable.
- Measured header-stamp rate and wall-arrival rate as separate values.
- Timestamp jitter, message age/freshness, and dropout/repeated-stamp indicators where measured.
- Provenance for configurable values (installed baseline, lab default, or experiment override).

Do not display a Madgwick output-rate control. Madgwick processing is input-driven. Do not imply that increasing EKF frequency increases sensor acquisition frequency. Ground truth must be visually distinct and read-only.

### 3.2 Pipeline

Purpose: make node topology and data connections explicit.

The baseline graph should show:

- Wheel odometry → EKF.
- Raw IMU → Madgwick → orientation IMU → EKF.
- Optional magnetometer → Madgwick only.
- EKF → \`/odometry/filtered\`.
- Gazebo ground truth → Evaluation only.

Show node names, enabled/disabled state, input/output topic labels, and the role of each connection. Use distinct visual treatment for estimator measurements and evaluation-only truth. Ground truth must not appear as a connectable EKF or Madgwick input.

Start with a small set of explicit, supported topology presets rather than an unrestricted visual graph editor:

1. **Baseline Madgwick + EKF:** wheel odometry and Madgwick output feed the EKF; magnetometer is optional.
2. **Wheel-only EKF:** wheel odometry feeds the EKF with an appropriate field mask.
3. **Raw-IMU EKF variant:** raw IMU bypasses Madgwick and feeds the EKF using a validated selection.

Selecting a preset should update the graph and the relevant editors together. Before applying a topology, show validation messages for unsupported inputs, missing topics/TF, unobservable yaw, correlated measurements/double-counting, and any attempt to route ground truth into an estimator.

The graph is a configuration view, not a live ROS introspection tool. Show configured connections separately from runtime connection/health indicators.

### 3.3 Madgwick editor

Organize the editor into compact groups:

**Inputs**
- IMU input topic/remapping.
- Magnetometer enable/disable and input topic/remapping.
- Clear indication that magnetometer is optional and only connects to Madgwick.

**Algorithm**
- Gain / beta.
- Zeta.
- Stateless mode.
- Constant dt.

**Reference and calibration**
- World frame convention.
- Yaw offset.
- Magnetic declination.
- Magnetometer hard-iron bias/calibration values where supported.

**Output**
- TF publication and direction settings where supported.
- Gravity-vector removal.
- Debug-topic publication.
- Orientation covariance metadata.

Show the effective value and its provenance. Each setting needs a short explanation or contextual help. Mark structural/input changes as restart-required when applicable. Verify the installed ROS 2 Jazzy parameter contract before rendering individual fields as editable.

Explicitly explain that \`constant_dt\` changes integration timing; it is not a message output-rate throttle. Do not present a Madgwick output-Hz control.

### 3.4 EKF editor

Use a repeatable sensor-slot layout. Each configured source gets its own card:

- Slot/type (for example, \`odom0\` or \`imu0\`).
- Topic and message type.
- Enabled state and source availability.
- Fifteen-state measurement selection.
- Per-source processing options supported by the installed ROS 2 Jazzy implementation.
- A concise summary of selected measurements.

Display the 15-state selection in four semantic groups:

| Group | Fields |
|---|---|
| Pose | X, Y, Z |
| Orientation | Roll, Pitch, Yaw |
| Linear velocity | VX, VY, VZ |
| Angular velocity | VRoll, VPitch, VYaw |
| Linear acceleration | AX, AY, AZ |

The field order must remain the canonical 15-state order:
X, Y, Z, Roll, Pitch, Yaw, VX, VY, VZ, VRoll, VPitch, VYaw, AX, AY, AZ.

Disable fields that do not exist in the selected message type. Do not show an IMU as having position fields. Make the sensor-frame interpretation clear and show the message frame/required TF status.

Below the slot cards, show a **Combined state contribution** summary. For example, show that wheel odometry contributes X/Y/VY and the Madgwick IMU contributes Yaw/VYaw in the baseline. This helps distinguish fields selected from a message from the filter state being estimated.

Global EKF settings should be grouped separately:

- Frequency and sensor timeout.
- 2D mode.
- Map, odom, base-link, and world frames.
- TF publication and timing options.
- Diagnostics/debug options when supported.

Keep covariance, initial state, and control-input configuration in a collapsed **Advanced** section. Use validated structured editors or matrix views rather than one giant text area. Only expose parameters verified against the installed Jazzy node.

Show source-specific and global restart requirements. Do not let the user edit production YAML through this screen.

## 4. Experiment workspace

Separate experiment execution from estimator configuration.

### Experiment definition

Provide:

- Experiment/run name.
- Motion profile.
- Linear/angular command limits and duration/settle settings relevant to that profile.
- Repeat count.
- Selected configuration profile/snapshot.
- A compact summary of the active topology and configured sensor/estimator rates.

Start with the motion profiles already supported by the lab: stationary, straight, reverse, spin, square, and figure-eight. Do not add new motion profiles merely to fill out the UI.

### Run readiness

Before enabling Run, present a readiness summary:

- Simulation and required publishers are available.
- Required source topics and message types are present.
- Required TF transforms and message frames are valid.
- Configuration validation passed.
- Ground truth is evaluation-only.
- Structural configuration changes have been applied by restarting where required.

Show blocking errors separately from non-blocking warnings. Do not allow a run to start with an invalid topology or a ground-truth fusion path.

### Repeats and sweeps

The initial page should reserve a clear area for repeat/sweep configuration, but the controls should only become active when the backend supports them. A sweep must identify which parameter varies and preserve all other settings in each immutable run snapshot.

## 5. Results within the Experiment workspace

Keep Results directly below the motion and trajectory row in the Experiment
workspace. The current ODOMETRY implementation has one focused result view:
the final filtered estimate from `/odometry/filtered` compared with
independent Gazebo ground truth.

The result categories are limited to:
- **Position:** XY distance error; report RMSE and time-integrated squared error (ISE).
- **Yaw:** wrapped heading error; report RMSE and ISE.
- **Linear velocity:** filtered forward-velocity error; report RMSE and ISE.
- **Angular velocity:** filtered yaw-rate error; report RMSE and ISE.

Show one time-series error plot for each category. Put the position and yaw
units in degrees/metres respectively, and label velocity units as m/s and
rad/s. Calculate ISE by trapezoidal integration of squared error over
simulation time.

The trajectory plot shows Gazebo ground truth plus the filtered path from
each saved configuration. Do not show raw wheel odometry or IMU trajectories
in this comparison. Align each path at its own initial pose and use equal
metres-per-pixel scaling on X and Y. Overlay only configurations that used
the same motion profile and reference path.

The Motion profile and trajectory cards share the Experiment row. At desktop
width, the Motion profile card uses one-eighth of the row and its sliders stack
in one column. The result metrics are kept separate from sensor diagnostics.
Do not imply that low simulation error proves real-hardware accuracy.

Future run history, additional sensor diagnostics, and broader sweep analysis
remain deferred until they are explicitly backed by the experiment backend.

### History

Show saved runs with name, time, profile, topology, result status, and configuration identity. Provide open/compare actions. Deletion must be explicit and must not remove the underlying configuration profile unintentionally.

## 6. Configuration and state feedback

The user should always be able to distinguish these states:

- **Saved:** editor matches the saved profile.
- **Unsaved:** local edits have not been saved.
- **Restart required:** changes affect topology, remapping, sensor mode, or another structural setting that cannot be safely hot-applied.
- **Applying:** a configuration is being validated/generated/applied.
- **Running:** an experiment is active and its configuration snapshot is fixed.
- **Blocked:** validation or runtime prerequisites prevent the requested action.
- **Warning:** the configuration is usable but has a known observability, timing, or correlation caveat.

Show value provenance where it matters: installed default, production baseline, lab default, or experiment override. After a run starts, show the immutable configuration snapshot used by that run; later editor changes must not silently alter it.

Use the standard SCROBOT message treatments and keep full messages readable above the action bar. Diagnostics/logs should be collapsible and should not displace the primary experiment workflow.

## 7. Visual and layout rules

- Follow the global shell, shared spacing scale, common card anatomy, telemetry tiles, masthead badge cluster, messaging treatments and action-bar geometry defined in `tools/labs/docs/FRONTEND.md`.
- Use a dark navy surface system with the established teal accent and consistent muted secondary text.
- Do not force cards to full width: keep related cards side by side where useful and use narrow cards for compact parameter groups.
- Stack parameter fields, sliders and dropdowns vertically inside narrow cards rather than compressing controls into one row.
- Keep the pipeline visually central and editors grouped by purpose.
- Prefer compact data tables for source inventories and repeatable cards for estimator slots.
- Use accordions for advanced covariance/control settings and runtime diagnostics.
- Preserve stable IDs and existing native control identity when moving or reorganizing existing elements.
- Desktop-first layout: optimize for 1920×1080 and 2560×1440, with a usable minimum workspace around 1280 px. A mobile layout is not a requirement for this lab.
- Avoid oversized explanatory copy, redundant status cards, and dense forms that expose every advanced parameter at once.

## 8. Legacy dashboard migration

The existing frontend has legacy Overview, Publishing, Performance, Hardware model, and Accuracy sections. Do not carry those sections forward as five peer-level destinations.

Map useful existing information into the new structure:

- Existing topic timing/diagnostics → Sources.
- Existing RTF/CPU/RAM metrics → global telemetry.
- Existing trajectory and error plots → the Results panel inside Experiment.
- Existing motion scenario controls → Experiment.
- Existing rate controls → the relevant source or estimator settings, with rate semantics clearly distinguished.

The old encoder hardware-emulation controls and synthetic stress controls must not be silently deleted or presented as core Madgwick/EKF settings. First identify which behaviors and metrics are still used by the current backend/tests. Keep them only if they remain part of a supported experiment, and otherwise defer sensor-quality emulation to the later milestone.

Do not remove working experiment metrics, run lifecycle safety checks, or diagnostics until their replacement is implemented and tested.

## 9. Frontend implementation sequence

1. Build the shared page shell, the Configure and Experiment workspaces, telemetry row, persistent action bar, status messages, and diagnostics container.
2. Build the Configure workspace layout with Sources, Pipeline, Madgwick, and EKF views using static/known baseline values.
3. Connect each control to the finalized experiment configuration model and validation output.
4. Build Experiment readiness and run controls without changing existing safe launch/stop behavior.
5. Migrate current metrics/plots into Results and add run history/comparison only when backed by stored snapshots.
6. Add browser-layout, accessibility, interaction, and existing ODOMETRY regression tests.

Do not implement a decorative graph or parameter controls that are not backed by a validated configuration/launch contract.
