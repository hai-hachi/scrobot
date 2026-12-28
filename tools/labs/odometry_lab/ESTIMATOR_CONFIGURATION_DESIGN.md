# ODOMETRY Lab: Configurable Sensor-Fusion Experiments

**Status:** Draft design / implementation plan  
**Scope:** ODOMETRY lab only  
**Target branch:** `main`  
**ROS distribution:** ROS 2 Jazzy

## 1. Goal

Rework the ODOMETRY lab into a configurable sensor-fusion experimentation environment. An experiment should be able to vary:

- Madgwick algorithm parameters and supported input configuration.
- EKF parameters, sensor sources, and per-source measurement selection.
- Sensor acquisition and publication frequencies, plus EKF prediction/output frequency.
- Supported estimator topology: which nodes are enabled and how their inputs and outputs are connected.
- Later, controlled sensor-quality effects such as noise, bias, latency, jitter, and dropout.

The lab should save named configurations, launch each experiment with isolated generated ROS parameter files, execute repeatable motion tests, and compare results against independent Gazebo ground truth.

## 2. Non-goals and constraints

- Do not rewrite or fork `imu_filter_madgwick` or `robot_localization`. Use their existing ROS 2 Jazzy nodes and parameter contracts.
- Do not make experiment changes to production localization/controller YAML by default.
- Do not fuse Gazebo ground truth into Madgwick or EKF in evaluation runs.
- Do not present requested frequencies as measured frequencies.
- Do not treat Madgwick as having a free-standing output-rate parameter. It is input-driven; `constant_dt` changes integration timing, not message throttling.
- Do not add arbitrary ROS message types in the first implementation. Initially support the sources that SCROBOT's simulation already provides.

## 3. Existing baseline

The current ODOMETRY lab already provides isolated Gazebo experiments, motion profiles, telemetry, result recording, and comparison against independent truth. It uses:

- Wheel odometry: `/diff_drive_controller/odom`
- Raw transformed IMU: `/imu/data_raw`
- Madgwick output: `/imu/data`
- Optional simulated magnetometer: `/imu/mag`
- Independent Gazebo reference: `/evaluation/ground_truth_odom`

Current EKF selection in `src/scrobot_localization/config/ekf.yaml`:

- Wheel odometry selects X, Y, and VY (indices 0, 1, 7).
- Madgwick IMU output selects yaw and VYaw (indices 5, 11).
- Wheel yaw/yaw-rate are deliberately not fused in the baseline.
- The EKF runs in 2D mode, uses `world_frame: odom`, and currently targets 100 Hz.

The 15-state EKF selection order is:

`X, Y, Z, Roll, Pitch, Yaw, VX, VY, VZ, VRoll, VPitch, VYaw, AX, AY, AZ`.

Each EKF sensor slot has a message type/topic and a 15-element boolean field-selection mask. A mask is interpreted in the input message's frame, with TF used for frame conversion. Unsupported fields for a message type must be disabled in the editor.

The localization launch currently accepts `ekf_params`, but the Madgwick parameter file is loaded by a fixed package-share path. The isolated ODOMETRY launch can supply an EKF override and a magnetometer launch argument. The rate generator currently clones baseline configs and changes controller/EKF rates only; it does not yet generate arbitrary Madgwick or EKF configurations.

### Important effective-configuration detail

The installed/shared `imu_filter.yaml` currently has `use_mag: false`, while the isolated ODOMETRY launch defaults `use_magnetometer` to true and passes that value into Madgwick. The lab must show the effective runtime setting, not just the value written in the baseline YAML. Physical/standalone localization can have a different default.

## 4. Conceptual architecture

Separate three distinct concepts:

1. **Available sensor sources** — which streams exist, their message type, topic, frame, availability, and rates.
2. **Estimator subscriptions and selections** — which sources each estimator consumes, and which message fields the EKF fuses.
3. **Estimated states and evaluation** — what the estimator produces and how the result is scored against independent truth.

The pipeline view should make these connections explicit:

```text
Wheel odometry -------------------------------> EKF
                                                 |
Raw IMU --> Madgwick --> orientation IMU ------+--> /odometry/filtered
    |                                            |
    +--> raw IMU (alternative experiment) ------+

Optional magnetometer --> Madgwick only

Gazebo ground truth ---------------------------> Evaluation only
```

Ground truth must never be a selectable estimator input in benchmark mode.

## 5. Frequency model

The UI and configuration model must distinguish:

| Rate | Meaning |
|---|---|
| Wheel controller/update rate | Controller's actual update cadence |
| Wheel odometry publish rate | Rate of `/diff_drive_controller/odom` publication |
| IMU acquisition rate | Gazebo sensor or physical IMU sample rate |
| Magnetometer acquisition rate | Gazebo sensor or physical sensor sample rate |
| Madgwick processing | Input-driven; for MARG, dependent on synchronized IMU/magnetometer availability |
| EKF frequency | EKF prediction/output frequency |
| Ground-truth rate | Gazebo reference publication rate |

A 200 Hz EKF can predict/publish more often than a 100 Hz sensor arrives, but it does not create additional independent measurements. Likewise, `constant_dt` is not an output-rate control.

For every stream, show requested/configured rate separately from measured header-stamp rate, wall-arrival rate, jitter, age/freshness, and dropouts. Never imply that raising a simulation publish setting changes the physical sensor or STM32 controller cadence.

## 6. Configuration model

Introduce a canonical experiment configuration schema (versioned). The exact schema must be finalized after tracing existing GUI settings and ROS launch contracts; the following is a conceptual starting point, not a ready-to-use parameter file:

```yaml
schema_version: 2

experiment:
  name: baseline_madgwick_ekf

sensors:
  wheel:
    enabled: true
    topic: /diff_drive_controller/odom
  imu:
    enabled: true
    topic: /imu/data_raw
    rate_hz: 100
  magnetometer:
    enabled: true
    topic: /imu/mag
    rate_hz: 100

estimators:
  madgwick:
    enabled: true
    inputs:
      imu: /imu/data_raw
      magnetometer: /imu/mag
    parameters:
      use_mag: true
      gain: 0.1
      world_frame: enu

  ekf:
    enabled: true
    frequency: 100
    two_d_mode: true
    inputs:
      - name: wheel
        type: odometry
        topic: /diff_drive_controller/odom
        fields: {x: true, y: true, vy: true}
      - name: madgwick
        type: imu
        topic: /imu/data
        fields: {yaw: true, vyaw: true}

evaluation:
  ground_truth_topic: /evaluation/ground_truth_odom
  fuse_ground_truth: false
```

The model must preserve provenance: which values came from installed defaults, the production baseline, or the experiment profile.

## 7. Estimator editors

### 7.1 Madgwick

Group controls by purpose:

- **Inputs:** IMU source/remapping, magnetometer enable/disable and topic/remapping.
- **Algorithm:** gain/beta, zeta, stateless mode, constant_dt.
- **Reference/frame:** ENU/NED/NWU, yaw offset, declination, magnetic bias calibration.
- **Output:** TF behavior, gravity removal, debug topics, orientation covariance metadata.

Verify exact Jazzy parameter names, defaults, ranges, and dynamic/read-only behavior from the installed source before exposing controls. Topic selection is primarily launch remapping; not every connection is a node parameter. Magnetometer mode and structural changes should require restart. Do not promise gyro-bias estimation through zeta in IMU-only mode without verifying the installed implementation; the inspected Jazzy implementation's bias-compensation path is associated with MARG.

### 7.2 EKF

Group controls by purpose:

- **Sensor slots:** add/remove sequential indexed `odomN`, `imuN`, `poseN`, and `twistN` inputs supported by `robot_localization`.
- **Message source:** message type, topic, frame, and source availability.
- **Measurement selection:** 15-state checkbox grid for each source, with fields unsupported by the message type disabled.
- **Per-source processing:** queue size, differential, relative, rejection thresholds, and IMU gravity-removal behavior where applicable.
- **General filter:** frequency, sensor_timeout, 2D mode, frames, TF and diagnostics settings.
- **Advanced:** process-noise covariance, initial-estimate covariance, initial state, and control-input prediction only when supported by the ROS 2 Jazzy node.

The UI should show both each source's selected fields and a combined state-contribution summary (e.g. X receives wheel measurements; Yaw receives IMU orientation). Clearly distinguish message fields consumed from state variables estimated.

## 8. Topology and validation

The lab should initially support a small set of explicit, tested topologies:

1. **Baseline:** wheel odometry plus Madgwick output into EKF; optional magnetometer into Madgwick.
2. **Wheel-only:** wheel source into EKF with an appropriate measurement mask.
3. **Raw-IMU variant:** raw IMU directly into EKF, bypassing Madgwick, with carefully selected fields.
4. **Future additions:** other supported sensor slots and combinations after their message, frame, covariance, and observability contracts are tested.

Validation must run before launch and fail closed for unsafe/invalid cases:

- Source topic is available and has the expected ROS message type.
- Required TF transforms exist and the frame IDs are compatible.
- EKF source numbering is sequential.
- Selected fields exist in that message type.
- Covariance values are finite and valid.
- Sensor rates and timing parameters are within bounds.
- Estimator graph has valid active inputs and outputs.
- Ground-truth topics cannot be connected to estimator inputs in evaluation mode.
- Warn when yaw has no absolute/external reference.
- Warn about correlated measurements and possible double-counting (for example, Madgwick orientation and the same raw IMU components treated as independent EKF observations).
- Warn when EKF frequency exceeds available measurement rates; do not reject solely for that reason.

## 9. Configuration generation and launch design

Keep production YAML as immutable baselines and generate isolated, content-addressed experiment files under a lab-specific directory such as:

`~/.ros/scrobot_odometry_lab/configurations/`

The generator should produce at least:
- Madgwick YAML
- EKF YAML
- Controller/wheel-odometry overrides where needed
- A normalized configuration snapshot and hashes

Extend `localization.launch.py` with a `madgwick_params` argument analogous to the existing `ekf_params` argument. Extend `odometry_lab.launch.py` to pass both generated parameter files and supported remappings/topology options.

Preserve the distinction between:
- node parameters (YAML),
- ROS topic remappings,
- simulator sensor acquisition settings,
- estimator output/prediction settings.

Do not mutate production YAML when creating, saving, loading, or running an experiment. Keep any future explicit publish-to-simulation operation separate, opt-in, backed up, and confirmed.

## 10. Experiment management and reproducibility

Every run must store:
- Complete normalized experiment configuration.
- Effective runtime parameters queried from active nodes where possible.
- Git commit and configuration hashes.
- Simulation world/physics and sensor settings.
- Requested and measured stream rates, timing, freshness, and dropout statistics.
- Run profile, repeat index, logs, output streams, metrics, and outcome.

Support:
- Named profiles (save/load/copy).
- One-off runs.
- Repeated runs with the same configuration.
- Parameter sweeps where one or more values vary while the rest remain fixed.
- Side-by-side result comparison.

Comparison metrics should include orientation error/drift/convergence; localization X/Y/yaw RMSE and final errors; sensor rates/jitter/freshness; and system RTF/CPU/RAM/processing delay. Report simulation and physical-robot results separately.

## 11. Proposed UI information architecture

1. **Sensor Sources** — inventory, message types, frames, health and measured rates.
2. **Estimator Pipeline** — graph of enabled nodes and connections.
3. **Madgwick** — input configuration, algorithm, frame and output.
4. **EKF** — sensor slots, 15-state masks, processing, covariance and global settings.
5. **Experiment Setup** — motion, timing, simulation quality settings and repeat count.
6. **Results & Comparison** — trajectory, errors, rates, system performance, history and config diffs.

The pipeline should be the central visualization. Editors configure nodes represented in the pipeline. Keep an action/status area for profile save/load, active configuration, restart-required state, simulation controls, and experiment status.

## 12. Implementation milestones

1. **Configuration architecture:** schema, baseline profile, validation, provenance, immutable snapshots.
2. **Estimator configuration:** Madgwick and EKF editors; generated Madgwick/EKF parameter files; launch integration.
3. **Pipeline topology:** node activation, supported routes, topic remapping and validation/warnings.
4. **Experiment manager:** named profiles, repeated runs, parameter sweeps, comparison and reproducibility.
5. **Advanced sensor quality:** controlled bias/noise/latency/jitter/dropout and expanded sensor types.

Start with the sensors already present in SCROBOT simulation: wheel odometry, D435i IMU, simulated magnetometer, and independent Gazebo ground truth. Leave broader ROS message support and physical sensor-quality calibration for later milestones.

## 13. Acceptance criteria for the first implementation milestone

- A saved baseline profile reproduces the current lab's effective configuration.
- A user can change Madgwick gain and magnetometer mode without editing source production YAML.
- A user can change EKF frequency and the current wheel/IMU 15-state selection masks.
- A generated configuration is validated before launch and applied only to the isolated experiment.
- Structural changes are clearly marked restart-required.
- The active UI clearly shows effective parameters, topics, selected measurements and measured rates.
- Ground truth remains evaluation-only.
- Every experiment stores a complete reproducible configuration snapshot.
- Existing ODOMETRY motion tests, result metrics, diagnostics, and safe simulation lifecycle remain intact.

## 14. Relevant code to inspect before implementation

- `tools/labs/odometry_lab/README.md`
- `tools/labs/odometry_lab/core.py`
- `tools/labs/odometry_lab/backend/runtime.py`
- `tools/labs/odometry_lab/backend/http_api.py`
- `tools/labs/odometry_lab/web_server.py`
- `tools/labs/odometry_lab/config/lab.yaml`
- `src/scrobot_simulation/launch/odometry_lab.launch.py`
- `src/scrobot_simulation/launch/odometry_rate_config.py`
- `src/scrobot_localization/launch/localization.launch.py`
- `src/scrobot_localization/config/imu_filter.yaml`
- `src/scrobot_localization/config/ekf.yaml`

See also:
- ROS 2 Jazzy `imu_filter_madgwick`: https://github.com/CCNYRoboticsLab/imu_tools/tree/jazzy/imu_filter_madgwick
- ROS 2 Jazzy `robot_localization`: https://github.com/cra-ros-pkg/robot_localization/tree/jazzy-devel

---

**Implementation instruction:** Start by auditing the live branch and converting this design into a concrete schema, validation contract, and launch contract. Do not start by adding controls directly to the current HTML. Keep this PR limited to ODOMETRY estimator configuration and experimentation.
