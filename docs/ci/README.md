# SCROBOT CI Workflow Guide

**Baseline reviewed:** `main` at `13adc40cfe61c2fa6cecdf95c4fee74591cc5e72` (18 December 2026).  
**Scope:** Documentation of the existing workflow definitions. This guide does not change workflow behavior or branch protection.

This document is the map of SCROBOT's GitHub Actions CI: what each workflow checks, which changes cause it to run, and what a green result does and does not prove.

## 1. The mental model

A GitHub Actions workflow is an automation definition in `.github/workflows/*.yml`. It declares:

1. **Events** that can start it, such as a pull request update, a branch push, or a manual run.
2. **Filters** that decide whether the event is relevant, usually branch names and changed file paths.
3. **Jobs** that run on a runner. A job produces a check in the pull request's Checks tab.
4. **Steps** inside a job, such as installing dependencies, compiling code, or running tests.

The terms are not interchangeable:

- **Workflow:** the YAML file and its trigger rules.
- **Job/check:** a named unit of work GitHub reports as pending, successful, or failed.
- **Step:** one command or action inside a job.

A workflow can be skipped because its filters did not match. That is different from a workflow running and passing. Also, having a check does not by itself mean it is configured as a required merge check; required status is controlled separately by repository rules.

## 2. How to read the triggers

The trigger descriptions below use these rules:

- **PR:** A `pull_request` trigger with a `paths` list runs when a pull request changes at least one matching path. These workflows do not specify a PR target-branch filter, so the path-matching PR trigger is not limited to a particular target branch.
- **Push to named branches:** When a push trigger has both `branches` and `paths`, both conditions must match. Both the branch condition and the path condition must match for a push workflow to start.
- **Push branch filter:** The normal T1–T3 workflows use `branches: [main]`, so matching pushes to `main` run them. The two T4 platform workflows also push only to `main`.
- **Manual:** `workflow_dispatch` allows a user to start a workflow manually. A manual run is not waiting for a matching file change. For workflows whose jobs include a `github.ref == 'refs/heads/main'` guard, dispatch them against `main`; choosing another branch can leave the guarded job skipped.
- **Path patterns:** `/**` means files below a directory, while a named file matches that file. A negative pattern beginning with `!` excludes a path from a previously included pattern.

For a PR, look at the changed files and compare them with the workflow's PR path list. For a push, check both the branch name and the path list. If neither event nor path matches, the workflow does not run.

## 3. Proposed validation tiers

These tiers describe the intended scope of a check. They are a classification for people; they are **not currently a separate GitHub Actions gating mechanism**. All 16 subsystem workflows support manual dispatch. The stable PR gate and both runtime acceptance workflows also support manual dispatch.

| Tier | Scope | What it establishes |
|---|---|---|
| **T1 — Fast contracts** | Focused, mostly offline checks | A small, critical behavior or local contract has not regressed. |
| **T2 — Component/lab regression** | One lab, browser surface, or simulated subsystem | The affected component's code, configuration, UI, or generated artifacts satisfy their tests. |
| **T3 — Cross-component integration** | Several labs/packages or repository-wide contracts | Shared boundaries and component interactions remain consistent. |
| **T4 — Platform/build validation** | ROS distribution setup, dependency resolution, overlays, full package build | The platform-specific build environment and compiled package workspace remain valid. |

The tier is about validation scope, not a promise that a job has a particular runtime. Section 8 distinguishes the persistent-runner ROS build plus live-topic smoke, its manual diagnostic rerun, and the separate full 50-shuttle mission.

## 4. Workflow overview

| Workflow file | Category | Proposed tier | Job/check name | Trigger summary |
|---|---|---:|---|---|
| `lab_hub.yml` | Lab-specific | T1 | `offline` | PR paths; push to `main`; manual |
| `lab_layout_review.yml` | Cross-lab UI | T2 | `browser-layout` | PR paths; push to `main`; manual |
| `lighting_lab.yml` | Lab-specific | T2 | `offline-world-and-gui` | PR paths; push to `main`; manual |
| `mobility_lab.yml` | Lab-specific | T2 | `headless-contracts` | PR paths; push to `main`; manual |
| `odometry_lab.yml` | Lab-specific | T2 | `odometry-regressions` | PR paths; push to `main`; manual |
| `perception_labs.yml` | Lab-specific / perception | T2 | `offline-camera-compatibility` | PR paths; push to `main`; manual |
| `yolo_lab.yml` | Lab-specific | T2 | `offline-yolo-lab` | PR paths; push to `main`; manual |
| `nav2_lab.yml` | Lab-specific | T2 | `check` | PR paths; push to `main`; manual |
| `performance_lab.yml` | Lab-specific / performance | T2 | `check` | PR paths; push to `main`; manual |
| `drive_limits.yml` | Safety/capability contract | T1 | `drive-kinematics-and-yaml` | PR paths; push to `main`; manual |
| `merge_safety.yml` | Cross-cutting safety | T1 | `safety` | PR paths; push to `main`; manual |
| `magnetometer.yml` | Simulated subsystem wiring | T2 | `python3-check` | PR paths; push to `main`; manual |
| `nav2_integration.yml` | Subsystem integration | T3 | `integration` | PR paths; push to `main`; manual |
| `package_architecture.yml` | Cross-cutting architecture | T3 | `offline-contracts` | PR paths; push to `main`; manual |
| `nav2_sim_clock.yml` | ROS/Nav2 platform overlay | T4 | `overlay-build` | Push to `main`; manual; no PR trigger |
| `ros_package_build.yml` | Full ROS workspace build + live Gazebo smoke | T4 | `ros-jazzy-build-and-gazebo-smoke` | Push to `main`; manual; no PR trigger |
| `gazebo_runtime_smoke.yml` | Manual cached-workspace diagnostic | T4 | `verify-local-runner`; `headless-gazebo-runtime` | Manual dispatch on `main`; no PR or push trigger |

## 5. Workflow-by-workflow reference

### Lab-specific validation

#### SCROBOT Lab Hub — `lab_hub.yml`

**Check:** `offline`

**What it checks:** Python compilation, the Hub browser application's JavaScript syntax, and the Lab Hub unit tests. It uses Python 3.12 and installs PyYAML and pytest.

**Changes that trigger it:**
- `tools/labs/lab_hub/**`
- `tools/labs/shared/**`
- `.github/workflows/lab_hub.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Lighting Lab — `lighting_lab.yml`

**Check:** `offline-world-and-gui`

**What it checks:** Python compilation; Lighting Lab unit tests for SDF generation, YAML persistence, HSV/color handling, geometry, and dashboard behavior; syntax of every inline browser JavaScript block; dashboard boot/action initialization; and generation of an example lighting world with expected lights, shadows, and camera layout.

**Changes that trigger it:**
- `tools/labs/shared/**`
- `tools/labs/configs/labs/**`
- `tools/labs/lighting_lab/**`
- `src/scrobot_description/urdf/**`
- `src/scrobot_simulation/urdf/**`
- `src/scrobot_simulation/launch/**`
- `src/scrobot_simulation/worlds/badminton_court.sdf`
- `docs/real_comparison/lighting_lab.md`
- `.github/workflows/lighting_lab.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Mobility Lab — `mobility_lab.yml`

**Check:** `headless-contracts`

**What it checks:** Python and ROS launch syntax; wheel Xacro XML; expected lab controls; syntax of all inline browser JavaScript blocks; and headless system-identification tests.

**Changes that trigger it:**
- `tools/labs/shared/**`
- `tools/labs/configs/labs/**`
- `tools/labs/mobility_lab/**`
- `src/scrobot_description/urdf/scrobot.urdf.xacro`
- `src/scrobot_description/urdf/wheels.xacro`
- `src/scrobot_simulation/urdf/scrobot_sim.urdf.xacro`
- `src/scrobot_simulation/urdf/physics_gazebo.xacro`
- `src/scrobot_simulation/launch/mobility_lab.launch.py`
- `src/scrobot_simulation/launch/simulation.launch.py`
- `src/scrobot_simulation/launch/spawn_robot.launch.py`
- `src/scrobot_simulation/config/mobility_calibration.yaml`
- `src/scrobot_simulation/scripts/sim_motor_response.py`
- `src/scrobot_simulation/CMakeLists.txt` and `src/scrobot_simulation/package.xml`
- `src/scrobot_bringup/launch/sim.launch.py` and `src/scrobot_bringup/package.xml`
- `src/scrobot_control/launch/control_stack.launch.py`
- `.github/workflows/mobility_lab.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Odometry Lab — `odometry_lab.yml`

**Check:** `odometry-regressions`

**What it checks:** Python and launch syntax; Xacro XML; all inline browser JavaScript; and estimator/rate regression tests. It installs YAML, NumPy, and pytest dependencies.

**Changes that trigger it:**
- `tools/labs/shared/**`
- `tools/labs/configs/labs/**`
- `tools/labs/odometry_lab/**`
- `src/scrobot_simulation/config/odometry_calibration.yaml`
- `src/scrobot_simulation/urdf/sensors_gazebo.xacro`
- `src/scrobot_simulation/urdf/scrobot_sim.urdf.xacro`
- `src/scrobot_simulation/launch/simulation.launch.py`
- `src/scrobot_simulation/launch/spawn_robot.launch.py`
- `src/scrobot_simulation/launch/odometry_lab.launch.py`
- `src/scrobot_simulation/launch/odometry_rate_config.py`
- `src/scrobot_bringup/launch/sim.launch.py`
- `src/scrobot_localization/launch/localization.launch.py`
- `.github/workflows/odometry_lab.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Camera and AprilTags — `perception_labs.yml`

**Check:** `offline-camera-compatibility`

**What it checks:** Syntax of all inline browser JavaScript; Python and startup shell syntax; and camera/AprilTags tests covering calibration, Gazebo scene generation, tag geometry, and related compatibility contracts. It uses Python 3.12 with PyYAML, NumPy, and headless OpenCV.

**Changes that trigger it:**
- `tools/labs/shared/**`
- `tools/labs/configs/labs/**`
- `tools/labs/camera_lab/**`
- `src/scrobot_simulation/config/camera_calibration.yaml`
- `src/scrobot_simulation/launch/simulation.launch.py`
- `src/scrobot_simulation/launch/spawn_robot.launch.py`
- `src/scrobot_simulation/urdf/scrobot_sim.urdf.xacro`
- `src/scrobot_simulation/urdf/sensors_gazebo.xacro`
- `src/scrobot_debug/launch/yolo_dataset_capture.launch.py`
- `src/scrobot_simulation/worlds/badminton_court.sdf`
- `.github/workflows/perception_labs.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### YOLO Lab — `yolo_lab.yml`

**Check:** `offline-yolo-lab`

**What it checks:** Standalone YOLO Lab tests for its scene/configuration and browser-script contracts. It installs PyYAML and runs the lab's Python test suite.

**Changes that trigger it:**
- `tools/labs/shared/**`
- `tools/labs/configs/labs/**`
- `tools/labs/yolo_lab/**`
- `tools/labs/camera_lab/modes.py`
- `tools/labs/camera_lab/lighting_source.py`
- `tools/labs/camera_lab/tag_math.py`
- `tools/labs/lighting_lab/scene.py`
- `tools/labs/lighting_lab/config.py`
- `.github/workflows/yolo_lab.yml`

**When:** Matching PR; matching push to `main`. Manual dispatch is also available.

#### Nav2 Lab — `nav2_lab.yml`

**Check:** `check`

**What it checks:** Python compilation; browser JavaScript syntax; Node-based chart, timeline, geometry/math, and scoring contracts; and pytest coverage for configuration, geometry, planning, and tracking metrics.

**Changes that trigger it:**
- `tools/labs/nav2_lab/**`, excluding `tools/labs/nav2_lab/integration/**`
- `src/scrobot_tracker_controller/**`
- `tools/labs/shared/lab_configs.py`
- `tools/labs/shared/sim_speed.py`
- `src/scrobot_navigation/config/nav2_params.yaml`
- `.github/workflows/nav2_lab.yml`

**When:** Matching PR; matching push to `main`. Manual dispatch is also available. The integration subdirectory is intentionally excluded because it has its own workflow.

#### Performance Lab — `performance_lab.yml`

**Check:** `check`

**What it checks:** Python compilation for Performance Lab and the simulation bringup launch file; browser JavaScript syntax; and tests for clock timebases, full-stack wiring, and safe settings.

**Changes that trigger it:**
- `tools/labs/performance_lab/**`
- `tools/labs/configs/labs/performance_lab.yaml`
- `tools/labs/shared/lab_configs.py`
- `src/scrobot_bringup/launch/sim.launch.py`
- `.github/workflows/performance_lab.yml`

**When:** Matching PR; matching push to `main`. Manual dispatch is also available.

### Cross-cutting contracts and UI

#### Lab layout and browser regression — `lab_layout_review.yml`

**Check:** `browser-layout`

**What it checks:** Generated theme/UI consistency, shared JavaScript syntax, visual-style and layout unit tests, dashboard boot, browser layout across 23 views at six widths including 2K, and wide Hub/Nav2 layout without ROS. It uploads screenshots and source-identification artifacts with seven-day retention.

**Changes that trigger it:**
- `tools/labs/shared/**`
- `tools/labs/lab_hub/**`
- `tools/labs/nav2_lab/**`
- `tools/labs/tests/**`
- `tools/labs/lighting_lab/**`
- `tools/labs/camera_lab/**`
- `tools/labs/mobility_lab/**`
- `tools/labs/odometry_lab/**`
- `tools/labs/yolo_lab/**`
- `tools/labs/mesh_lab/**`
- `tools/labs/performance_lab/**`
- `.github/workflows/lab_layout_review.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Package Architecture Contracts — `package_architecture.yml`

**Check:** `offline-contracts`

**What it checks:** Package architecture rules; mission sweep geometry; dry-run full-mission runner behavior for the supported profiles; mission acceptance tests; unified lab UI controls; synchronized visual styles and shared UI components; and Python compilation across `src` and `tools`.

**Important limit:** The mission runner in this workflow is exercised in **dry-run** mode. This does not start Gazebo or prove that a live simulated mission succeeds.

**Changes that trigger it:**
- `src/**`
- `tools/**`
- `docs/real_comparison/**`
- `.github/workflows/package_architecture.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Consolidated lab and wheel-safety regression — `merge_safety.yml`

**Check:** `safety`

**What it checks:** The merged command-pipeline safety regression and the physical wheel-speed limiter test. It combines the command-level safety contract with the wheel envelope regression.

**Changes that trigger it:**
- `src/scrobot_control/**`
- `tools/labs/tests/test_merge_safety.py`
- `.github/workflows/merge_safety.yml`

**When:** Matching PR; matching push to `main`. Manual dispatch is also available.

### Subsystem and integration validation

#### Drive wheel velocity limits — `drive_limits.yml`

**Check:** `drive-kinematics-and-yaml`

**What it checks:** Body velocity and acceleration limits, current Nav2 SMC controller configuration, wheel RPM conversion, and the coupled wheel-speed envelope. It verifies the configuration against wheel-derived limits rather than assuming the older Regulated Pure Pursuit controller parameters.

**Changes that trigger it:**
- `src/scrobot_control/**`
- `src/scrobot_navigation/config/nav2_params.yaml`
- `src/scrobot_collection/config/local_collect.yaml`
- `src/scrobot_mission/config/local_collect.yaml`
- `src/scrobot_description/urdf/ros2_control_real.xacro`
- `src/scrobot_debug/config/controllers_control_stack_check.yaml`
- `.github/workflows/drive_limits.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Simulated Magnetometer Wiring — `magnetometer.yml`

**Check:** `python3-check`

**What it checks:** Launch-file Python syntax and static integration contracts for the simulated magnetometer: Xacro link and mount, Gazebo sensor plugin, `/imu/mag` topic and frame, Gazebo-to-ROS bridge message type, world plugin, and launch-argument forwarding/defaults through bringup and localization.

**Important limit:** These are static wiring/configuration assertions. This job does not boot Gazebo and observe live magnetometer messages.

**Changes that trigger it:**
- `src/scrobot_simulation/launch/**`
- `src/scrobot_simulation/urdf/**`
- `src/scrobot_simulation/config/ros_gz_bridge.yaml`
- `src/scrobot_debug/launch/full_mission_check.launch.py`
- `src/scrobot_debug/launch/localization_check.launch.py`
- `src/scrobot_localization/launch/localization.launch.py`
- `.github/workflows/magnetometer.yml`

**When:** Matching PR; matching push to `main`; manual dispatch.

#### Nav2 Integration Lab — `nav2_integration.yml`

**Check:** `integration`

**What it checks:** Python compilation for integration and planning server code; integration browser JavaScript syntax; and pytest regressions for configuration, metrics, scorecard, layout, and lab cleanup contracts.

**Changes that trigger it:**
- `tools/labs/nav2_lab/integration/**`
- `tools/labs/nav2_lab/planning/web_server.py`
- `tools/labs/shared/**`
- `tools/labs/tests/test_lab_cleanup.py`
- `.github/workflows/nav2_integration.yml`

**When:** Matching PR; matching push to `main`. Manual dispatch is also available. The workflow comment describes this as running on PR updates and then again on `main` after merge.

### ROS platform and build validation

#### Nav2 Jazzy ROS Clock Overlay Build — `nav2_sim_clock.yml`

**Check:** `overlay-build`

**What it checks:** Installs matching Nav2 Jazzy controller and velocity-smoother packages, builds the SCROBOT ROS clock overlay, then verifies that the overlay packages take precedence over the apt-installed versions and contain the expected provenance markers.

**Changes that trigger it:**
- `tools/labs/performance_lab/prepare_nav2_sim_clock.py`
- `tools/labs/performance_lab/tests/test_nav2_clock_overlay.py`
- `.github/workflows/nav2_sim_clock.yml`

**When:** Matching push to `main`; manual dispatch. There is no PR trigger. The job has a 45-minute timeout.

#### SCROBOT ROS 2 Jazzy Package Build — `ros_package_build.yml`

**Check:** `ros-jazzy-build-and-gazebo-smoke`

**What it checks:** Verifies the pre-provisioned ROS 2 Jazzy and Gazebo Harmonic environment; runs `rosdep check` against the installed dependencies; builds all 15 SCROBOT ROS packages with colcon using the persistent build/install/log cache; checks installed packages, executables and launch entrypoints; runs architecture, mission and full-mission runner contract tests; then launches headless Gazebo and verifies live sensor/clock topics.

**Important limit:** This workflow does launch the headless Gazebo world and verifies live `/clock`, camera IMU, magnetometer, and ground-truth odometry messages. It does not run YOLO inference, navigation, shuttle collection, or the full mission.

**Changes that trigger it:**
- `src/**`
- `tools/**`
- `.github/workflows/ros_package_build.yml`

**When:** Matching push to `main`; manual dispatch. There is no PR trigger. The job has a 90-minute timeout.

## 6. What currently overlaps—and why

Some changes intentionally start more than one workflow:

1. **Shared lab code fans out.** Changes under `tools/labs/shared/**` can start the affected lab regressions as well as the cross-lab layout/browser review. That is useful because shared components have multiple consumers.
2. **The repository-wide architecture check is broad.** `package_architecture.yml` watches all of `src/**` and `tools/**`, so a focused component change can start both its local test and repository-level contracts. This is a deliberate safety net, but it can duplicate compilation or some lower-level test coverage.
3. **Lab UI and lab behavior are separate concerns.** For example, Lighting Lab changes can run both `lighting_lab.yml` and `lab_layout_review.yml`. The first focuses on Lighting Lab behavior and generated world data; the second focuses on shared UI/layout behavior across labs.
4. **Nav2 is split by scope.** The main Nav2 Lab workflow excludes its integration directory, while `nav2_integration.yml` owns those integration tests. This separation avoids treating the lab's unit/regression checks and its broader integration checks as the same thing.

Overlap is not automatically bad. Keep it when the workflows prove different things; consolidate only when the same test responsibility is genuinely duplicated.

## 7. Standard trigger policy

The trigger policy implemented by the current workflow definitions is:

- **Normal validation (T1–T3):** path-filtered PR checks and matching pushes
  to `main`; the component workflows also support manual dispatch.
- **Long-running platform validation (T4):** `nav2_sim_clock.yml` and
  `ros_package_build.yml` run on matching pushes to `main` and by manual
  dispatch. Neither has a PR trigger.
- **Persistent runner security:** the ROS build, overlay build, manual smoke,
  and full mission are guarded to run on `main`; the self-hosted runner is not
  used for untrusted fork PR code.
- **Shared lab code fans out:** changes under `tools/labs/shared/**` can
  trigger the relevant lab regressions and cross-lab layout checks.
- **Performance Lab:** push runs are limited to `main`, not arbitrary
  feature-branch pushes.

### Why keep the T4 exception?

The ROS workspace build and Nav2 clock overlay are expensive workstation
jobs (90-minute and 45-minute job limits respectively). They are deliberately
kept out of the ordinary PR loop. The ROS workspace job serializes access to
the persistent colcon cache and includes the bounded live Gazebo topic smoke.
Use manual dispatch when an explicit platform build is needed before merging
a high-impact change.

The full mission remains a separate manual acceptance workflow because it
requires the trained YOLO model and the dedicated workstation environment.
A successful build or topic smoke is not evidence that a 50-shuttle mission
completed.


## 8. Runtime system acceptance coverage

Three workflows provide live platform evidence at different levels. They
must not be treated as interchangeable.

### ROS 2 Jazzy build and headless Gazebo topic smoke — `ros_package_build.yml`

**When:** A matching push to `main`, or manual dispatch against `main`.
It runs on the persistent self-hosted runner labelled
`self-hosted`, `linux`, `x64`, `ros2-jazzy`, and `gazebo-harmonic`.

**What it does:** Verifies the installed ROS/Gazebo environment and rosdep
dependencies; builds all SCROBOT ROS packages using the persistent colcon
workspace; checks installed packages and launch entrypoints; runs Python
architecture and mission acceptance tests; then launches the headless
badminton-court simulation and waits for live messages on:

- `/clock`
- `/camera/camera/imu`
- `/imu/mag`
- `/evaluation/ground_truth_odom`

It uploads build and runtime evidence as a GitHub Actions artifact.

**Limit:** This proves the workspace builds and the selected runtime topics
are alive. It does not run YOLO inference, Nav2 navigation, shuttle pickup, or
the 50-shuttle mission. It has no pull-request trigger.

### Manual cached-workspace Gazebo smoke — `gazebo_runtime_smoke.yml`

**When:** Manual dispatch from `main` only, on the same persistent runner.
The diagnostic job reports runner identity and checks the persistent cache;
the runtime job verifies that ROS 2 can discover `scrobot_simulation` from
the isolated/merged colcon install and reruns the live-topic smoke.

**Purpose:** This is a focused diagnostic rerun after the combined build has
populated the cache. It does not rebuild the workspace or install
dependencies. If the cached package is missing, run the main ROS build
workflow and inspect its build/assertion steps.

### Full Gazebo 50-shuttle mission — `full_mission_self_hosted.yml`

**When:** Manual dispatch from `main` only. It runs on a dedicated
self-hosted workstation with the labels `self-hosted`, `linux`, `x64`,
`ros2-jazzy`, `gazebo-harmonic`, and `yolo-shuttle-model`.

**What it does:** Builds the ROS workspace, runs the actual
`tools/real_comparison/run_full_mission.py` test with 50 shuttles and the
selected sensor profile, and preserves the runner manifest, evaluator CSV,
ROS/Gazebo launch log, and build log as a GitHub Actions artifact.

The runner validates `COMPLETE`, 50 eligible and 50 collected shuttles,
zero remaining eligible shuttles, zero collection-event delta, position RMSE
at or below 0.20 m, and at most one failed capture check. A zero-failure
capture run is desirable; one failed attempt is within the current configured
acceptance threshold.

**Limit:** The workflow remains manual and only executes on `main` because
the trained model and Gazebo workstation environment are not available on
GitHub-hosted runners. A workflow definition is not evidence of a passed
mission. Require a completed run with a `PASSED` runner manifest and matching
evaluator results in its artifact.

See [runtime acceptance setup](runtime-acceptance.md) and the
[workstation full-mission runbook](../real_comparison/full_mission_regression.md)
before registering or dispatching the dedicated workstation runner.


## 9. How to use this guide when changing code

Before opening a PR:

1. Identify the files being changed.
2. Find those paths in the workflow trigger lists above.
3. Expect each matching PR workflow to run. Some checks intentionally fan out.
4. After pushing, inspect the PR Checks tab. Distinguish **skipped/not triggered** from **failed**.
5. Read the job log for a failed check; the check name tells you which validation responsibility failed.
6. For a high-impact change, ask whether the current path filters cover every affected consumer—not only the file's owning lab.

When adding a new workflow, document its owner, category, tier, check name, trigger paths, validation scope, and known limitations here. When changing a workflow's `on:` or job steps, update this guide in the same PR.

## 10. Maintenance rules

The stable pull-request job is `PR Required Gate` in
`.github/workflows/pr_gate.yml`. It runs for every PR targeting `main`
without a path filter and is the only workflow check suitable for a stable
required-status context. Keep path-filtered subsystem checks supplemental:
unrelated PRs may not create those checks.

When reviewing repository settings, verify that the `main` protection rule
requires a pull request and the exact status check `PR Required Gate`.
Do not assume a workflow is required merely because it exists or usually
passes.

When a workflow's trigger, job name, runner, dependency preflight, or validation
scope changes, update the relevant row and section in this guide in the same
PR. Keep the trigger description grounded in `.github/workflows/*.yml`,
including job-level branch guards as well as top-level events.

