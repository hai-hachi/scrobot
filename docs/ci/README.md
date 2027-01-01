# SCROBOT CI workflow guide

## Purpose

Workflows orchestrate tests; Python/JavaScript assertions and the lab
specifications define what the checks mean. The test-only
[contract registry](../../tools/labs/tests/contract_registry.json) identifies
nine backends and eleven dashboard pages; the standalone
catalog remains the runtime inventory authority. See the
[lab standards and adoption record](../../tools/labs/docs/CONTRACT_STATUS.md).

The S1–S5 CI refactor changes documentation, tests and workflow orchestration
only. It does not change lab UI, backend or production behavior.

Lab Hub has been retired. The standalone catalog is `tools/labs/catalog.py`.
The optional open-all launcher is retained. The live runtime workflow starts
and stops each standalone server directly on the dedicated workstation.

## Workflow inventory

| Workflow | Job/check responsibility | Trigger / runner |
| --- | --- | --- |
| `pr_gate.yml` | **PR Required Gate**: actionlint checksum and lint, Python syntax, architecture, Mission backend and geometry, both full-mission dry runs and acceptance contract tests | Every PR to main, main push, manual / hosted |
| `lab_domain_contracts.yml` | Eleven named matrix jobs: Lighting, Mesh, Mobility, Odometry, Camera/AprilTags, YOLO, Performance, Nav2 Planner/Tracker/Integration, Mission | All lab or src changes, Lighting comparison doc, workflow changes; PR/main push/manual / hosted |
| `lab_shared_contracts.yml` | Full shared Python and JavaScript tests, lab inventory, structure, actions, message routing, YAML ownership, lifecycle, log integrity, results, visual tokens, layout and legacy alias guards | Lab/src changes and shared/domain workflow changes; PR/main push/manual / hosted |
| `lab_browser_layout.yml` | Real browser shell, component geometry and interaction, responsive layouts and screenshots | Listed lab/shared/test paths; PR/main push/manual / hosted |
| `lab_server_boot.yml` | Every backend import, CLI help, actual HTTP dashboard and asset serving | Lab and relevant ROS launch paths; PR/main push/manual / hosted |
| `lab_runtime_live.yml` | Direct standalone session startup, health and owned-process shutdown | Manual / self-hosted |
| `robot_contracts.yml` | Separate drive-kinematics, coupled-wheel command safety, and simulated magnetometer wiring jobs | src changes, relevant test/workflow changes; PR/main push/manual / hosted |
| `ros_package_build.yml` | ROS Jazzy dependencies, complete colcon build, installed packages/entrypoints, architecture/mission acceptance and live Gazebo messages | main push for src/tools and workflow changes, manual on main / self-hosted |
| `nav2_clock_overlay.yml` | Version-matched Nav2 clock overlay build and provenance | main push on overlay script/test/workflow paths, manual on main / self-hosted |
| `gazebo_runtime_smoke.yml` | Manual runner diagnostics and live Gazebo/ROS message smoke using cached build | Manual; headless job on main / self-hosted |
| `full_mission_acceptance.yml` | Actual 50-shuttle mission with selected model/device/profile and uploaded evidence | Manual on main / self-hosted |

The stable job **PR Required Gate** has not been renamed or weakened.
Confirm branch protection in GitHub Settings. Do not make every
path-filtered job a required status: unrelated PRs may not create it.
See [required gate and hardening](required-gate.md).

## Domain matrix

Each job has an isolated Python process/runner, with the canonical lab
import roots. The matrix deliberately runs all fast lab suites for
lab/source changes until dependency-aware selection is validated.
This avoids missing upstream calibration consumers. Jobs do not fail fast
as a group, so a failure in one lab does not cancel evidence from others.

| Domain | Sources of checks |
| --- | --- |
| Lighting | `tools/labs/lighting_lab/tests/`, inline JS syntax, dashboard boot, generated example scene |
| Mesh | `tools/labs/mesh_lab/tests/` (including recorder) |
| Mobility | `tools/labs/mobility_lab/tests/`, wheel Xacro and controls, inline JS and launch syntax |
| Odometry | `tools/labs/odometry_lab/tests/`, sensor Xacro, inline JS and launch syntax |
| Camera | `tools/labs/camera_lab/tests/`, inline JS, start.sh and launch syntax |
| YOLO | `tools/labs/yolo_lab/tests/` |
| Performance | `tools/labs/performance_lab/tests/`, app.js and launch syntax |
| Nav2 Planner | `tools/labs/nav2_lab/tests/` and `planning/tests/`, planner and shared RTF JS syntax |
| Nav2 Tracker | `tools/labs/nav2_lab/tracking/tests/` Python and five CJS test suites, tracking JS syntax |
| Nav2 Integration | `tools/labs/nav2_lab/integration/tests/` and browser syntax |
| Mission | `tools/labs/tests/test_mission_lab.py` |

Pytest collects both unittest classes and pytest-style tests. Extracted
`check_*.py` scripts preserve the former inline workflow assertions and
can be run directly from the repository root. Shared unit tests no longer
depend on a particular lab workflow selecting them. See
[lab test guide](../../tools/labs/tests/README.md).

## Validation levels and evidence

| Level | Evidence | Not established |
| --- | --- | --- |
| Static/contract | Language syntax, source invariants, deterministic unit tests | Actual ROS/Gazebo readiness or rendered layout |
| Browser | Playwright/Chromium rendered DOM, controls, geometry, layout artifacts | Sensor accuracy or physical/mission success |
| Server boot | Isolated actual HTTP handlers, entrypoint imports and dashboard assets | Live simulation processes |
| Live runtime | Owned processes and required readiness checks on real workstation | All experiment thresholds |
| Engineering acceptance | Completed experiment/mission evidence with frozen configuration and acceptance criteria | Generalization beyond that tested environment |

Browser review keeps the six-width standalone matrix, native-wide
Nav2 checks and Mission FHD/QHD exception. Screenshots and the exact
reviewed source are retained as artifacts; they are offline fixtures.
Server boot and live runtime remain separate.

The ROS package build intentionally repeats core architecture and mission
contracts against the installed workspace. The unconditional PR gate
also retains all its essential Mission checks. Those repetitions are
deliberate rather than independent test definitions.

Self-hosted builds use the persistent colcon cache and shared concurrency
group where configured. Keep them off automatic PR execution. Full
mission acceptance checks the actual mission runner result, not merely
workflow completion: COMPLETE, 50 eligible and collected, zero remaining,
zero collection-event delta, position RMSE <= 0.20 m and at most one
failed capture under the current default criteria. Verify the manifest
and evaluator artifact. See the retained
[workstation runbook](../../docker/docs/real_comparison/full_mission_regression.md)
and [runtime acceptance setup](../../docker/docs/ci/runtime-acceptance.md);
their historical workflow filenames predate this refactor.

## Migration map (21 to 11)

- Lighting, Mobility, Odometry, perception, YOLO, Performance, Nav2,
  Nav2 Integration workflows -> `lab_domain_contracts.yml`.
  Mesh and Mission receive named jobs.
- `package_architecture.yml` -> existing PR gate for architecture/mission,
  shared contracts for UI/asset checks, and Mesh domain for recorder tests.
- `lab_layout_review.yml` -> `lab_browser_layout.yml` plus shared contracts.
- `drive_limits.yml`, `merge_safety.yml`, `magnetometer.yml` ->
  `robot_contracts.yml`.
- `nav2_sim_clock.yml` -> `nav2_clock_overlay.yml`.
- `full_mission_self_hosted.yml` -> `full_mission_acceptance.yml`.
- PR gate, server boot, live lab smoke, ROS build and Gazebo smoke keep
  their existing file names.

## Maintenance rules

When adding a lab, update its test-only registry, domain matrix, applicable
shared tests and browser/boot inventory. Keep legitimate capability
exceptions explicit. Use the permanent standards rather than old
migration notes to define new checks. Do not treat current partial
frontend adoption as a newly blocking failure until the owner approves
the frontend-only migration.

For changes to trigger paths, runner, job identity or test ownership,
update this guide in the same PR. Preserve action pins, read-only
permissions and checkout credential handling. A green check proves only
the specific validation level that ran.
