# SCROBOT documentation index

This index is the entry point for repository-wide documentation. Use the
nearest owning README for package- or lab-specific instructions; this folder
contains cross-cutting architecture, operations, CI, validation, and history.

## Start here

- [Project overview and quick start](../README.md) — platform, production flow,
  normal simulation, full-mission entrypoints, and physical bringup.
- [Documentation standards](documentation-standards.md) — ownership, status,
  evidence levels, link rules, and review expectations.
- [Developer tools and labs](../tools/README.md) — lab catalog, ports, common
  behavior, configuration ownership, and test entrypoints.

## System architecture and contracts

- [Package architecture](package_architecture.md) — package responsibility,
  data flow, TF ownership, production boundaries, and simulation-only truth.
- [ROS interface specification](interface_specification.md) — frames, topics,
  control interfaces, actions, and hardware interfaces.
- Package-level details belong in each `src/<package>/README.md`.

## Mathematical references

- [LaTeX mathematical notes](latex/README.md) — editable `.tex` sources and
  compiled PDFs for repository-wide equations and estimation models.
- [Extended Kalman Filter (PDF)](latex/EKF.pdf) and
  [LaTeX source](latex/EKF.tex) — SCROBOT's 15-state EKF, sensor fusion,
  covariance matrices, and tuning mathematics.

## Build, deployment, and operations

- [CI workflow guide](ci/README.md) — workflow triggers, checks, validation
  scope, evidence, and limitations.
- [Required PR gate and Actions hardening](ci/required-gate.md) — stable
  merge-check policy and GitHub settings guidance.
- [Self-hosted ROS 2 Jazzy runner](development/self-hosted-ros-runner.md) —
  persistent build cache, runner provisioning, security, and troubleshooting.
- [Jetson Orin deployment](../docker/ORIN.md) — container, RealSense, UART,
  startup checks, and physical bringup order.

## Validation procedures and evidence

- [Full-mission validation baseline](full_mission_validation.md) — the
  historical 50-shuttle result, profile, measurements, and interpretation.
- [Full-mission workstation runbook](real_comparison/full_mission_regression.md)
  — how to reproduce and evaluate a new 50-shuttle run.
- [Lighting calibration workflow](real_comparison/lighting_lab.md) — isolated
  Gazebo calibration and explicit production-publication boundary.
- [Simulation-to-real parameter matrix](real_comparison/parameter_matrix.md)
  — parameters that require paired physical measurements.
- [Package regression index](../src/scrobot_debug/debug_md/README.md) — repeatable
  checks grouped by production package.

## History and migration records

These documents explain earlier decisions; they are not current setup
procedures or a substitute for the present package and lab READMEs.

- [Repository overhaul and branch disposition](repository_overhaul.md).
- [12 December 2026 branch consolidation](branch_consolidation_20261212.md).
- [Simulation-to-real architecture migration](real_comparison/architecture_migration.md).

## Documentation ownership

- Repository-wide or cross-package topics: `docs/`.
- Mathematical and estimation references with LaTeX source and PDF: `docs/latex/`.
- ROS package API, implementation, and launch behavior: `src/<package>/README.md`.
- Repeatable debug/regression commands: `src/scrobot_debug/debug_md/`.
- Developer tool catalog: `tools/README.md`.
- Individual lab procedures: `tools/labs/<lab>/README.md`.
- Shared lab architecture, configuration and frontend standards:
  `tools/labs/docs/`.

For edits, follow [documentation standards](documentation-standards.md).
