# Performance Lab development plan

Status: draft scope. This initial commit records the implementation boundaries and
acceptance criteria; it does not change runtime or frontend behavior.

## Purpose

Performance Lab is the full-stack validation environment for the production
SCROBOT simulation. It measures whether the complete ROS 2 / Gazebo workload
maintains the expected simulated-time cadence, and separately evaluates
real-time headroom and host resource use.

It is not a replacement for the focused Camera, Mobility, Odometry, or Nav2
labs. Its measurements must remain observational: the lab must not silently
rewrite another lab's calibration or production controller/sensor rates.

## Existing capabilities to preserve

- **Overview:** launch profile and run settings, live RTF and topic telemetry,
  and calibration provenance.
- **Clock & Sync:** wall-Hz versus simulated-Hz, source-header timing, clock
  pause/reset evidence, ROS time audit, Nav2 lifecycle and costmap evidence.
- **Profiler:** lab process CPU/RSS, per-thread CPU, host CPU/RAM and optional
  NVIDIA device telemetry.
- **Results:** warm-up and measurement windows, frozen configuration snapshots,
  run history, JSON inspection and safe deletion.
- **Runtime ownership:** the lab starts/stops only the process groups it owns;
  Gazebo GUI and RViz remain optional viewers independent of simulation
  lifecycle.

The detailed measurement definitions and known limitations remain in
[README.md](README.md). This plan does not redefine those metrics.

## Implementation sequence

### 1. Audit the current lab against the shared contracts

Inspect the source HTML, CSS, JavaScript, Python server/runtime, API handlers,
configuration persistence, result format, and existing tests together.
Record mismatches before changing them. Treat the merged standards in
`tools/labs/docs/FRONTEND.md`, `MESSAGE_SYSTEM.md`,
`ACTION_BAR.md`, and `ARCHITECTURE.md` as the source of truth.

### 2. Keep the interface consistent without flattening domain behavior

Use the canonical lab shell, action bar, spacing, controls and message APIs.
Retain the four Performance-specific tabs, graphs, topic tables, profiler
views, diagnostics, and run-history interactions. Do not duplicate shared
shell or message infrastructure in Performance-only code.

Route messages by meaning:

- Infrastructure: backend connection, simulation lifecycle and clock observer
  readiness, keyed by subsystem.
- Experiment: the active benchmark phase/progress and retained terminal
  outcome, with the action bar as the concise summary.
- Notification: one-shot feedback for user actions, including save, start,
  stop, export and delete results.
- Contextual: RTF-cap explanations, calibration provenance, measurement
  caveats and local warnings beside the related controls or results.
- Diagnostics: chronological ROS/Gazebo output and detailed failure evidence
  in expandable log views.

A single failed request must not be rendered redundantly as both a persistent
infrastructure fault and an unrelated one-shot notification. Background
polling failures must preserve the last known benchmark state and report
connectivity through the shared infrastructure/connection channel.

### 3. Preserve measurement semantics and make them legible

Keep wall time, simulated time and RTF distinct in labels, tables, charts and
saved JSON. Clearly identify proxy measurements versus direct measurements.
Do not turn missing or unknown evidence into zero or a pass. Keep synchronized
simulation acceptance separate from real-time acceptance and do not claim
deterministic lockstep from topic-rate checks alone.

### 4. Verify behavior at the right boundary

Add or update focused tests for any changed contracts. Validate the standalone
page and standalone entry point, status/notification routing, benchmark lifecycle,
result persistence, and failure paths. Check desktop layouts at FHD and QHD.
Use offline tests for deterministic contracts and reserve live ROS 2 / Gazebo
runs for claims that require a real simulation.

## Non-goals and safety boundaries

- No changes to production simulation defaults, physics step size, sensor
  frequencies, controller frequencies, or calibration YAML without measured
  evidence and an explicitly scoped change.
- No changes to other labs as collateral cleanup.
- No generic lab base class or shared experiment state.
- No claim that an offline test proves live Gazebo timing, GPU availability,
  CUDA/YOLO readiness, deterministic scheduling, or complete mission success.
- No destructive cleanup of historical benchmark files or user configuration.

## Acceptance criteria

- Performance Lab follows the current shared frontend and five-category
  message contracts while retaining its domain-specific workflow.
- The active benchmark has one authoritative state and one clear progress/
  terminal summary; notifications do not duplicate persistent health state.
- Measurement labels and result records distinguish wall-time, simulated-time,
  RTF, direct measurements and proxies, and unknown evidence.
- Existing launch, stop, viewer, configuration and history behavior remains
  covered by regression tests.
- Documentation states exactly what the lab validates and what still requires
  live runtime evidence.
