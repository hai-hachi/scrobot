# Branch consolidation — 12 December 2026

This is a history-preserving merge of:
- `main` at `c317de939d17` (production baseline);
- `feat/nav2-integration-lab-outline` at `1febbd2cd320` (Planner, Tracker, Integration and developer labs, including cleanup PR #10);
- `real-comparison` at `449a38998cb1` (one additional set of manually saved tuning presets).

The branch histories are all retained as merge parents. No source branch was force-pushed or deleted.

## File-level resolution

- All 20 paths changed only on `main` since the common ancestor were retained, including the wheel-speed limiter source, ROS package installation, its tests, and the older odometry diagnostics. Old odometry entrypoints are kept for compatibility but not substituted for the newer `server.py` lab.
- 12 paths were edited independently by `main` and the lab branch. The active lab branch version was selected as the newer calibration/runtime implementation, except that the production wheel-speed limiter was deliberately reintroduced into `control_stack.launch.py`, `command_pipeline.yaml` and the associated controller documentation. The smoother's more conservative 0.50 m/s and 2.30 rad/s caps are unchanged.
- The active Nav2 planner, Tracker and Integration YAML snapshots from the Integration branch were retained. `real-comparison` has different saved Planner/Tracker/scene experiments: their original versions remain available in that branch's merge-parent history; they are not mixed with the active tuning or blindly copied into production.
- `main`'s historical NavFn planner configuration and old fixed-rate Gazebo sensor definition were superseded by newer lab-branch configurations; they remain recoverable in Git history.

## Verification

Run offline GitHub Actions checks and the wheel-limit regression test. The ROS 2 Jazzy / Gazebo Harmonic workstation must still validate producer topics, controller launch, proper output routing with and without the sim-only motor surrogate, planner/tracker/integration batch outcomes, camera/IMU rates, and 0.25 RTF synchronization before declaring the entire system production-validated.
