# Laboratory architecture audit

Baseline: main @ f402e4a78aff5edf3f89c6647c894e234e443361. Scope: tools/ (289 tracked files).
Full Run branch and production ROS packages excluded.

## Findings

- Hub catalog defines eight independent servers and Nav2's three pages. Hub runtime owns exclusive sessions, port checks and signal escalation. Preserve it.
- Shared YAML registry already provides atomic saves and legacy reads. Preserve Lighting's legacy schema, explicit publication, saved presets, and Nav2 speed aliases.
- Shared UI assets are distributed through generated HTML snapshots and HTTP routes. Consolidate distribution before retiring sync_lab_theme.py.
- Server files mix HTTP, runtime and experiment logic: Lighting 1201 lines, Camera 967, Performance 855, YOLO 669, Mesh 485, Mobility 467, Odometry 426. Nav2 delegates to planning/web_server.py.
- Repeated process-group termination appears across standalone servers and Nav2. Camera and YOLO also have local GUI management.
- Performance and Tracker import Planner ProcessSampler; generic monitoring belongs in shared. YOLO imports Camera mode definitions. Integration's Planner/Tracker dependencies are domain-specific and should remain.
- Hub runs.py indexes both repository evaluation_results and ~/scrobot_ws/evaluation_results. Preserve historical results and lab-specific metrics.
- Investigate legacy Nav2 root core/runner/web files and Odometry alternate entrypoints before deletion. Keep public compatibility wrappers.

## Migration plan

R1: extract owned process termination, migrate Lighting first; Mesh next after validation.
R2: shared monitoring. R3: shared frontend assets and plotting.
R4: separate HTTP/runtime/experiment logic. R5: common run metadata.
R6: directory migration with compatibility launchers. R7: verified legacy cleanup.

Preserve ports, launch commands, controller equations, YAML, experiment behavior,
and production publication boundaries. No Full Run changes.

## Validation

Initial source audit only; complete import graph and legacy reachability remain
unverified. Run shared unit tests and Lighting tests, then validate start,
stop, restart, viewer independence and owned-process cleanup locally in ROS/Gazebo.
Do not merge until validated.
