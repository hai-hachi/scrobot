# Laboratory architecture

Current layout and compatibility requirements:

# Lab directory layout (R6)

Canonical HTTP transport is in backend/http_api.py; existing root HTTP paths are relative symlinks for source inspection and compatibility. Standalone dashboards live in web/index.html, except Odometry's current dashboard is web/dashboard.html to preserve its alternate legacy web/index.html. Root index.html paths are relative symlinks, not duplicate snapshots. The shared theme generator and Hub previews use canonical paths. Existing server entrypoints, API routes, result directories and production ROS packages remain unchanged.

Keep domain-specific modules in their current locations until their import and direct CLI contracts are audited. Legacy removal belongs to R7. Inline dashboard CSS and JS remain self-contained; splitting them is a separate frontend change, not required for directory relocation.


# R7 legacy cleanup inventory

Scope: tools only; Full Run and production ROS packages excluded.

| Path | Disposition |
| --- | --- |
| tools/labs/nav2_lab/web_server.py | Retain compatibility launcher; delegates to planning.web_server |
| tools/labs/nav2_lab/server.py | Retain Hub entrypoint |
| tools/labs/nav2_lab/core.py and runner.py | Legacy experiment implementation; retain until imports, tests and direct CLI usage are verified |
| tools/labs/nav2_lab/web and launch | Retain until asset and launch references are audited |
| tools/labs/odometry_lab/web_server.py and web | Alternate implementation; retain until feature parity and callers are verified |
| Shared configuration and log helpers | Use canonical modules under tools/labs/shared/ |
| tools/labs/mesh_lab/http_api.py | Retain compatibility import for backend package |

R4–R6 regression suites passed according to workstation validation. R5 auxiliary writers and live simulation checks remain outstanding. Do not delete compatibility modules or generated frontend snapshots while callers still depend on them. Before deletion, audit repository references, direct launch commands, tests and runtime behavior. Preserve historical results and saved configurations. No destructive cleanup has been approved by this inventory alone.

## R7 findings

- Nav2 root core.py remains directly exercised by tests/test_core.py and imported by the legacy runner. Retain both and their supporting assets until retirement is explicitly verified.
- Odometry alternate web_server.py remains exercised by tests/test_web.py, including HTTP and motion preflight. Retain its web assets and entrypoint.
- R6 compatibility links remain intentional; canonical web paths are used by the theme generator and Hub previews.
- Mesh recorder tests now opt out of native Gazebo statistics subscription because their sample function is mocked. Production and attach mode retain subscriptions. This avoids unrelated native dependency warnings without filtering them. Actual upstream compatibility remains dependent on the installed Gazebo/Protobuf versions.
- Mesh RViz config lookup corrected after runtime relocation.

No legacy feature or historical result has been deleted. Before merge, run full regressions and live smoke tests for each lab, including attach, restart, publication and experiment completion.


## Historical audit (reference)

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
