# Laboratory architecture

Current layout and compatibility requirements:

# Lab directory layout (R6)

Canonical HTTP transport is in backend/http_api.py; existing root HTTP paths are relative symlinks for source inspection and compatibility. Standalone dashboards live in web/index.html, except Odometry's current dashboard is web/dashboard.html to preserve its alternate legacy web/index.html. Root index.html paths are relative symlinks, not duplicate snapshots. The shared theme generator and browser tests use canonical paths. Existing server entrypoints, API routes, result directories and production ROS packages remain unchanged.

Keep domain-specific modules in their current locations until their import and direct CLI contracts are audited. Legacy removal belongs to R7. Inline dashboard CSS and JS remain self-contained; splitting them is a separate frontend change, not required for directory relocation.

## Frontend shell normalization (R8)

The canonical frontend contract is maintained in
[docs/FRONTEND.md](FRONTEND.md). All active lab dashboards use one shared outer structure:

```html
<body class="sc-lab">
  <header class="sc-masthead">...</header>
  <div class="sc-shell">
    <aside class="sc-sidebar">...</aside><!-- optional -->
    <main class="sc-content">
      <section class="sc-hero">...</section>
      <div id="lab-workspace">...</div>
    </main>
  </div>
  <footer class="sc-actionbar">...</footer><!-- optional -->
</body>
```

The rules are structural, not visual aliases:

- Exactly one `.sc-shell` owns the optional sidebar and exactly one
  `main.sc-content`; the sidebar and main are siblings.
- `main.sc-content` is the only page-content container. Generic nested
  `div.content`, `div.sc-content`, a second `main`, or `main.shell`
  are not allowed in canonical markup.

- The masthead and any experiment-owned action bar are direct children of
  `body`.

### Current compatibility state

All eleven active dashboard pages author one canonical shell and main workspace.
Standalone layout adapters and native asset routes remain supported.

### R8 migration requirements

1. Preserve the canonical shell on all active dashboards.
2. Remove the legacy `.content` class from `main` only after all shared and
   lab-owned CSS/JS selectors have moved to `.sc-content` or semantic roles.
3. Remove generic `.content`, `.shell` and `.wrap` layout selectors after
   callers are migrated; keep domain classes only where they describe a real
   component rather than a page wrapper.
4. Preserve all existing element IDs, form values, event listeners, tab
   ownership, API routes, experiment actions and backend
   semantics. Move original nodes; never clone controls to satisfy the shell.
5. Update generated snapshots and native asset routes together with their
   canonical sources. Add DOM-contract tests for one `.sc-shell`, one
   `main.sc-content`, optional sibling sidebar, no nested generic content
   wrapper.
6. Run the full browser-layout regression at FHD and QHD, plus the complete
   existing offline and integration suites. Do not claim the migration complete
   from source-level checks alone.

R8 is a frontend-only migration. It must not change ROS nodes, Gazebo worlds,
lab API contracts, experiment logic, production YAML or saved result formats.

## Runtime and session lifecycle

A lab workspace and its simulation are separate resources:

1. Each standalone entrypoint starts its **web backend**. Opening a workspace must not launch ROS 2, Gazebo, RViz,
   controllers, sensors or an experiment.
2. The lab's **Start Sim** action explicitly starts its owned ROS 2/Gazebo
   process group. The action bar exposes Stop Sim and, where supported,
   Restart Sim. A simulation is not considered ready merely because its
   launch process exists; the lab checks its required nodes, topics, TF,
   sensors and action servers.
3. **Gazebo** and **RViz** are independent optional viewer controls. Opening
   or closing a viewer must not start, stop or restart the simulation.
4. Each runtime owns and terminates only its own process groups. Lab-specific
   ROS domains and Gazebo partitions isolate concurrent sessions; a lab must
   not terminate another lab's runtime or attach to an unrelated process
   merely because it uses a known port.
5. **Run** and **Run Batch** operate inside an already configured session.
   Canceling an experiment is not the same as stopping the simulation.
   Session, Experiment, Configuration, Viewers and Other controls remain
   separate action groups.

Lab Hub is retired. Each lab is opened directly, or through the optional
`open_all_standalone.py` UI-review launcher using `tools/labs/catalog.py`.
The launcher does not provide Hub session exclusivity or a results index.


The action-bar control inventory and compact visible labels are maintained in
[ACTION_BAR.md](ACTION_BAR.md). The frontend geometry and shared component
contract are maintained in [FRONTEND.md](FRONTEND.md).


# R7 legacy cleanup inventory

Scope: tools only; Full Run and production ROS packages excluded.

| Path | Disposition |
| --- | --- |
| tools/labs/nav2_lab/web_server.py | Retain compatibility launcher; delegates to planning.web_server |
| tools/labs/nav2_lab/server.py | Retain standalone entrypoint |
| tools/labs/nav2_lab/core.py and runner.py | Legacy experiment implementation; retain until imports, tests and direct CLI usage are verified |
| tools/labs/nav2_lab/web and launch | Retain until asset and launch references are audited |
| tools/labs/odometry_lab/web_server.py and web | Alternate implementation; retain until feature parity and callers are verified |
| Shared configuration and log helpers | Use canonical modules under tools/labs/shared/ |
| tools/labs/mesh_lab/http_api.py | Retain compatibility import for backend package |

R4–R6 regression suites passed according to workstation validation. R5 auxiliary writers and live simulation checks remain outstanding. Do not delete compatibility modules or generated frontend snapshots while callers still depend on them. Before deletion, audit repository references, direct launch commands, tests and runtime behavior. Preserve historical results and saved configurations. No destructive cleanup has been approved by this inventory alone.

## R7 findings

- Nav2 root core.py remains directly exercised by tests/test_core.py and imported by the legacy runner. Retain both and their supporting assets until retirement is explicitly verified.
- Odometry alternate web_server.py remains exercised by tests/test_web.py, including HTTP and motion preflight. Retain its web assets and entrypoint.
- R6 compatibility links remain intentional; canonical web paths are used by the theme generator and browser tests.
- Mesh recorder tests now opt out of native Gazebo statistics subscription because their sample function is mocked. Production and attach mode retain subscriptions. This avoids unrelated native dependency warnings without filtering them. Actual upstream compatibility remains dependent on the installed Gazebo/Protobuf versions.
- Mesh RViz config lookup corrected after runtime relocation.

No historical result or calibration has been deleted. Lab Hub is retired. Before merge, run full regressions and live smoke tests for each lab, including attach, restart, publication and experiment completion.


## Historical audit (reference)

This archived baseline predates the retirement of Lab Hub; Hub-specific findings below are historical, not active requirements.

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
R8: normalize all lab frontends to one `.sc-shell` and one `main.sc-content`.

Preserve ports, launch commands, controller equations, YAML, experiment behavior,
and production publication boundaries. No Full Run changes.

## Validation

Initial source audit only; complete import graph and legacy reachability remain
unverified. Run shared unit tests and Lighting tests, then validate start,
stop, restart, viewer independence and owned-process cleanup locally in ROS/Gazebo.
Do not merge until validated.
