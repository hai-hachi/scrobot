# Lab HTML structure audit

## Scope

This audit covers the current dashboards for Lighting, Camera / AprilTags,
Mobility, Odometry, YOLO, Mesh, Nav2 Planner, Nav2 Tracker, Nav2 Integration,
Mission Lab, Performance Lab and Lab Hub. It includes authored HTML, the
shared layout adapter, shared semantic-component hooks, component CSS, and
the tests that protect these contracts.

Canonical dashboard sources are under each lab's `web/` directory (Odometry
uses `web/dashboard.html`). Root-level lab `index.html` files and the old
Odometry `web/index.html` remain compatibility entry points. Do not delete
them based only on visual or textual similarity; verify server paths, launch
commands, workflows and tests first.

## Canonical application shell

The authored source structure for experiment labs is:

```html
<body class="sc-lab">
  <header class="sc-masthead">...</header>
  <div class="sc-shell">
    <aside class="sidebar">...</aside>
    <main class="sc-content">
      <section class="sc-hero">...</section>
      <!-- infrastructure status, telemetry, tabs, views and diagnostics -->
    </main>
  </div>
  <footer class="sc-actionbar">...</footer>
</body>
```

The sidebar is optional where the page does not need lab navigation. The
experiment action bar is optional for pages that do not own persistent
experiment actions.

The Lab Hub uses the same outer shell and single main-content landmark, but
its session-management footer is `footer.sc-hub-toolbar`, not
`.sc-actionbar`. The Hub must not inherit the experiment status slot or
experiment action grouping.

The canonical invariants are:

1. One direct-child masthead (or a documented legacy masthead adapter input).
2. Exactly one `.sc-shell` workspace frame.
3. Exactly one `main.sc-content` inside that frame.
4. The sidebar and main are siblings; the footer is a direct child of body.
5. Do not keep a `.content`, `.shell` or `.wrap` alias on the main element.
6. Do not add a nested content wrapper whose only purpose is to constrain or
   pad the same workspace.

The six standalone dashboards now author the shell frame and
`main.sc-content`. Nav2 Planner, Tracker and Integration, Mission, and Hub
also author the shared shell/main contract. Performance keeps its existing
header/nav source controls outside the shell; the compatibility adapter moves
the live controls into the shared masthead and navigation without cloning
them or changing their IDs.

## Recurring component contracts

| Component | Semantic role | Structure / ownership |
|---|---|---|
| Card | `data-sc-component="card"` | One panel root; its parent owns layout and gutters; card owns padding, surface and border. |
| Card header | `data-sc-card-header` | One title row; one divider below it. |
| Subsection header | `data-sc-subheader` | Divider immediately above, except where the card-header divider already serves that boundary. |
| Telemetry grid | `data-sc-component="telemetry"` | One equal-track grid; no duplicated values or independent polling. |
| Metric tile | `data-sc-component="measurement"` | Label, tabular value and optional detail. |
| Section navigation | `data-sc-component="section-tabs"` | Native tablist with real buttons/links and connected panes. |
| Parameter field | `data-sc-component="field"` | Existing input IDs and labels remain intact; shared styling is semantic. |
| Data table | `data-sc-component="table"` | Responsive overflow belongs to the table wrapper, not the whole workspace. |
| Notification | `data-sc-component="notice"` | One shared, auto-growing notice slot; local validation remains near its control. |
| Diagnostics | `details.sc-diagnostics` | Native disclosure; original log sources remain connected to their update handlers. |
| Experiment status | `.sc-experiment-status` | Reserved status slot in the direct-child experiment action bar. |

The Positioner uses the Nav2 component boundary:
`.sc-positioner`, `.sc-positioner-grid`, `.sc-court-viewport`,
`.sc-positioner-controls` and `.sc-pose-fields`. Geometry and transforms
remain owned by the shared court module; labs supply configuration, overlays
and backend callbacks.

## Redundant markup and removal rules

- Remove empty layout wrappers only after proving they have no IDs, data
  attributes, accessibility roles, listeners, or CSS/JavaScript/test
  selectors.
- Do not remove a control or result element merely because the shared layout
  adapter moves it. The adapter moves original nodes to preserve native
  handlers and backend bindings.
- Preserve backend-bound IDs. Renaming an ID requires a repository-wide
  reference migration across HTML, JavaScript, CSS, Python, tests and workflows.
- Keep domain wrappers for camera streams, plots, court viewports, controller
  forms, experiment matrices and result tables. Similar appearance does not
  make domain structure redundant.
- Keep contextual errors beside their controls, infrastructure status in its
  persistent region, experiment progress in the action bar, and historical
  logs inside Diagnostics.
- Do not collapse Hub session controls into experiment action-bar semantics.
- Keep compatibility entry points and symlinks until their callers are
  verified. A file that looks duplicated may be a supported server or test
  path.

## Changes implemented on PR #41

- Removed the legacy `.content` class from the main landmark in the shared
  standalone shell adapter and the authored standalone dashboards.
- Changed the shared hero and RTF selectors to use `main.sc-content`.
- Migrated Planner and Performance CSS selectors away from the legacy
  `.content` alias.
- Moved Nav2 Planner/Tracker/Integration to an authored direct-child masthead
  and removed the duplicated sidebar brand header.
- Removed the `.content` alias from Mission and moved Performance's legacy
  masthead source outside the shell for normalization.
- Updated the browser shell, wide-layout, Tracker CSS and static UI contracts.
- Updated this audit and the permanent frontend migration guidance.

The adapter remains only as a compatibility bridge for legacy entry points
and runtime insertion of existing controls. New pages should author the
canonical structure directly.

## Validation

For every migration, run:

- `python3 tools/labs/shared/sync_lab_theme.py --check`
- `python3 -m unittest tools.labs.tests.test_lab_structure tools.labs.tests.test_action_bar tools.labs.tests.test_runtime_lifecycle tools.labs.tests.test_odometry_results_contract tools.labs.tests.test_lab_wide_layout`
- `python3 -m unittest tools.labs.shared.tests.test_shell_contract`
- `python3 tools/labs/shared/tests/browser_shell_contract.py`
- `python3 tools/labs/shared/tests/browser_wide_layout.py`
- `python3 tools/labs/shared/tests/browser_components.py`
- Nav2 Planner / Tracker / Integration and Mission UI tests.
- Standalone launch and manual browser inspection at FHD and QHD, confirming
  action-bar clearance, tab behavior, telemetry, status routing and original
  experiment controls.

HTML-only refactoring must not start ROS 2, Gazebo, RViz, write production
configuration, or change simulation behavior.
