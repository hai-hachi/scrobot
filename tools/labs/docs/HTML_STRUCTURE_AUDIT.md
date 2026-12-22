# Lab HTML structure audit

Audit scope: all lab HTML entry points returned by the repository's HTML search, plus the shared shell/component implementation and the existing UI consistency tests.

## Executive result

The suite has a shared runtime shell adapter, but its source HTML is not yet structurally canonical. `tools/labs/shared/lab_layout.js` creates a common masthead, action bar, section navigation, and diagnostics presentation, then reparents existing lab nodes. This is a useful compatibility layer, but it means the browser's final DOM can look more consistent than the authored HTML.

Do not remove legacy wrappers or rename IDs as a first-pass cleanup. Existing source IDs are used by lab scripts and tests, and several legacy entry points are explicitly read by server code and regression tests. Structural cleanup must preserve those contracts.

## Audited surfaces

| Area | HTML entry point(s) |
| --- | --- |
| Lab Hub | `tools/labs/lab_hub/web/index.html` |
| NAV2 overview | `tools/labs/nav2_lab/web/index.html` |
| NAV2 Planner | `tools/labs/nav2_lab/planning/web/index.html` |
| NAV2 Tracker | `tools/labs/nav2_lab/tracking/web/index.html` |
| NAV2 Integration | `tools/labs/nav2_lab/integration/web/index.html` |
| Lighting | `tools/labs/lighting_lab/index.html`, `web/index.html` |
| Camera / AprilTags | `tools/labs/camera_lab/index.html`, `web/index.html` |
| Mobility | `tools/labs/mobility_lab/index.html`, `web/index.html` |
| Odometry | `tools/labs/odometry_lab/index.html`, `web/index.html`, `web/dashboard.html` |
| YOLO | `tools/labs/yolo_lab/index.html`, `web/index.html` |
| Mesh | `tools/labs/mesh_lab/index.html`, `web/index.html` |
| Performance | `tools/labs/performance_lab/web/index.html` |

The architecture inventory identifies root-level `index.html` files as relative symlinks to canonical `web/` sources (with Odometry's alternate `web/dashboard.html` retained). The existing `tools/labs/tests/test_lab_ui_consistency.py` reads several of those root paths, and a workflow also inspects the root Camera path. Treat these aliases as compatibility/test entry points; do not delete them just because the targets look duplicated.

## Findings

### 1. Shell and page landmarks — high priority

- NAV2 Planner, Tracker and Integration share a recognizable `.shell > .sidebar + main > .content` source pattern.
- Other labs use different shell structures: standalone `main`, `main.shell.layout`, `main.wrap.layout`, a header outside the main region, or a content wrapper nested inside main.
- The shared layout adapter normalizes much of this at runtime by adding the `sc-lab` shell classes and moving existing nodes.
- Lab Hub is a distinct application: it has its own launcher/workspace shell and should not be forced into the experiment-lab shell.

**Disposition:** standardize the authored shell over time, but do not remove source wrappers until each lab's server entry point, CSS selectors, scripts and tests are migrated together.

### 2. Cards and panel headers — high priority

The suite mixes `.panel`, `.card`, `article.panel`, `.paneltitle`, `.panel-head`, `.panel-heading`, `.cardhead`, and `.between` as header/layout conventions. Some classes are domain-specific and should remain; the generic card contract should not be.

**Target:** one card root, one optional header, one body, and one optional footer. Use `data-sc-component="card"`, `data-sc-card-header`, and `data-sc-subheader` as semantic hooks. Keep lab-specific classes for domain layout only.

### 3. Section navigation and panes — high priority

The suite uses `.section-tabs`, `.tabs`, `.page-tabs`, `.nav`, and different pane attributes/classes. NAV2's shared adapter can add roles and link tabs to panes, while some pages already provide native tabs and others are adapted.

**Target:** `nav[role=tablist]` containing real buttons, each with `aria-controls`; each pane has `role=tabpanel`, `aria-labelledby`, and the native `hidden` attribute when inactive. Do not keep two competing tab systems for the same view.

### 4. Telemetry and metric tiles — high priority

Equivalent values are represented as `.metric`, `.metrics`, `.stat`, `.stats`, `.tile`, `.metric-grid`, and `.metric-grid` variants. Some are domain-specific plots or scorecards rather than telemetry and must not be renamed blindly.

**Target telemetry contract:** one telemetry grid with repeated metric tiles; each tile has a label, value and optional supporting detail. Use `data-sc-component="measurement"` for the shared semantic role. Preserve the lab's metric IDs and units.

### 5. Notices, infrastructure status and experiment status — high priority

A number of labs expose a `#notice` element, but other errors are local to a control or experiment panel. The shared component script distinguishes infrastructure state from experiment feedback, but not all source pages express that distinction in a consistent authored structure.

**Target:** infrastructure status is persistent and independent of the action bar; experiment status belongs in the action bar; local field validation stays beside the field; detailed chronological output stays in diagnostics. Do not merge these into one generic message box.

### 6. Positioner and court — high priority

NAV2 has the strongest explicit Positioner contract (`.sc-positioner`, `.sc-positioner-grid`, `.sc-court-viewport`, `.sc-positioner-controls`, `.sc-pose-fields`). Other implementations use lab-specific wrappers and only partially expose the shared hooks.

**Target:** preserve the NAV2 Positioner component boundary and let each lab supply its own controls, overlays and callbacks. Court geometry and transforms must remain owned by the shared court module. Do not duplicate the court DOM or geometry to make the layouts look alike.

### 7. Diagnostics and disclosure — medium priority

Native `details/summary` is already used widely, but log panels are nested differently and some labs have separate diagnostics tables, runtime logs and error panels. The shared log inspector intentionally mirrors original log elements rather than replacing their source nodes.

**Disposition:** keep native disclosure and existing log source nodes. Standardize the outer diagnostics container and toolbar, but do not delete nested log nodes that may be updated by backend polling.

### 8. Inline styles and one-off wrappers — medium priority

Several pages still contain inline layout declarations and one-off wrappers. Examples include flex rows, overflow wrappers, and grid-template declarations. Some are legitimate dynamic or visualization-specific constraints.

**Disposition:** move stable presentation rules into lab CSS or shared component CSS when verified. Do not mechanically strip inline styles; first confirm that JavaScript does not set or depend on them.

### 9. Duplicate-looking entry points — do not delete yet

Several labs have both a root-level `index.html` and a `web/index.html`. The root paths are consumed by existing tests, and at least one workflow reads a root-level Camera entry point. The Odometry lab also has a separate `dashboard.html`.

**Disposition:** retain until each server's static-root configuration, direct standalone launch, workflow, and test references are checked. If two files are truly byte-identical, replace one with an explicit generated/symlink strategy only after the runtime and packaging model supports it.

## Canonical authored structure

New or fully migrated labs should author this structure directly. The legacy layout adapter is a migration bridge, not a required layer for new HTML.

```html
<body class="sc-lab sc-{lab}">
  <header class="sc-masthead">
    <!-- brand, lab identity, infrastructure badge -->
  </header>

  <main class="sc-content">
    <section class="sc-workspace" aria-label="{Lab} workspace">
      <header class="sc-hero">
        <!-- lab title and description control -->
      </header>

      <section class="sc-infrastructure-status"
               data-sc-component="infrastructure-status"
               aria-live="polite"></section>

      <section class="sc-telemetry"
               data-sc-component="telemetry"
               aria-label="Live telemetry"></section>

      <nav class="sc-section-tabs" role="tablist"
           aria-label="{Lab} sections"></nav>

      <section class="sc-view" role="tabpanel"></section>
      <!-- additional panes -->
      <details class="sc-diagnostics">
        <summary>Diagnostics</summary>
      </details>
    </section>
  </main>

  <footer class="sc-actionbar" aria-label="{Lab} actions">
    <div class="sc-experiment-status" role="status"
         aria-live="polite"></div>
    <div class="sc-action-groups"></div>
  </footer>
</body>
```

Use semantic landmarks and native controls. Do not add empty placeholder wrappers; omit optional regions when they have no content. A repeated component should have one root and one clear owner for spacing, border, and state styling.

## Safe cleanup rules

1. Preserve all existing IDs until a repository-wide reference check confirms that an ID is unused by HTML, CSS, JavaScript, tests, server code, and generated assets.
2. Remove an empty wrapper only when it has no IDs, event listeners, data attributes, accessibility role, or CSS/JS selector contract.
3. Remove a class only after checking all stylesheets, inline styles, scripts, tests, and generated CSS snapshots.
4. Do not remove an element merely because its content is moved by `lab_layout.js`; moving the original node preserves its handlers and identity.
5. Keep domain-specific wrappers for plots, tables, camera streams, court viewports, controller forms, and experiment matrices.
6. Keep the Hub shell separate from experiment-lab shells.
7. Make each migration incremental: source HTML, CSS, JS selectors, test fixtures, and standalone launch behavior must change together.

## Validation required for each migration

- Duplicate ID check for every HTML entry point.
- Static HTML parse and landmark/tab accessibility checks.
- Repository-wide ID/class reference scan before deletion.
- Existing lab UI consistency, shared component, shell contract, and visual style tests.
- `sync_lab_theme.py --check`.
- Browser layout check at the supported desktop widths, including FHD and QHD.
- Manual standalone launch for each affected lab and each NAV2 view.
- Confirm original controls, backend handlers, telemetry, diagnostics, and action-bar behavior remain functional.

## Audit conclusion

The main problem is not a lack of shared styling. The repository already has shared tokens, component CSS/JS, a shell adapter, and design documentation. The remaining inconsistency is the gap between the legacy source DOM and the normalized runtime DOM.

The safest path is to migrate one recurring structure at a time, starting with shell landmarks, cards, tabs, telemetry and status regions. Remove only verified dead markup during each migration. A blanket HTML cleanup would risk deleting live integration points and would undermine the existing standalone test coverage.
