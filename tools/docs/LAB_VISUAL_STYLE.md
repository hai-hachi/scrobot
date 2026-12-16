# SCROBOT lab layout and component system

The seven non-Nav2 labs use the current Nav2 Planner/Tracker components as their
reference, not just a common color palette. Nav2 itself is left unchanged.

## Canonical sources

- `lab_theme.css`: Nav2-derived surfaces, borders, typography, spacing, tabs,
  cards, fields, telemetry, tables, fixed action bar and responsive layouts.
- `lab_layout.js`: moves each lab's existing controls into the common shell.
  It never clones controls, calls a ROS/API endpoint, or replaces application
  handlers. Existing IDs, input values, plots and saved configuration remain
  owned by the original lab.
- `sync_lab_theme.py`: embeds both canonical sources into the six standalone
  HTML pages and Performance Lab's HTML/CSS. No shared HTTP asset route or
  additional runtime dependency is required.

Nav2 reference tokens are navy `#0b121b`, panel `#15202b`, border `#344457`,
text `#edf5fa`, muted text `#a6b6c4`, and action accent `#42d0c2`. Cards use a
6 px radius and 12 px spacing/padding. Controls, selected tabs, card headings,
telemetry numerals and bottom actions follow the same visual hierarchy.
Original canvas/SVG plot series and units are not recolored or recalculated.

## Layout by lab

| Lab | Views and placement |
| --- | --- |
| Lighting | Scene: three camera feeds, then pose and shuttle controls. Lighting: light array beside materials. Rendering: performance and presets. |
| Mobility | Experiment: motion controls and trajectory beside wheel response plots. Calibration: motor and contact parameters. Results: validation beside reference data. |
| Odometry | Experiment: motion controls beside trajectory. Sensors: rates beside stream health. Analysis: heading and accuracy. |
| Camera / AprilTags | Retains native tabs. Compact settings column beside telemetry or live preview; tag geometry and robot pose are separate cards, sweeps below. |
| YOLO | Retains Camera, Scene, Dataset, Training and Comparison. Scene controls sit beside the camera preview; dataset/training/comparison cards use aligned grids. |
| Mesh | Retains Geometry, Lighting and Benchmark. Paired instrument cards and contained geometry tables. |
| Performance | Retains native tabs. Overview setup beside the RTF plot and calibration provenance; telemetry and diagnostic cards share the same grid rhythm. |

Common ordering is masthead, speed cap when present, title/feedback, live
telemetry, section tabs, work area and collapsible runtime logs. Global actions
stay in a fixed bottom bar; native-tab actions are shown only in the relevant
view. Footer height is measured so it cannot cover the last content row.
On smaller screens, columns stack and action buttons scroll within the bar,
not the entire page. Arrow keys, Home and End navigate the section tabs.

## Updating and checking

Edit the canonical files, not their generated copies, then run:

```bash
python3 tools/shared/sync_lab_theme.py --write
python3 tools/shared/sync_lab_theme.py --check
node --check tools/shared/lab_layout.js
python3 -m unittest tools.test_lab_visual_style tools.test_lab_ui_consistency -v
```

Optional development-only browser regression:

```bash
python3 -m pip install playwright
python3 -m playwright install chromium
python3 tools/shared/browser_layout_check.py --screenshots /tmp/scrobot-layout
```

The check uses original application scripts with offline, intercepted reads.
It checks all 23 views at 1440, 1024, 768 and 390 px widths: original control
identity, handlers, values, tab state/keyboard navigation, card containment,
overlap, page overflow, footer clearance and absence of write requests.
Screenshots are stopped/empty UI fixtures, not evidence of a successful
Gazebo experiment. Live ROS/Gazebo and populated-results validation still
belongs on the workstation.

## Unified interaction components (December 2026)

The SCROBOT interface contract is implemented by `lab_components.js` and
`lab_components.css`. These are the canonical sources for all lab dashboards;
standalone HTML embeds them using `sync_lab_theme.py`, while Nav2 and the Hub
serve the shared assets from read-only static routes.

- **Description:** the one checkbox at the right of the lab heading controls
  optional text (`data-sc-description`). Default off, preference retained per
  browser; required warnings, status indicators and calibration provenance
  remain visible. Tracker's former RPP-only checkbox is coordinated with it.
- **Viewer controls:** one Gazebo and one RViz toggle, using the owning lab's
  existing start/stop URLs and actual backend running state. Opening a viewer
  never implicitly starts Gazebo or RViz simulations. Mesh and Performance
  previously had separate RViz/Gazebo buttons; they now follow Nav2.
- **Diagnostics:** a common expandable inspector with source selection, log
  filtering, pause of *display* (not recording), copy and export. The original
  native log text elements remain the read-only sources. Backend log files are
  untouched, sanitized and still bounded by the existing lab backend.
- **Topics:** tables share typography and spacing. Advanced timing columns
  are collapsed initially on Odometry and Performance and can be shown via
  Advanced; no value is recomputed or renamed. Sim Hz and wall Hz are distinct.
- **Action footer:** Session, Experiment, Configuration and Viewer controls
  are grouped using their current handlers. Tab-specific control groups keep
  their original view ownership and cannot trigger hidden tabs.
- **Plot utilities:** existing canvas plots can expand and export PNG without
  replacing the lab-owned renderer. Plotly retains its original toolbar.

The component layer never calls ROS or HTTP endpoints. Individual lab handlers
and their validated config/save/publish paths remain authoritative. The Lab Hub
still owns only the managed process session: native Run/Cancel operate on a run.

Run the regression checks after any shared component change:

```bash
python3 tools/shared/sync_lab_theme.py --write
python3 tools/shared/sync_lab_theme.py --check
node --check tools/shared/lab_components.js
python3 -m unittest tools.shared.tests.test_components tools.test_lab_visual_style -v
python3 tools/shared/tests/browser_components.py
python3 tools/shared/browser_layout_check.py --screenshots /tmp/scrobot-ui-qa
```

The Mesh Lab benchmark now samples in a background recorder rather than from
HTTP status polling; switching tabs no longer changes the sample count. Its
measurement scope and original result format are unchanged.

## Full-width 2K desktop layout

All lab pages now use a fluid 100% content area rather than the historical
1610px/1800px hard caps. The fixed Sidebar/Hub navigation remains, while the
remaining available width is assigned to instrument panels, plots, previews
and result tables. Nav2 action bars and diagnostics follow their page width.
At viewport widths of 1900px and above, settings columns stay comparatively
narrow and preview/plot columns receive the extra space; compact controls
are not stretched arbitrarily. Tablet and mobile breakpoints are unchanged.
The offline browser regression checks 2560, 1920, 1440, 1024, 768 and 390px.
