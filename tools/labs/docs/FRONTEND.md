# SCROBOT frontend standard

## 1. Scope and philosophy
Eight standalone labs, Nav2 Planner/Tracker/Integration, Mission Lab and Lab Hub. Historical Full Run is excluded; Mission Lab is the standardized replacement for new mission-validation work. Engineering instrument, compact dark navy, no decorative gradients or shadows. Preserve backend semantics and accessibility.

### Rule hierarchy

Apply the frontend standard at three levels, in descending priority:

1. **Global invariants:** the shared masthead, title row, speed-cap component, Infrastructure card, telemetry structure, message treatments and action-bar geometry. These do not vary by lab.
2. **Shared visual standards:** typography, colors, spacing, borders, radii, control geometry, badges, notification treatments and interaction states. These use the same tokens and components everywhere.
3. **Lab-specific layout principles:** workspace card spans, columns, field arrangement, plots, viewers and experiment composition. These may vary to suit each experiment, provided they respect the two levels above.

A lab-specific preference must never override a global invariant or shared visual standard. These rules describe the target contract; they do not imply that every existing lab has already been migrated.

## 2. Vocabulary and naming
Masthead, Brand, Lab Navigation, Section Tabs, Workspace, Action Bar, Card, Card Header, Card Body, Card Footer, Sidebar, Toolbar, Parameter Group, Parameter Field, Slider, Toggle, Checkbox, Radio, Dropdown, Segmented Control, Infrastructure Badge, Infrastructure Status, Experiment Status, Metric Tile, Court Viewport, Pose Selector, Plot Card, Plot Toolbar, Plot Legend, Image Viewport, Model Viewport, Diagnostics Console, Configuration Inspector, Topic Monitor, Experiment Matrix, Batch Browser, Run Inspector, Comparison Table, Scorecard, Timeline, Data Table.
Shared CSS sc- kebab-case; lab-specific classes lab prefix; HTML IDs kebab-case; data-sc-component roles; JS camelCase functions and SC PascalCase modules; filenames and Python functions snake_case; Python classes PascalCase. Do not rename live IDs just for style.

## 3. Design tokens
- Cyan/teal interaction, green success, amber warning, red failure, neutral stopped. Green buttons use white text.
- Tabular numerals and explicit units. Body 13px, secondary 11px, card titles 14px, metric values 20px.
- **Nav2 Planner is the canonical spacing and padding reference for every lab.** Reuse its shared spacing tokens and component rules; do not introduce lab-specific values for generic workspace, card, metric, section, header or action-bar spacing.
- Workspace horizontal inset: 24px desktop / 12px narrow. Workspace top inset below the canonical masthead: 24px desktop / 12px at widths ≤900px. Use `--sc-space-lg` / `--sc-space-md` so static and JavaScript-inserted mastheads produce identical top spacing.
- Shared spacing scale: `--sc-space-xs = 4px`, `--sc-space-sm = 8px`, `--sc-space-md = 12px`, `--sc-space-lg = 24px`. Cards use 12px internal padding and 6px radius; section/card gutters are 12px; controls and dividers use 8px; related text uses 4px. Cards have zero external margin.
- Radius 6px, border 1px, fields 34px, buttons 30px, toolbar buttons 28px, slider track 5px, thumb 14px.

### Level A — global component contract

These components must share the same visual dimensions, typography, states and spacing in every lab. Lab-specific pages may change component composition and content, but must not redefine generic component appearance.

| Component | Canonical contract |
| --- | --- |
| Masthead and brand | 71px desktop minimum height, 24px horizontal inset, 39px monogram, 17px brand, 10px subtitle; shared status-badge cluster aligned at the top-right |
| Lab title row | 25px title, optional description switch aligned to the right, 8px title-row gap |
| Infrastructure badge | One compact badge geometry; stopped (neutral), starting (cyan), ready/running (green), degraded/warning (amber), failed (red) |
| Infrastructure status | One shared full-width card directly below the speed-cap area and before telemetry; identical header, summary, keyed-condition and empty-state structure in every lab; 12px padding, 6px radius, 1px border |
| Speed-cap control | The same 12px-padded card structure wherever a lab exposes an RTF/speed cap; shared slider/value/save-button geometry and 8px internal control gap |
| Telemetry | Equal-track responsive grid; 9px vertical / 12px horizontal tile padding; 11px labels and 20px tabular values |
| Section tabs | Each desktop tab occupies one of twelve equal full-width tracks; labels are left-aligned within their track; 34px minimum height, 8px gap, shared selected/hover/focus states. At ≤900px, use two responsive columns |
| Cards | 12px padding, 6px radius, 1px border, shared panel surface; no default external margin |
| Card headers | 14px bold, 30px minimum row height, 8px bottom padding and divider |
| Subsection headers | 12px semibold, 8px top padding and divider |
| Form controls | 34px fields, 11px labels, shared border, radius, focus, disabled and error states |
| Buttons | 30px minimum height; primary, secondary, outline and danger variants; consistent hover and disabled states |
| Notifications | One shared colored notification popup/notice treatment with common padding, border, radius, accessible severity and semantic success/info/warning/error colors |
| Action bar | Fixed full-width surface; 64px desktop height; 36px two-line status slot, 12px outer padding and 8px gaps. On desktop the status slot and its vertical divider occupy exactly the leftmost 25% of the full action-bar width; grouped actions use the remaining 75%. Keep the slot reserved when empty; truncate long lines rather than changing bar height |
| Tables | 11px text, 7px × 9px cell padding, 1px row dividers; wide data scrolls inside its own wrapper |

The component source of truth is split by responsibility: `lab_theme.css` owns tokens, `lab_components.css` owns common component styling, and `lab_components.js` assigns semantic component roles and presentation behavior. A lab stylesheet may define its domain-specific layout or visualization sizing; it may not redefine the shared component contract.

The `.sc-actionbar` class is reserved for an experiment-owned footer and is the only target for the fixed two-line experiment status slot and measured content clearance. The Lab Hub's session controls use a separate direct-child `footer.sc-hub-toolbar`; it must not be classified, styled or measured as an experiment action bar.

Opening a lab workspace must start only its local web backend. It must not start ROS 2 nodes, `ros2 launch`, `gz sim`, Gazebo GUI, RViz, controllers, sensors or the full production stack. The Lab Hub's **Open Workspace** action starts the backend process only; it must never implicitly start a simulation. Every simulation session starts only after an explicit action inside that lab.

For process-owning labs, use four primary action groups in this order: **Session → Lab Action → Configuration → Viewers**. Add an optional **Utilities** group after Viewers only when the lab needs data-management or secondary actions. Keep the group separators visible and place them in the gaps between groups, never through a button.

| Group | Canonical labels | Meaning |
|---|---|---|
| Session | **Start Sim**, **Stop Sim**, **Restart Sim** | Owns the lab's ROS 2/Gazebo simulation process group. Opening or closing a workspace is not a simulation action. |
| Lab Action (the existing experiment action category) | **Run**, **Run Batch**, **Cancel**, **Cancel Batch**, **Capture**, **Inspect**, **Train**, **Validate**, **Benchmark**, **Respawn** | Holds the lab-specific operation or experiment controls. Use a specific noun where multiple actions can be visible together. A robot respawn is a lab action, not a simulation-process restart. |
| Configuration | **Save YAML**, **Load YAML**, **Publish** | Save persists lab-owned YAML; Load reads saved lab settings into controls; Publish explicitly updates a production artifact. Publish is shown only where an approved publication boundary exists. Save RTF caps and other persisted lab settings also belong here. |
| Viewers | **Gazebo**, **RViz** (optional) | Toggles optional visualization clients only. Opening a viewer must not start or restart the simulation implicitly. Gazebo precedes RViz. |
| Utilities (optional) | **Refresh**, **Export**, **Delete**, **Rename**, **Import**, **Reset Parameters**, **Save Result** | Data-management and secondary actions that do not fit the four primary groups. Place this group after Viewers. |

Keep semantics distinct: changing a configuration is not the same as starting a simulation; publishing is not saving; cancelling an experiment is not stopping the simulation; closing a viewer is not stopping the simulation. When applying a change requires a restart, label that operation explicitly (for example, **Apply Render Budget & Restart Simulation**) and restart only a session that is already running. Reflect ownership and runtime state in each button's enabled/disabled state.

FHD and QHD use the same CSS-pixel component dimensions. The workspace expands fluidly at wider CSS viewport widths; plots, previews and data tables may use the added space, while control heights, card padding, typography and button dimensions remain unchanged. Breakpoints respond to the browser's CSS viewport, not the monitor's advertised physical resolution.

Every common component must have a semantic role (`data-sc-component`) so the same CSS contract works across legacy standalone, native Nav2, Mission and Hub layouts.

## 4. Layout and alignment

- Use a shared 12-column CSS Grid for workspace cards: `grid-template-columns: repeat(12, minmax(0, 1fr))`.
- Use a uniform 12px gutter in both axes (`gap: 12px`) between cards at the same hierarchy level. Nested card grids follow the same gutter rule.
- Parent layouts own external spacing. Cards have zero external margin, 12px internal padding and `min-width: 0`. Avoid accumulated margins, independent percentage widths and compensating offsets.
- Snap card edges to shared column boundaries across rows. Stretch cards within the same row to align top and bottom edges; row heights may vary with content. Preserve aligned outer workspace edges.
- For available content width W and gutter g = 12px, each track is (W - 11g)/12; an n-column card spans n tracks plus n-1 internal gutters. CSS Grid should calculate this automatically.
- Preserve useful proportions: halves = 6+6, thirds = 4+4+4, quarters = 3+3+3+3, sixths = 2 each, Positioner = 9+3, narrow sidebar = 2+10. These are available patterns, not mandatory widths for every card. Sibling layouts share tracks; internal padded card grids may be independent.
- Choose card spans from the information and controls they contain; do not make every card full-width by default. Narrow cards are encouraged when they improve scanability or leave room for related cards beside them.
- Place semantically related cards side by side when that uses the workspace efficiently. Stack cards when the viewport or content requires it; keep sibling edges aligned to the grid.
- Inside compact cards, stack inputs, sliders and dropdowns vertically rather than squeezing them into an unreadable row. Use side-by-side fields only when labels, values and touch targets remain clear.
- At responsive breakpoints adjust spans or stack cards without changing the gutter. Keep internal content top-aligned.
- Left-align labels, right-align numeric values, center mixed controls. Reserve clearance for the actual fixed action bar height.

## 5. Canonical application shell

Every standalone lab, every Nav2 page, Mission Lab and the Lab Hub use the
same outer DOM structure. The contents and optional sidebar/actions may differ;
the content-container structure does not.

```html
<body class="sc-lab">
  <header class="sc-masthead">...</header>
  <div class="sc-shell">
    <aside class="sc-sidebar">...</aside><!-- optional -->
    <main class="sc-content">
      <section class="sc-hero">...</section>
      <div id="lab-workspace">
        <!-- lab-owned tabs, cards, viewers and experiment content -->
      </div>
    </main>
  </div>
  <footer class="sc-actionbar">...</footer><!-- optional when the page owns persistent actions -->
</body>
```

### Structural rules

- `.sc-shell` is the only outer workspace frame. It owns the optional sidebar
  and exactly one `main.sc-content`. The sidebar and main are siblings.
- `main.sc-content` is the one and only page-content container. All lab-owned
  workspace sections, tabs, cards, diagnostics, viewers and result panels live
  inside it.
- The canonical main element uses `sc-content` as its structural class. Do
  not put `shell`, `wrap` or generic `content` classes on `main`.
- Do not create a nested `<div class="content">`, `<div class="sc-content">`,
  second `main`, or another wrapper whose only job is to constrain or pad the
  same workspace. There is no generic inner-content exception for the Hub.
- The masthead and an experiment-owned action bar are direct children of
  `body`, outside `.sc-shell`. The action bar is optional for applications
  such as the Hub that do not own a persistent experiment-action footer.
- The Hub follows the same contract. Its navigation belongs in the optional
  `aside.sc-sidebar`; its persistent top line and dynamic view host belong
  inside `main.sc-content`. Use a named host such as `#hub-view-root`, not a
  generic `.content` wrapper.
- The first content row starts 24px below the masthead on desktop and 12px at
  widths ≤900px. The shared shell owns that spacing; page-specific styles do not
  add compensating top margins.
- Use `.sc-shell` and `main.sc-content` as the structural CSS hooks. Do not
  write new selectors against generic `.shell` or `.content` classes.

### Legacy markup and migration

The standalone source dashboards now author a `.sc-shell`
with exactly one `main.sc-content`; the adapter reuses that shell and keeps
existing controls connected. The legacy `.content` alias has been removed
from main elements. As a backward-compatibility guard, the adapter may still
unwrap an immediate legacy `.content` child, but new source HTML must not
author that wrapper. Shared shell, RTF and layout selectors target
`main.sc-content`.

The Lab Hub now follows the canonical source structure: a direct-child
masthead, one `.sc-shell` with sibling sidebar and `main.sc-content`, a named
`#hub-view-root`, and a separate direct-child `footer.sc-hub-toolbar` for
session management. The Hub has no experiment action bar, so its toolbar must
not use the `.sc-actionbar` class or inherit the experiment status slot.

Nav2 Planner/Tracker/Integration and Mission author a direct-child
masthead, a single `.sc-shell`, and `main.sc-content`. The Hub does likewise
and keeps its separate `.sc-hub-toolbar`. Preserve existing IDs, event
handlers, active-tab behavior, iframe ownership, API routes and backend
semantics. The adapter remains a legacy layout compatibility layer only;
new labs must not add wrapper-specific output.

New pages must author the canonical structure directly. Do not extend the
adapter with another special-case wrapper to accommodate a new lab.

### Shared page order

- Masthead and identity, with applicable status badges aligned in the top-right cluster.
- Lab title and description toggle.
- Shared speed-cap card(s), when applicable.
- The same shared Infrastructure card structure in every lab.
- Shared telemetry card grid, using the same tile anatomy and ordering conventions.
- Section tabs.
- Lab workspace and domain-specific cards.
- Collapsible diagnostics.
- Direct-child action bar when the page owns persistent experiment actions.

The Lab Hub is a launcher and session manager, not a second experiment
dashboard. Its views may have Hub-specific composition, but its outer shell
and single content-container rule are identical to every lab.

- Shared masthead pages use the Nav2 Planner spacing contract for content
  gutters, card padding, metric/grid gaps, section tabs, card headers, panel
  margins and action-bar geometry. Lab CSS may change domain layout and
  content-specific gaps, but not generic shell spacing.
- Description switch affects static explanatory text only. Prefer overlay
  scrollbars without reserved gutter; retain accessible scrolling.
- Use one fixed two-line status slot in every lab action bar: the primary
  state is on line one and the detail/progress message is on line two. On
  desktop, the slot and its vertical divider occupy exactly 25% of the full
  action-bar width, measured from the bar's left outer edge; action groups
  use the remaining 75% and stay right-aligned. Do not calculate the divider
  from the remaining content width, message length or button count. At ≤900px,
  stack the same status slot full-width above the horizontally scrollable
  action row; the desktop 25% partition is replaced by this stacked layout.
  Do not move status text into the masthead, above the bar or below the bar.
- On desktop, keep the bar exactly 64px high and reserve a 36px status slot
  even when no message is present. Empty, one-line and two-line status states
  must not change the bar height or move the action buttons. Truncate long
  lines with an ellipsis instead of growing the bar.
- At widths ≤900px, stack the same 36px status slot above one horizontally
  scrollable 30px action row. The content bottom inset follows the measured
  action-bar height, not a per-lab constant.
- Group action order: Session, Lab Action, Configuration, Viewers, then
  optional Utilities. Within groups: Start Sim, Stop Sim, Restart Sim; Run
  before Cancel; Save YAML, Load YAML, Publish; Gazebo before optional RViz.
  Keep each vertical group divider in the whitespace between groups.

## 6. Status and message convention

The canonical five-category contract, HTML structure, visual treatments,
per-lab routing matrix, approved Lighting reference and migration plan live in
[MESSAGE_SYSTEM.md](MESSAGE_SYSTEM.md). The five categories are **Infrastructure,
Experiment, Notification, Contextual and Diagnostics**. Infrastructure has a
compact masthead badge and a detailed status card; these are two presentations
of one category, not two separate message families.

### Category treatments

- **Infrastructure** (.sc-infrastructure-badge, .sc-infrastructure-panel):
  the persistent status card sits below the title/RTF control. It lists
  backend connection, ROS 2, Gazebo, controllers, sensors, TF and required
  dependencies. The compact masthead badge summarizes the same authoritative
  runtime snapshot. HTTP/API connectivity must not be used as a synonym for
  simulation readiness. Multiple keyed conditions may coexist in the card and
  must be cleared when they resolve.
- **Experiment** (.sc-experiment-status): the two-line slot in the left
  quarter of the action bar on desktop, with its vertical divider fixed at
  25% of the full bar width. It describes
  only the foreground experiment/job: operation and primary state on line one,
  progress/context on line two. A lab may show richer progress in its workspace,
  but the progress panel and action-bar summary must share the same operation
  state. Do not leave “Simulation stopped” here as a permanent state.
- **Notification** (#sc-notice-host, #notice.sc-notice): one shared Nav2-style,
  full-width notice immediately below the title/hero (or Hub top line). It
  grows with its content, preserves line breaks and wraps long commands; it
  has no fixed height, max-height or ellipsis. Use
  `window.SCROBOT.notify(message, severity, options)` for user-triggered
  success, warning and error feedback. Success/info default to 6 seconds,
  warnings to 12 seconds, and errors remain until replaced. Identical repeated
  messages are deduplicated. This is not a progress display and must not be
  updated on every poll.
- **Contextual** (.sc-contextual-message): local status and validation beside
  the relevant control, configuration, prerequisite, viewer or result. Do not
  promote local configuration provenance or a field warning to global
  infrastructure.
- **Diagnostics** (details.sc-diagnostics): expandable logs and technical
  evidence, including ROS output, process logs, stack traces and detailed
  failure records. Diagnostics is the fifth category/container, not another
  transient alert. Keep raw evidence out of Infrastructure and Notifications.

### Ownership rules

- **One message, one owner, one location.** A single failure must not be
  repeated in Infrastructure, Notification and Experiment Status.
- Infrastructure describes the environment and required dependencies;
  Experiment describes the operation running inside that environment. A
  simulation failure belongs in Infrastructure; an experiment aborted by
  that failure also gets a terminal Experiment outcome.
- Routine action confirmations belong in Notifications, not the action bar.
  Live operation progress belongs in Experiment, not Notifications.
- Raw chronological logs and technical evidence belong in Diagnostics;
  historical outcomes belong in Results/run inspectors; numeric values remain
  in Telemetry and plots.
- Optional Gazebo/RViz window open/closed state belongs on its viewer toggle.
  It is not an infrastructure warning while the headless simulation remains
  healthy. A viewer process failure may produce a contextual warning or
  notification when relevant.
- Use explicit semantic markers, not generic element IDs such as message,
  notice, error or status, to decide where an element is rendered.
- Use the runtime/component state vocabulary `ready`, `running`,
  `pending`, `warning`, `failed`, `stopped` and `unknown`. Keep it
  distinct from Notification severity (`info`, `success`, `warning`,
  `error`). Always include readable state text; colour is supplementary.
- Legacy naming: .sc-status-badge → .sc-infrastructure-badge;
  .sc-status-messages → .sc-infrastructure-status;
  .sc-action-status → .sc-experiment-status.

## 7. Component standards
Slider: precise numeric editing where needed. Toggle: boolean feature enablement; checkbox: item selection; radio: exclusive selection; segmented control: mode selection. Parameter fields may be stacked or inline according to available card width. In a narrow card, prefer a vertical field/slider/dropdown stack over compressed horizontal controls. Share focus, hover, disabled and loading states. Preserve native accessibility and event handlers.

- Every card with a header must have a horizontal divider immediately below its main title row, separating the header from the Card Body.
- Every subsection header within a card must have a horizontal divider immediately above it (e.g. Sync with Gazebo GUI orbit camera, Venue floor clearance · per side).
- Use shared border and divider spacing tokens. Do not duplicate dividers where the Card Header divider already separates the first subsection.
- Keep dividers visible when descriptions are hidden. Use the same treatment across all labs.

## 8. Engineering views
Court: one geometry source, equal physical scale, consistent footprint/heading, goal, obstacles, net/posts and AprilTags; lab-specific overlays. External legend. Shared pose selection, pan/zoom/reset where applicable. Plotly preferred for interactive plots; shared dark plot theme, units, consistent signal colors, horizontal legend, independent axis zoom, equal numerical trajectory tick intervals without locking aspect ratio, hover, reset, PNG and fullscreen. Static training images may remain images. Diagnostics: source, search, pause, copy, export. Configuration: source list left, read-only preview right; distinguish resolved JSON from original YAML. Tables and experiment tools share compact styling.
- Production court geometry is authoritative; documented dimensions are reference values. Preserve existing transforms and overlays until migration is verified.

## 9. Recurring components

### Positioner

Use the Positioner for robot pose selection across Lighting, AprilTags, YOLO and Nav2. This is the target design contract; migrate existing implementations without changing backend semantics.

#### Card and layout
- Card header: Robot positioner. Full workspace width by default. Header selectors sit flush with the inner right edge (12px card inset), without oversized wrappers. In Nav2 Integration, Case precedes the court-pick selector.
- Court Viewport: 9/12 grid span; Positioner Controls: 3/12. Top-align internal content.
- Use shared card padding and section gap tokens. Avoid unnecessary nested cards and borders.
- Use side-by-side fields only when the card has enough width for readable labels, values and controls; otherwise stack fields, sliders and dropdowns vertically. Do not widen a card just to force a single-row control layout.

#### Court Viewport
- Orthographic top-down view, origin at court center, +X right and +Y up.
- Use the NAV2 Planner default venue extent of 21 x 12 m, or the active lab's configured venue extent edge to edge.
- Use the exact shared `SCCourtMap` transform (`toPixel` / `toWorld`) and `40 45 680 340` viewBox. Never copy court geometry or coordinate arithmetic into a lab. Preserve the NAV2 mapping at every viewport size.
- Court mat 15.4 x 7.2 m; doubles court 13.4 x 6.1 m; singles width 5.18 m; short service lines 1.98 m from net; doubles long service lines 0.76 m from baseline.
- Draw net, poles and four AprilTag plates at their physical locations and dimensions. Source tag geometry from production court_landmarks.yaml and the model generator, including quiet border, mount radius and orientation. Current reference: 150mm active edge, 200mm full plate width, 3mm thickness, 110mm mount radius, headings -45/+45/-135/+135 degrees.
- Use `tools/labs/shared/court_map.js` and its `drawSurface()` implementation as the sole surface renderer. The SVG uses a `40 45 680 340` viewBox, a 680 × 340 drawing region, a 7-unit floor corner radius, a 2-unit floor outline, and a 2-unit mat outline. Keep text and legends outside the viewport; omit redundant venue-size and placement captions. Border radius 6px.
- Match NAV2's shared layer geometry exactly: floor `#152b36` with `#456477` outline; mat `#203e46` with `#9bb7c7` outline; horizontal markings `#9bb7c7` at 0.65 opacity and 1-unit stroke; vertical markings `#91a6b5` at 0.42 opacity and 1-unit stroke; gold net-post circles `#f2ca36` with 25 mm radius; AprilTag indicator lines `#318fe8` with stroke width derived from 30 mm and the smaller viewport scale.

| Surface or marker | Color |
| --- | --- |
| Venue floor | #152b36 |
| Court mat | #203e46 |
| Horizontal court markings / mat outline | #9bb7c7 |
| Vertical court markings | #91a6b5 |
| Net-post markers | #f2ca36 |
| AprilTag indicator lines | #318fe8 |
| Robot pose marker | #4ae0b0 |

#### Pose marker and interaction
- Use `SCCourtMap.drawPoseMarker()` for every positioner marker. NAV2 defaults are a 4-unit radius, 12-unit heading line, 2.5-unit line stroke, white `#f7f7f7` outline at 1.3 units, and teal `#4ae0b0` fill. Change only the fill color when a lab needs distinct start/goal markers.
- Click to select position; hold and drag to select heading; release to confirm selection.
- Update fields continuously during interaction; editing fields also updates the marker.
- Positive heading is counterclockwise from +X.
- Selecting a pose does not automatically move the robot. Preserve lab-specific valid placement bounds and explicit apply actions.

#### Positioner Controls
- Section header: Current pose.
- X (m), Y (m), theta (degrees) in a single three-column row, in that order; shared field height and control gap, left-aligned numeric values (Positioner exception to the general numeric alignment rule).
- Action button below fields (Move robot where applicable).
- Saved poses, where supported, named A, B, C, etc.
- Lab-specific extensions below Current pose, separated by horizontal dividers. Nav2 Cylinder has four coordinate fields on one row; Obstacles follows Cylinder as a collapsible subsection with Clear all on the same header row, accessible when collapsed. Use the shared primary teal button with white text for Move robot.

| Lab | Extensions |
| --- | --- |
| Lighting | Gazebo GUI orbit, shuttle distribution |
| AprilTags | Tag selection, head-on pose presets |
| YOLO | Reuses the saved CAMERA Lab YAML; Scene uses a 2/2/4/4 twelve-column layout for spawn controls, cluster weights, robot positioner and live RGB; Dataset uses a 3/9 capture/live-view layout with one dataset selection shared by inspection and training. |
| Nav2 Planner | Start pose, goal pose, obstacles |
| Nav2 Tracker | Initial pose, saved poses |
| Nav2 Integration | Start pose, goal pose, saved poses |

Shuttle distribution: keep all five primary fields on one row when space permits; use `Rand fraction` for the mixed random fraction label. Physics settling is a normal subsection above collapsible Cluster weights. Preserve mode-dependent visibility.

#### Shared implementation
Target component names: `.sc-positioner`, `.sc-positioner-grid`, `.sc-court-viewport`, `.sc-positioner-controls`, `.sc-pose-fields`, `.sc-pose-marker`, `.sc-pose-presets`.
`court_map.js` is the implemented source of truth for court surface geometry, palette, coordinate transforms, `drawSurface()` and `drawPoseMarker()`. A separate shared `positioner.js` interaction module remains a migration target; until then, lab-owned interaction handlers may remain, but must use the shared court geometry and preserve existing live IDs.


## 10. Implementation and validation
Canonical CSS: `tools/labs/shared/lab_theme.css` and
`lab_components.css`. Standalone snapshots are synchronized with
`sync_lab_theme.py`; Nav2 and Hub serve shared assets directly. The Level A
contract in this document is the current source of truth for common tokens,
cards, headers, form controls, tabs, telemetry, notifications, tables and
action-bar geometry. Keep this component contract distinct from the remaining
structural and deeper renderer migrations: the single-shell R8 migration is
still pending, as are the shared Positioner interaction and plot-renderer
migrations. Court geometry and surface rendering already use the shared
`court_map.js` contract. Run shared unit
tests, snapshot checks, browser component/layout checks and manual Hub
inspection when changing those areas. No production configuration or
simulation changes are part of frontend-only work.
Migration progress is tracked separately from this permanent design contract.


## 11. Frontend architecture for new labs

The following is the target architecture, not a claim that every existing lab has completed migration. Prefer native HTML, CSS and JavaScript; do not introduce a framework or build pipeline solely to reproduce existing components.

### HTML: semantic structure and component contracts
- New labs author the canonical shell directly: direct-child masthead, one `.sc-shell`, optional `aside.sc-sidebar`, exactly one `main.sc-content`, hero, infrastructure status, telemetry, section navigation, section panels and diagnostics. Use a direct-child `.sc-actionbar` only when the page owns persistent actions. Do not add generic `.content` or `.shell` classes, nested content wrappers or a second main. The Hub uses the same `main.sc-content`; its dynamic view host is a named element such as `#hub-view-root`. Legacy DOM rearrangement in `lab_layout.js` is a temporary compatibility adapter, not the authoring pattern for new labs.
- Use semantic header/main/nav/section/footer, real buttons, labels associated with unique input IDs, native details/summary for disclosure, and accessible tab selection. Keep hidden panes and conditional fields hidden from layout and keyboard navigation. Use type="button" for non-submit actions.
- Use data-sc-component for component identity, data-sc-card-header and data-sc-subheader for header roles, and explicit action group/order attributes. Prefer stable IDs or role selectors over matching visible headings, child indices or button text. Keep existing backend-bound IDs intact.
- Reuse card, stack, grid, metric, field, viewport, toolbar, status, configuration inspector, diagnostics and experiment table structures. Do not duplicate an element simply to move it between sections.
- Telemetry cards retain the shared responsive auto-fit grid with equal-width tracks (`repeat(auto-fit, minmax(150px, 1fr))`). Do not apply the section-tab 12-track rule to telemetry. Each tile keeps the three-row label/value/detail structure; values use tabular numerals.
- The Hub is a launcher, not a second experiment dashboard, but it follows the same outer shell and single `main.sc-content` contract. Its optional sidebar owns navigation; its named dynamic view host (target: `#hub-view-root`) lives inside the one main element. Do not retain a generic inner `.content` wrapper as a Hub exception. Its stopped state panel fills the available workspace. When a selected lab is running, maximize the native iframe; hide duplicate telemetry, RTF controls, configuration provenance, descriptions and banners. Retain lab selection, stop/restart, standalone opening and access to process diagnostics. Native labs own their experiment controls.

### CSS: one owner per styling rule
- Shared tokens and primitive styling belong in lab_theme.css; shared shell, component and semantic-role styling belongs in lab_components.css. Lab CSS contains only domain-specific layouts, visualization sizes and genuine exceptions.
- Prefer CSS custom properties and reusable component classes over inline style attributes, copied palettes, fixed pixel offsets, per-lab copies and increasingly specific override chains. Consolidate conflicting rules rather than appending a new override for every correction. Reserve !important for documented legacy compatibility.
- Use grid/flex gap for spacing; never combine sibling margins with parent gutters. Set min-width:0 on shrinkable grid/flex children; use minmax(0,1fr), box-sizing:border-box and width constraints. Right-aligned header controls must align the actual control edge, not merely the wrapper edge.
- Keep breakpoints and responsive behavior consistent: cards stack when required, controls wrap without clipping, tables scroll within their own containers, and fixed action bars reserve their actual height. Use narrow card spans and side-by-side cards when they improve space utilization; stack form controls inside a narrow card when that preserves readability. Do not impose a desktop maximum width on the engineering workspace. All pages use the same `main.sc-content`; viewport changes alter grid allocation, not the outer DOM hierarchy.
- Use shared primary, secondary, outline and danger button treatments. Use semantic state classes for success, warning, failure, active, disabled and loading rather than writing colors from JavaScript. Avoid styling by live IDs unless a domain-specific exception requires it.

### JavaScript: shared behavior, lab-owned logic
- lab_components.js owns shared shell behavior, descriptions, status presentation, action grouping, telemetry roles, log inspector, topic monitor and plot tools. lab_layout.js temporarily adapts legacy shell input; its .content alias is transitional and must not appear in new markup. Keep initialization idempotent; bind listeners and observers once and clean up when a view is disposed.
- Use small explicit component interfaces (element/root, configuration, callbacks, update/dispose). Avoid global state collisions and dependencies on the order of unrelated DOM nodes. Keep state separate from rendering; render from the latest authoritative state.
- Standardize repeated request/status helpers, polling lifecycle, error normalization, busy/disabled states, and save/load/publish feedback in shared utilities when contracts match. Existing labs have different API payloads: adapters must preserve them. Do not create extra polling loops for badges, telemetry or status text; prevent overlapping requests and stale responses.
- Keep lab-specific API routes, experiment orchestration, controller parameters, sensor interpretation, validation and data transforms in the owning lab. UI components must not silently write production configuration or start/stop simulation.
- Use textContent or DOM construction for untrusted logs, errors and configuration values. Do not inject backend strings as HTML. Preserve keyboard interaction and focus when refreshing controls.
- Use shared RTF semantics and the existing Nav2 rtf_control.js for the Nav2 family; consolidate duplicated standalone speed controls into a shared adapter when compatible. Preserve Save RTF cap wording.
- Reuse court_map.js, plotly_theme.js, config_inspector.js and batch_scorecard.js where applicable. Complete the shared Positioner interaction module before introducing another pose selector. Reuse plot rendering and toolbar behavior while keeping domain-specific series and metrics in the lab.

### Asset delivery and source of truth
| File | Responsibility |
| --- | --- |
| tools/labs/shared/lab_theme.css | Tokens and common visual primitives |
| tools/labs/shared/lab_components.css | Shared shell and component styling |
| tools/labs/shared/lab_components.js | Shared UI behavior |
| tools/labs/shared/lab_layout.js | Legacy standalone layout adapters |
| tools/labs/shared/court_map.js | Canonical court geometry, palette, coordinate transforms and surface/pose drawing |
| tools/labs/shared/plotly_theme.js | Common Plotly theme |
| tools/labs/shared/config_inspector.js | Configuration inspection |
| tools/labs/shared/batch_scorecard.js | Batch comparison utilities |
| tools/labs/shared/browser_assets.py | Explicit allowlist and MIME types for served shared assets |
| tools/labs/shared/web_assets.py | Refresh generated standalone asset blocks at HTTP response time |
| tools/labs/shared/sync_lab_theme.py | Generate and verify checked-in offline snapshots |

- Prefer external shared assets and separate lab HTML/CSS/JS for new served labs. Self-contained offline previews may use generated snapshots. Register new assets explicitly in the allowlist and extend snapshot registration only when needed.
- Never hand-edit generated SCROBOT_LAB_THEME, SCROBOT_LAB_LAYOUT or SCROBOT_LAB_COMPONENTS blocks. Edit canonical sources, run the generator, and commit the resulting snapshots together. Runtime refresh can overwrite manual edits to these blocks.
- Load shared dependencies in a documented order, initialize only after the DOM and required dependencies are ready, and keep offline preview behavior working without a live ROS backend.

### Acceptance checklist for new labs and refactors
- Shared components reused; no duplicate generic implementation or unexplained local overrides.
- Verify shell order, equal gutters, header alignment, status routing, responsive overflow and actual action bar clearance at desktop and 2K. Mission Lab is a desktop-only instrument: validate FHD (1920×1080) and QHD (2560×1440); mobile support is not a requirement for this lab.
- Test stopped, starting, ready, failed, disconnected and active-experiment states; test tab switching, disclosure, keyboard focus and configuration actions.
- Test court round-trip coordinates, physical aspect ratio, edge-to-edge clearance and pose interactions; test plot zoom/reset/export and empty data.
- Run JavaScript syntax checks, relevant shared unit tests, python3 tools/labs/shared/sync_lab_theme.py --write followed by --check, and browser layout/component checks. Verify live simulation interactions separately when affected. Source inspection and syntax checks are not substitutes for rendered browser validation.

### Remaining consolidation candidates
Observed across the current tools: duplicated API/status/poll helpers, speed-cap initialization, pose transforms and drawing, canvas/Plotly chart setup, notices, configuration actions and local layout overrides. Consolidate by behavior and stable interface, not by similar function names alone. Migrate one family at a time with regression tests; do not treat this list as completed work.


## 12. Existing component implementation and regression reference

The design rules above take precedence over historical implementation descriptions below.

### SCROBOT lab layout and component system

All labs use the Nav2 Planner as the canonical reference for common spacing,
padding, gutters, shell alignment and component geometry—not just for its color
palette. Shared Nav2 CSS tokens and component rules are the source of truth;
lab-specific CSS is limited to domain layout and documented exceptions. The
Nav2 application behavior and lab-specific layouts remain unchanged.

Mission Lab is desktop-only and targets FHD (1920×1080) and QHD (2560×1440)
monitors. Its visual regression checks run at those two viewport sizes; no
mobile layout or mobile-specific padding is required.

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
python3 tools/labs/shared/sync_lab_theme.py --write
python3 tools/labs/shared/sync_lab_theme.py --check
node --check tools/labs/shared/lab_layout.js
python3 -m unittest tools.labs.tests.test_lab_visual_style tools.labs.tests.test_lab_ui_consistency -v
```

Optional development-only browser regression:

```bash
python3 -m pip install playwright
python3 -m playwright install chromium
python3 tools/labs/shared/browser_layout_check.py --screenshots /tmp/scrobot-layout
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
- **Action footer:** Session, Lab Action, Configuration and Viewers are
  grouped in that order; optional Utilities follow Viewers. The Lab Action
  group retains the existing `experiment` semantic classification and
  handlers. Labels use the compact vocabulary (Start Sim, Stop Sim, Restart
  Sim, Run, Cancel, Save YAML, Load YAML, Publish, Gazebo and optional RViz);
  use contextual nouns such as Capture, Inspect, Train, Validate, Benchmark
  and Run Batch when multiple experiment types coexist. On desktop, reserve
  exactly 25% of the full bar width for Experiment Status and keep its divider
  fixed at the 25% boundary. Tab-specific groups keep their original view
  ownership and cannot trigger hidden tabs.
- **Plot utilities:** existing canvas plots can expand and export PNG without
  replacing the lab-owned renderer. Plotly retains its original toolbar.

The component layer never calls ROS or HTTP endpoints. Individual lab handlers
and their validated config/save/publish paths remain authoritative. The Lab Hub
still owns only the managed process session: native Run/Cancel operate on a run.

Run the regression checks after any shared component change:

```bash
python3 tools/labs/shared/sync_lab_theme.py --write
python3 tools/labs/shared/sync_lab_theme.py --check
node --check tools/labs/shared/lab_components.js
python3 -m unittest tools.labs.shared.tests.test_components tools.labs.tests.test_lab_visual_style -v
python3 tools/labs/shared/tests/browser_components.py
python3 tools/labs/shared/browser_layout_check.py --screenshots /tmp/scrobot-ui-qa
```

The Mesh Lab benchmark now samples in a background recorder rather than from
HTTP status polling; switching tabs no longer changes the sample count. Its
measurement scope and original result format are unchanged.

## Full-width 2K desktop layout

The target for every lab page is a fluid 100% `main.sc-content` area rather than the historical
1610px/1800px hard caps. Current pages are not yet fully normalized to that single DOM shell. The optional fixed sidebar remains inside `.sc-shell`, while the
remaining available width in the single `main.sc-content` is assigned to
instrument panels, plots, previews and result tables. Nav2 action bars and diagnostics follow their page width.
At viewport widths of 1900px and above, settings columns stay comparatively
narrow and preview/plot columns receive the extra space; compact controls
are not stretched arbitrarily. The browser viewport is measured in CSS pixels;
physical monitor resolution and OS display scaling are not layout breakpoints.
Tablet and mobile breakpoints are unchanged.
The offline browser regression checks 2560, 1920, 1440, 1024, 768 and 390px. The canonical DOM shell and component dimensions do not change between FHD (1920×1080) and QHD (2560×1440); only the available CSS-pixel workspace width changes.

## Shared message components: approved Lighting reference

Lighting Lab is the approved reference implementation for the shared message surfaces. Its current opt-in is:

```html
<body class="sc-lighting" data-sc-message-prototype="shared">
```

The shared component script builds the connection badge, infrastructure panel and keyed infrastructure rows from the page's existing shell. It also owns the single notice host. Shared styles are in `lab_components.css`; do not copy these rules into a lab stylesheet.

- Persistent infrastructure conditions use `SCROBOT.setInfrastructureMessage(key, message, severity)` and `SCROBOT.clearInfrastructureMessage(key)`. Keys are stable condition identifiers, not generated per-poll IDs.
- One-shot action feedback uses `SCROBOT.notify(message, severity, options)`.
- Transport/API state uses the shared connection reporting path. It is not inferred from Gazebo process state.
- Experiment progress remains in the reserved two-line action-bar status slot.
- Contextual information remains beside the control/result it describes.
- Raw process output and stack traces remain in Diagnostics.

The shared script is presentation-only. Each lab owns its status adapter, required/optional readiness semantics, experiment state and API calls. The Lighting adapter is a pattern for mapping an existing runtime snapshot; its Gazebo, world-statistics, RGB-camera and marker-service checks are not generic checks for other labs.

Keep the shared prototype opt-in until a lab has an audited adapter and regression coverage. See [MESSAGE_SYSTEM.md](MESSAGE_SYSTEM.md) for the complete routing contract, Lighting ownership map and migration checklist.
