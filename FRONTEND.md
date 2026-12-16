# SCROBOT frontend standard

Scope: seven standalone labs, Nav2 Planner/Tracker/Integration and Lab Hub. Full Run is excluded from this branch.

## Vocabulary
Masthead, Brand, Lab Navigation, Section Tabs, Workspace, Action Bar, Card, Card Header, Card Body, Card Footer, Sidebar, Toolbar, Parameter Group, Parameter Field, Slider, Toggle, Checkbox, Radio, Dropdown, Segmented Control, Infrastructure Badge, Infrastructure Status, Experiment Status, Metric Tile, Court Viewport, Pose Selector, Plot Card, Plot Toolbar, Plot Legend, Image Viewport, Model Viewport, Diagnostics Console, Configuration Inspector, Topic Monitor, Experiment Matrix, Batch Browser, Run Inspector, Comparison Table, Scorecard, Timeline, Data Table.

## Design
Engineering instrument, compact dark navy, no decorative gradients or shadows. Cyan/teal for interaction, green for success, amber for warning, red for failure. Green buttons have white text. Use tabular numerals and explicit units. Target 12px workspace/card padding and gaps, 6px radius, 1px border, 34px fields, 30px buttons, 28px toolbar buttons, 12px body, 11px secondary, 14px card titles, 20px metric values. Twelve-column shared alignment grid with uniform horizontal and vertical gutters; preserve responsive behavior.

## Controls
Slider: 5px track, 14px thumb, precise numeric editing where needed. Toggle: boolean feature enablement; checkbox: item selection; radio: exclusive selection; segmented control: mode selection. Parameter fields may be stacked or inline. Shared focus, hover, disabled and loading states. Preserve native accessibility and event handlers.

## Engineering views
Court: one geometry source, equal physical scale, consistent footprint/heading, goal, obstacles, net/posts and AprilTags; lab-specific overlays. External legend. Shared pose selection, pan/zoom/reset where applicable. Plotly preferred for interactive plots; shared dark plot theme, units, consistent signal colors, horizontal legend, independent axis zoom, equal trajectory grid spacing, hover, reset, PNG and fullscreen. Static training images may remain images. Diagnostics: source, search, pause, copy, export. Configuration: source list left, read-only preview right; distinguish resolved JSON from original YAML. Tables and experiment tools share compact styling.

## Naming
Shared CSS sc- kebab-case; lab-specific classes lab prefix; HTML IDs kebab-case; data-sc-component roles; JS camelCase functions and SC PascalCase modules; filenames and Python functions snake_case; Python classes PascalCase. Do not rename live IDs just for style.

## Implementation and validation
Canonical CSS: tools/shared/lab_theme.css and lab_components.css. Standalone snapshots synchronized with sync_lab_theme.py. Nav2 and Hub load lab_components.css directly. Existing Plotly and court modules are partial shared implementations. R3.9 first pass standardizes control primitives and viewport frames; status badge adoption, semantic control classification, court geometry migration, plot renderer migration, specialized components and complete visual regression remain pending. Run shared unit tests, snapshot check, browser_layout_check.py and manual Hub inspection. No production configuration or simulation changes for visual work.

## Masthead contract
One full-width masthead above navigation, 24px horizontal inset, 39px logo, 17px brand, 10px subtitle and lab identity. Right-aligned connection badge reflects the existing status HTTP request, not simulation readiness. No extra polling. Existing runtime indicators retain their own meaning.

Infrastructure badges belong in the masthead right slot alongside connection status. Viewer badges reflect native viewer controls; simulation infrastructure status is separate from experiment status. Hide redundant world labels and legacy connection indicators while preserving native update nodes.

## Status and message separation

Use three shared elements across all labs. Class names below are the canonical target names; preserve live IDs and backend semantics during migration.

### Infrastructure Badge (`.sc-infrastructure-badge`)
- Top-right masthead slot. Compact overview of backend service, process and dependency health (e.g. Gazebo, ROS, Nav2, RViz, camera).
- Use short normalized states: stopped (neutral), initializing (cyan), healthy/running (green), degraded (amber), failed (red). Connection status reflects HTTP connectivity, not simulation readiness.
- Never represent individual experiment outcomes.

### Infrastructure Status (`.sc-infrastructure-status`)
- Persistent full-width card immediately below the Gazebo speed cap.
- Detailed backend state: initialization, process lifecycle, Gazebo/world/rendering, RViz, ROS nodes, topics, TF, sensors, action servers, required configuration and dependency readiness, resource warnings and infrastructure errors.
- May show multiple concurrent conditions; update or remove resolved conditions. Derive badges and detailed status from the same underlying infrastructure state without extra polling.
- Connection errors belong here, not in badge labels.

### Experiment Status (`.sc-experiment-status`)
- Bottom-left of the Action Bar; actions remain right-aligned.
- User action feedback, configuration save/load/publish, presets, experiment targets, parameter application, execution stages, live run/batch progress, cancellation and outcomes.
- Update dynamically during execution (e.g. 3/8 · SMC-y1 · Arc · B · Tracking). Consolidate redundant standalone live progress messages into this element.
- Do not display unrelated infrastructure state. An experiment failure does not necessarily imply infrastructure failure; if Gazebo crashes, infrastructure status explains the crash and experiment status reports the aborted run.

### Boundaries and migration
- Infrastructure describes the environment required to run the lab; experiment status describes the operation performed within it.
- Raw chronological logs remain in Diagnostics; historical results remain in experiment records; numerical measurements remain in telemetry and plots. Local field validation and empty-state hints may remain beside their controls.
- Legacy naming: `sc-status-badge` → `sc-infrastructure-badge`; `sc-status-messages` → `sc-infrastructure-status`; `sc-action-status` → `sc-experiment-status`.
- Prefer native overlay scrollbars and do not reserve a stable scrollbar gutter; browser/OS scrollbar behavior may vary.

## Lab header revision
The first workspace row is Lab Name and Description switch. A simple rectangular Infrastructure Status card follows, then telemetry and speed cap. Description visibility applies to static explanatory text, including dynamically inserted descriptions, but never live status, warnings or diagnostics. The root scrollbar must not reserve width; hide the native root track when overlay behavior is unavailable. Nav2 speed cap follows the Lighting compact single-row control while preserving its shared settings semantics.

Nav2 family navigation (Planner, Tracker, Integration) belongs in the first Masthead, between the brand/family and status badges. Section tabs remain in the workspace. Preserve native navigation links and active page state.

Latest header order: Lab Name and Description switch, YOLO-style Gazebo speed cap, Infrastructure Status card, telemetry, section tabs. Required backend configuration loading belongs to Infrastructure Status; user-initiated configuration operations belong to Experiment Status. Neither is a description.

The Infrastructure Status card is a persistent full-width placeholder, with at least one text line plus padding and border (approximately 36px), even when empty. It grows vertically for additional messages.

Canonical spacing scale: 4px related text, 8px controls, 12px card padding and card/header gaps, 24px desktop workspace inset (responsive exceptions). Speed cap geometry is shared regardless of legacy sc-speed or Nav2 styles.

## Alignment, spacing and action bar

Workspace inset 24px desktop / 12px narrow; card padding and gaps 12px; controls 8px; related text 4px. Shared workspace edges, centered mixed controls, left-aligned labels and right-aligned numeric values. Twelve-column grid: 12/12, 6/12+6/12, 2/12+10/12, 4/12+4/12+4/12, 3/12+3/12+3/12+3/12, 2/12+6/12+2/12+2/12. Action bar fixed full width, 12px padding, 8px gaps, 30px buttons, 6px radius, Experiment Status left and actions right even without status. Group order Session, Experiment, Configuration, Viewers, Other; Start before Stop, Run before Stop/Reset, Load before Save/Publish, Gazebo before RViz. Hidden groups must not leave separators. Prefer explicit data-sc-action-group and data-sc-action-order; legacy inference remains during migration. Preserve pane-specific controls. Court palette follows Nav2: floor #152b36, mat #203e46, lines #9bb7c7, net #d8d0aa, posts #f1b77b. Preserve existing coordinate transforms and overlays until shared geometry migration is verified.

## Uniform gutter and grid alignment

- Use a shared 12-column CSS Grid for workspace cards: `grid-template-columns: repeat(12, minmax(0, 1fr))`.
- Use a uniform 12px gutter in both axes (`gap: 12px`) between cards at the same hierarchy level. Nested card grids follow the same gutter rule.
- Parent layouts own external spacing. Cards have zero external margin, 12px internal padding and `min-width: 0`. Avoid accumulated margins, independent percentage widths and compensating offsets.
- Snap card edges to shared column boundaries across rows. Stretch cards within the same row to align top and bottom edges; row heights may vary with content. Preserve aligned outer workspace edges.
- For available content width W and gutter g = 12px, each track is (W - 11g)/12; an n-column card spans n tracks plus n-1 internal gutters. CSS Grid should calculate this automatically.
- Preserve existing proportions: halves = 6+6, thirds = 4+4+4, quarters = 3+3+3+3, sixths = 2 each, Positioner = 9+3, narrow sidebar = 2+10. Nested layouts must align to the parent grid where boundaries coincide; use subgrid or equivalent shared tracks when needed.
- Keep workspace insets at 24px desktop and 12px narrow. At responsive breakpoints, adjust spans or stack cards without changing the uniform 12px card gutter. Control gaps remain 8px and related text gaps 4px.

## Card header and section dividers

- Every Card Header must have a horizontal divider immediately below its main title row, separating the header from the Card Body.
- Every subsection header within a card must have a horizontal divider immediately above it (e.g. Sync with Gazebo GUI orbit camera, Venue floor clearance · per side).
- Use the shared 1px border color and 8px control spacing around dividers. Do not duplicate dividers where the Card Header divider already separates the first subsection.
- Keep dividers visible when descriptions are hidden. Use the same treatment across all labs.

## Recurring components

### Positioner

Use the Positioner for robot pose selection across Lighting, AprilTags, YOLO and Nav2. This is the target design contract; migrate existing implementations without changing backend semantics.

#### Card and layout
- Card header: Robot positioner. Full workspace width by default.
- Court Viewport: 3/4 of card width; Positioner Controls: 1/4. Top-align both.
- Card padding and section gap: 12px. Avoid unnecessary nested cards and borders.
- Use side-by-side fields wherever practical; stack responsively when space is insufficient.

#### Court Viewport
- Orthographic top-down view, origin at court center, +X right and +Y up.
- Default venue extent 21 x 12 m; use actual configured venue clearance edge to edge.
- Equal physical scale on both axes; preserve accurate transforms at every viewport size.
- Court mat 15.4 x 7.2 m; doubles court 13.4 x 6.1 m; singles width 5.18 m; short service lines 1.98 m from net; doubles long service lines 0.76 m from baseline.
- Draw net, poles and four AprilTag plates at their physical locations and dimensions. Source tag geometry from production court_landmarks.yaml and the model generator, including quiet border, mount radius and orientation. Current reference: 150mm active edge, 200mm full plate width, 3mm thickness, 110mm mount radius, headings -45/+45/-135/+135 degrees.
- Draw tags as top-down lines, without artificial enlargement. No unnecessary text inside viewport. Border radius 6px.

| Surface or marker | Color |
| --- | --- |
| Venue floor | #152b36 |
| Court mat | #203e46 |
| Court markings | #9bb7c7 |
| Net | #d8d0aa |
| Net poles | #f1b77b |
| AprilTag plates | #ffffff |
| Robot pose marker | #4ae0b0 |

#### Pose marker and interaction
- Small filled circle and straight heading line from its center. Use the compact Lighting reference marker (4.5 SVG-unit radius and 13-unit heading line in an 840 x 480 viewBox).
- Click to select position; hold and drag to select heading; release to confirm selection.
- Update fields continuously during interaction; editing fields also updates the marker.
- Positive heading is counterclockwise from +X.
- Selecting a pose does not automatically move the robot. Preserve lab-specific valid placement bounds and explicit apply actions.

#### Positioner Controls
- Section header: Current pose.
- X (m), Y (m), theta (degrees) in a single three-column row, in that order; 34px input height, 8px gap, right-aligned numeric values.
- Action button below fields (Move robot where applicable).
- Saved poses, where supported, named A, B, C, etc.
- Lab-specific extensions below Current pose, separated by horizontal dividers.

| Lab | Extensions |
| --- | --- |
| Lighting | Gazebo GUI orbit, shuttle distribution |
| AprilTags | Tag selection, head-on pose presets |
| YOLO | Shuttle distribution, camera positioning |
| Nav2 Planner | Start pose, goal pose, obstacles |
| Nav2 Tracker | Initial pose, saved poses |
| Nav2 Integration | Start pose, goal pose, saved poses |

Shuttle distribution fields: count, random seed, distribution in a single three-column row.

#### Shared implementation
Target component names: `.sc-positioner`, `.sc-positioner-grid`, `.sc-court-viewport`, `.sc-positioner-controls`, `.sc-pose-fields`, `.sc-pose-marker`, `.sc-pose-presets`.
Target shared modules: `positioner.js` for interaction and `court_map.js` for geometry and coordinate transforms. Keep one canonical geometry, palette, transform and interaction implementation; labs supply configuration, overlays, additional controls and backend callbacks. Preserve existing live IDs during migration.
