# SCROBOT frontend standard

Scope: seven standalone labs, Nav2 Planner/Tracker/Integration and Lab Hub. Full Run is excluded from this branch.

## Vocabulary
Masthead, Brand, Lab Navigation, Section Tabs, Workspace, Action Bar, Card, Card Header, Card Body, Card Footer, Sidebar, Toolbar, Parameter Group, Parameter Field, Slider, Toggle, Checkbox, Radio, Dropdown, Segmented Control, Status Badge, Status Message, Metric Tile, Court Viewport, Pose Selector, Plot Card, Plot Toolbar, Plot Legend, Image Viewport, Model Viewport, Diagnostics Console, Configuration Inspector, Topic Monitor, Experiment Matrix, Batch Browser, Run Inspector, Comparison Table, Scorecard, Timeline, Data Table.

## Design
Engineering instrument, compact dark navy, no decorative gradients or shadows. Cyan/teal for interaction, green for success, amber for warning, red for failure. Green buttons have white text. Use tabular numerals and explicit units. Target 12px workspace/card padding and gaps, 6px radius, 1px border, 34px fields, 30px buttons, 28px toolbar buttons, 12px body, 11px secondary, 14px card titles, 20px metric values. Six-column conceptual layout; preserve responsive behavior.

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

Runtime status badges belong in the masthead right slot alongside connection status. Viewer badges reflect native viewer controls; simulation status is separate. Hide redundant world labels and legacy connection indicators while preserving native update nodes.

## Status and message separation
Masthead badges use short normalized states. General lab messages appear as unboxed 12px text below the Lab Name, after the Telemetry Strip. Card-specific messages and operation feedback remain in their Card or Action Bar. Connection errors are messages, not badge labels. Prefer native overlay scrollbars and do not reserve a stable scrollbar gutter; browser/OS scrollbar behavior may vary.

## Lab header revision
The first workspace row is Lab Name and Description switch. A simple rectangular Status Message card follows, then telemetry and speed cap. Description visibility applies to static explanatory text, including dynamically inserted descriptions, but never live status, warnings or diagnostics. The root scrollbar must not reserve width; hide the native root track when overlay behavior is unavailable. Nav2 speed cap follows the Lighting compact single-row control while preserving its shared settings semantics.

Nav2 family navigation (Planner, Tracker, Integration) belongs in the first Masthead, between the brand/family and status badges. Section tabs remain in the workspace. Preserve native navigation links and active page state.

Latest header order: Lab Name and Description switch, YOLO-style Gazebo speed cap, Status Message card, telemetry, section tabs. Configuration loading messages are status messages, not descriptions.

The Status Message card is a persistent full-width placeholder, with at least one text line plus padding and border (approximately 36px), even when empty. It grows vertically for additional messages.

Canonical spacing scale: 4px related text, 8px controls, 12px card padding and card/header gaps, 24px desktop workspace inset (responsive exceptions). Speed cap geometry is shared regardless of legacy sc-speed or Nav2 styles.

## Alignment, spacing and action bar

Workspace inset 24px desktop / 12px narrow; card padding and gaps 12px; controls 8px; related text 4px. Shared workspace edges, centered mixed controls, left-aligned labels and right-aligned numeric values. Six-column grid: 6/6, 3/6+3/6, 1/6+5/6, 2/6+2/6+2/6, 1/6+3/6+1/6+1/6. Action bar fixed full width, 12px padding, 8px gaps, 30px buttons, 6px radius, status left and actions right even without status. Group order Session, Experiment, Configuration, Viewers, Other; Start before Stop, Run before Stop/Reset, Load before Save/Publish, Gazebo before RViz. Hidden groups must not leave separators. Prefer explicit data-sc-action-group and data-sc-action-order; legacy inference remains during migration. Preserve pane-specific controls. Court palette follows Nav2: floor #152b36, mat #203e46, lines #9bb7c7, net #d8d0aa, posts #f1b77b. Preserve existing coordinate transforms and overlays until shared geometry migration is verified.
