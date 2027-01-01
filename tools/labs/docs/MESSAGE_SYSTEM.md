# SCROBOT lab message system

## Purpose and scope

This document defines where dynamic user-facing messages belong across the standalone labs, Nav2 Planner/Tracker/Integration, Mission Lab and Lab Hub.

It covers operational messages and status indicators created by frontend code: connection state, runtime/readiness state, active-job progress, action confirmations/errors, configuration warnings and diagnostics. It does not attempt to catalogue every static instruction, empty-state sentence, metric value or table cell.

The goal is to make the message location describe the thing being reported. A ROS/Gazebo failure, a running experiment and a successful YAML save are different events and must not overwrite one another.

## Decision: five message categories

Use **four message treatments and one diagnostics container**. The categories describe ownership and purpose, not five competing global bars. Keep the locations below stable across all labs.

| Category | Dedicated location | What belongs there | Lifetime / owner |
|---|---|---|---|
| **Infrastructure** | One shared Infrastructure card directly below the speed-cap area and before telemetry; compact status badges in the top-right masthead cluster. | Backend connection, ROS 2, Gazebo, controllers, sensors, TF, required services and dependencies. | Persistent while the condition exists; derived from the lab's authoritative runtime snapshot. |
| **Experiment** | Two-line action-bar status, with an optional detailed progress area inside the experiment workspace. | Running, progress, completed, cancelled and failed experiments or benchmarks. | The active foreground operation owns the slot; retain its terminal outcome until the next operation or explicit clear. |
| **Notification** | One shared `#sc-notice-host` containing `#notice.sc-notice`. | One-time action confirmations, rejected actions, user-triggered errors and attention warnings. | Success/info expire; warnings last longer; errors remain until replaced. |
| **Contextual** | Beside the relevant control, configuration, prerequisite or result. | Unsaved settings, restart required, invalid fields, optional-model availability and configuration provenance. | Remains only while the local condition applies. |
| **Diagnostics** | Expandable Diagnostics panels and log inspectors, using native `details` / `summary`. | ROS output, stack traces, process logs, detailed failure evidence and historical records. | Retained as technical evidence; opened when the user needs detail. |

**One message, one owner, one location.** A single failure must not be repeated in Infrastructure, Notifications and Experiment Status. All applicable runtime badges live in the same top-right masthead cluster and use the same badge geometry and semantic state colors. The masthead badges and the Infrastructure card's keyed condition rows are two presentations of the same authoritative runtime snapshot, not separate status sources. An experiment's action-bar summary and its optional progress panel likewise describe one operation and must share one state source.

Telemetry, plots, scorecards and result tables remain output views. They may contain measured values and historical outcomes, but they must not become competing message channels.

### 1. Infrastructure

Infrastructure reports continuing facts about the lab environment and required dependencies. It uses one persistent status card below the lab title (and below the RTF control when present). The masthead badge is the quick backend-connectivity indicator; the card's state chip summarizes overall infrastructure health.

#### Masthead badge

All runtime/status badges occupy one consistent cluster at the **top-right of
the masthead**. Keep their geometry, spacing, typography and semantic colors
consistent across labs; show only applicable badges and keep their order
stable where the same badge types coexist.

The Backend badge reports only the backend/API connection:

- **Backend: Connected** — the status API responded successfully.
- **Backend: Connecting…** — no successful status response has arrived yet.
- **Backend: API error** — the backend responded, but the status request was unsuccessful.
- **Backend: Disconnected** — the lab server could not be reached.

It is not a simulation or subsystem-readiness indicator. Do not display experiment progress, optional viewer state, or successful Save/Publish actions here.

#### Infrastructure panel and badges

The shared component creates one standardized Infrastructure card below the speed-cap area and before telemetry. Every lab uses the same card anatomy, title/summary placement, status-row treatment, padding, border and neutral empty state. Lab adapters provide only the relevant runtime facts and keyed explanations; they do not create a per-lab card variant. It is not a second alert list and does not need a row for every healthy process.

- The masthead Backend badge reports only HTTP/API connectivity.
- Existing lab-owned status nodes can drive concise Simulation, Controller, Scene, ROS or Session badges in the masthead.
- The panel contains concise status summaries and keyed condition rows.
- When no active condition needs explanation, the panel shows its neutral empty state.
- Optional viewers such as the Gazebo GUI do not become Infrastructure failures when headless operation is healthy.

Use stable keys with the shared API:

- `SCROBOT.setInfrastructureMessage(key, message, severity)` creates or updates one persistent condition.
- `SCROBOT.clearInfrastructureMessage(key)` removes that condition when it resolves or no longer applies.

The shared component renders one row per key. Repeated status polling updates that row rather than appending duplicates. The lab adapter owns the meaning and lifetime of each condition; the shared component owns its presentation. Severity is `warning` or `error` for active problems (and may be `info` / `success` when a persistent explanation genuinely calls for them). Do not emit a new Notification every time a persistent condition is observed.

Belongs here:

- Backend/API transport state and required ROS environment readiness.
- Gazebo/world lifecycle and simulation-clock readiness.
- Required controllers, action servers, nodes, bridges, TF and services.
- Required camera, CameraInfo, detector and other sensor-pipeline readiness.
- Required configuration or dependencies that prevent the lab from operating.
- Resource pressure only when it affects experiment validity or service availability.

Examples from MESH: a keyed `gazebo-scene` message explains that the inspection scene is intentionally stopped; its separate masthead Simulation badge summarizes the actual simulation lifecycle. Runtime and process failure detail is kept in the keyed Infrastructure row, while raw output remains in Diagnostics. A closed Gazebo GUI is not itself a failed simulation.

Do not promote ordinary YAML provenance, unsaved settings, routine telemetry, optional model availability, or viewer-open/closed state into Infrastructure. Keep those beside their owning controls.

### 2. Experiment status / action-bar slot

The action bar describes the currently active user operation, not the overall machine. It has two lines. On desktop, the status slot occupies the leftmost 25% of the full action-bar width and the vertical divider is fixed at that 25% boundary; action groups use the remaining 75%. Do not size the divider from the remaining width, message length or button count. At widths `≤900px`, the status slot stacks above the horizontally scrollable action row instead of using the desktop split:

1. Operation and primary state.
2. Progress, active case/variant, elapsed time or concise detail.

Examples:
- “Tracker · FollowPath running” / “SMC-y1 · pose 3/8 · 12.4 s”.
- “AprilTags · Distance sweep” / “6/20 poses · collecting detections”.
- “YOLO · Training” / “Epoch 24/100 · 18.2 images/s”.
- “Mesh · Benchmark running” / “42/60 s · 1,260 samples”.
- “Nav2 Integration · Batch running” / “4/18 · Case B · Planner A · RPP”.
- “Mobility · Step response” / “Hold phase · 2.1/3.0 s”.

Only one primary operation owns the slot at a time. If the page can run independent jobs simultaneously, define an explicit priority/selection rule (the user-selected or most recently started foreground task); do not concatenate unrelated jobs until the line becomes unreadable.

When no experiment is active, show a neutral ready/idle state or leave the slot empty. Do not permanently show “Simulation stopped” here; simulation lifecycle belongs to Infrastructure. Starting or stopping a simulation may use a short notification, while the infrastructure state changes persistently.

A failed experiment should report its outcome here (for example, “Batch failed · 4/18 completed”), while its cause belongs in the local run diagnostic or Infrastructure Status if the cause is an infrastructure failure. An experiment failure does not automatically mean Gazebo or ROS failed.

### 3. Notifications — shared Nav2-style notice

The shared colored notification popup/notice is implemented for all labs,
Nav2 pages, Mission Lab and Lab Hub. The shared shell creates one
`#sc-notice-host` with a `#notice.sc-notice` child. It is placed directly
below the title/hero (or below the Hub's top line) and above telemetry/workspace
content, matching the shared Nav2 notice position. Every lab uses the same
severity colors and visual treatment; the message and severity vary, not the
component.

Use `window.SCROBOT.notify(message, severity, options)` from lab-owned handlers.
The shared component owns the placement, severity styling, accessibility,
deduplication and lifetime. Existing API routes and backend error payloads do
not change.

- The box spans the available content width and grows vertically with its text.
  It has no fixed height or max-height.
- Line breaks are preserved (`white-space: pre-wrap`); long commands, paths and
  unbroken tokens wrap (`overflow-wrap: anywhere`). No ellipsis or clipped
  overflow is used for notices.
- Success/info notices dismiss after 6 seconds by default.
- Warnings remain for 12 seconds by default.
- Errors remain visible until another notice replaces them. They are not
  silently removed while the user is reading corrective instructions.
- Repeated identical messages are deduplicated, so polling failures do not
  repeatedly announce the same alert.
- Routine messages use `role=status` and polite announcement. Errors use
  `role=alert` and assertive announcement. Warnings use `role=alert`.
- An optional `options.durationMs` overrides the default duration. Use zero to
  keep a non-error notice visible until replaced.

Use it for user-triggered confirmations and action errors:
- Saved/loaded YAML, published configuration, restored preset.
- Simulation/viewer start or stop request accepted/completed.
- Export/download completed, data imported, profile captured.
- Action rejected, request failed, validation prevented an action.
- A warning that needs the user's attention but is not a continuously active
  readiness condition.

For example, a Nav2 Tracker startup error such as the missing ROS-clock
controller overlay must remain completely readable, including the build
command and `source install/setup.bash` instruction. Do not truncate the
message to fit a one-line toast or the action-bar status slot.

Notifications are not a separate permanent status bar. Do not use them for live
progress, persistent readiness conditions, field-by-field validation or
information that belongs in the result panel. Live job progress stays in
Experiment Status; infrastructure health stays in Infrastructure Status.

### 4. Contextual status

Keep messages beside the thing they explain. These should not be promoted to the global infrastructure area or action bar unless the condition genuinely affects the whole lab.

Examples:
- Unsaved slider changes; saved YAML differs from live settings; Publish target and provenance.
- “Physical settings changed; restart required before testing.”
- Detector has processed 2/3 prerequisite frames; sweep cannot start yet.
- Positioner instructions, current selected pose, calibration warning.
- Model availability, dataset label QA, missing optional reference file.
- Planning scene changed during a live run; result no longer matches current scene.
- Empty states such as “No saved batches” or “No completed benchmark yet”.

Use a shared visual treatment for success, warning and error, but preserve local ownership and avoid converting every hint paragraph into a status component.

### 5. Diagnostics

Diagnostics is the technical-evidence category, not a second notification surface. Keep raw chronological ROS/Gazebo output, process logs, stack traces, detailed failure evidence and historical records in expandable panels or dedicated run inspectors. Use native `details` and `summary` where possible. Do not copy a full log or stack trace into Infrastructure or Notifications; those surfaces should contain a concise summary and, when useful, a pointer to the relevant diagnostic panel.

The shared log inspector may add source selection, search/filter, pause, copy and export controls. It must observe existing log elements rather than replacing their nodes or breaking the lab-owned update handlers.

## Canonical HTML hierarchy

The canonical shell and shared action bar remain defined by [FRONTEND.md](FRONTEND.md). The following fragment shows the message-category placement; lab-specific cards and controls are omitted:

```html
<main class="sc-content">
  <header class="sc-hero">
    <h1>Performance Lab</h1>
    <p>Full-stack simulation performance testing.</p>
  </header>

  <!-- Infrastructure: one shared panel for concise summaries and keyed active conditions. -->
  <section class="sc-infrastructure-panel"
           aria-labelledby="sc-infrastructure-title">
    <div class="sc-infrastructure-heading">
      <h2 id="sc-infrastructure-title">Infrastructure</h2>
      <span class="sc-infrastructure-caption">Backend · simulation · required services</span>
    </div>
    <div class="sc-status-messages" aria-live="polite">
      <!-- Shared component inserts keyed condition rows here. -->
    </div>
    <p class="sc-infrastructure-empty">No active infrastructure alerts reported.</p>
  </section>

  <!-- Notification: one shared, auto-growing destination. -->
  <div id="sc-notice-host" class="sc-notice-host" hidden>
    <div id="notice" class="sc-notice" role="status" aria-live="polite" hidden></div>
  </div>

  <section class="sc-telemetry"><!-- measurements only --></section>

  <section class="sc-workspace">
    <!-- Lab-owned tabs, controls, graphs and tables. -->

    <!-- Optional detailed progress for the same foreground experiment. -->
    <section class="sc-experiment-progress" aria-live="polite">
      <!-- Domain-specific progress details; action bar remains the summary. -->
    </section>

    <!-- Contextual: keep the message with its owning control or result. -->
    <p class="sc-contextual-message">
      Physical settings changed; restart required before testing.
    </p>
  </section>

  <!-- Diagnostics: detailed evidence, not a second notification. -->
  <details class="sc-diagnostics">
    <summary>Runtime diagnostics and logs</summary>
    <pre class="sc-log-content"></pre>
  </details>
</main>

<!-- Experiment summary and controls remain in the direct-child action bar. -->
<footer class="sc-actionbar">
  <div class="sc-experiment-status" aria-live="polite"></div>
  <div class="sc-action-groups"></div>
</footer>
```

The class names are semantic hooks, not permission to create per-lab styles. The shared implementation owns the Infrastructure panel, connection badge, keyed condition rows, notification host and shared status presentation. A lab adapter maps its existing status snapshot into stable keyed messages and masthead summary sources; it must not create another poller or a second `#notice` element.

## Visual treatment and state vocabulary

Use the NAV2 theme tokens and shared component CSS. The visual weight should communicate severity without turning every message into a coloured alert:

- **Infrastructure:** one standardized neutral card, preceded by the consistent top-right masthead badge cluster. Keep the same card anatomy across labs; use concise summaries and one keyed row per active condition that needs explanation. Healthy state stays quiet; resolved conditions are cleared. Include readable labels and state text; colour is supplementary.
- **Notification:** one shared colored popup/notice with semantic severity styling. It grows to fit long commands and errors, preserves line breaks, wraps long paths and has no fixed height, max-height or ellipsis.
- **Experiment:** restrained two-tier action-bar status: operation/state on line one and concise progress/detail on line two. The desktop status partition and divider remain fixed at 25% of the full bar width; detailed progress may live in the workspace, but must be driven by the same operation state.
- **Contextual:** small, neutral inline message adjacent to the control/result. Use warning/error emphasis only when the local condition warrants it.
- **Diagnostics:** expandable panel with compact monospace output, contained scrolling and controls for inspecting the existing log source.

Use this shared state vocabulary for runtime/component state: `ready`, `running`, `pending`, `warning`, `failed`, `stopped` and `unknown`. Do not confuse those states with notification severity (`info`, `success`, `warning`, `error`). Never rely on colour alone; include readable state text and accessible roles/announcements.

Common dimensions and styling belong in `tools/labs/shared/lab_components.css` and `lab_theme.css`; shared container creation, API adapters and lifetimes belong in `lab_components.js`. Lab-owned code supplies state and content. It must not invent a second source of truth, duplicate polling, or re-style a shared component locally.

## Routing rules

Use these tests in order:

1. Is it a continuing condition of the backend, simulation or required dependency? Infrastructure.
2. Is it the live state/progress/outcome of the active experiment? Experiment Status.
3. Is it feedback that a user action just succeeded, failed or was rejected? Notification.
4. Does it describe one control, configuration, prerequisite, result or visualization? Contextual Status.
5. Is it raw chronological output or detailed evidence? Diagnostics.

Do not route by an element's current ID or CSS class. Route by semantic meaning. A generic element called message or notice is not automatically infrastructure; an element called readiness is not automatically experiment status.

## Per-lab message inventory and target routing

The following is the source-level routing audit of the current frontend. It identifies the main dynamic message elements and handlers, not every literal hint or metric label.

| Lab / page | Infrastructure Badge / Status | Experiment Status | Notification | Contextual / Diagnostics |
|---|---|---|---|---|
| Lab Hub | ROS environment and workspace backend state; selected workspace offline/starting/exited panel | None. Hub owns web-workspace sessions, not experiments | Existing notice() calls for Open/Close/Restart Workspace, profile capture/restore, errors and refresh results | Profile/YAML validity, installed-vs-source parity, saved-run index, managed process logs |
| Lighting | Gazebo process/clock/stats, required robot RGB frames, required GUI marker service or camera-pose dependency | Lighting benchmark or other explicitly running measurement job; only while active | toast() confirmations/errors for YAML, apply, rebuild, export and frame save | Render-budget status, exposure diagnosis, update timings, frame overlay state, camera measurements; runtime logs |
| Mobility | Backend/Gazebo lifecycle and wheel feedback/controller readiness | Step-response state/phase, elapsed time and completion/abort outcome | notify() action results/errors for save, start/stop/restart, publish, run, import/export/restore | Unsaved physics changes/restart-required, YAML provenance, publication parity, reference-data status, result metrics and logs |
| Odometry | Backend connection, simulation/controller state, required wheel/ground-truth streams | Active recording or odometry experiment phase and completion state | message() confirmations/errors | Run badge and selected scenario when idle, stream rates/timing, accuracy report, reference availability and logs |
| Camera & AprilTags | Runtime failure and readiness of required RGB stream; AprilTag pipeline readiness only while AprilTags mode is active; stopped state clears pending stream warnings | Distance/heading sweep state and pose-count progress, sourced from `s.sweep.state` | `SCROBOT.notify()` confirmations/errors for start/stop, save, pose, geometry, noise and publish actions | Sweep prerequisites, unapplied geometry, YAML provenance and optional Gazebo GUI state stay beside their controls; detector/TF details and Gazebo/bridge/detector logs stay in Diagnostics |
| YOLO | Runtime/Gazebo failures, required RGB camera stream and image-bridge readiness; scene manifest readiness is summarized from the existing scene snapshot | Active dataset capture, label inspection, training, validation or live comparison task, sourced from `workflow.tasks` | `SCROBOT.notify()` confirmations/errors for save/load, capture, inspect, train, validate, import/delete and comparison actions | Camera/YOLO/Lighting YAML provenance, unsaved settings and optional settle/preview notes stay beside their controls; task output, QA evidence and process logs stay in Diagnostics |
| Mesh | Shared keyed Infrastructure messages for Gazebo inspection-scene readiness, plus the shared backend connection badge and simulation summary | Two-line shared Experiment Status for benchmark start, elapsed/duration/sample progress and retained terminal outcome | `SCROBOT.notify()` for one-shot simulation/viewer/YAML/audit confirmations and action errors | Geometry audit errors and RTF/configuration notes stay contextual; benchmark result and Gazebo/GUI/RViz output stay in Diagnostics/results |
| Performance | Simulation lifecycle, backend connection and clock observer readiness | Active benchmark phase, elapsed time and sample progress | alertText() / notice handler for save/load/export/action confirmations and errors | RTF cap/provenance, timing audit, topic-rate explanations, resource warnings and benchmark report; logs |
| Nav2 Planner | Backend/API, Gazebo/Nav2 stack, planner server, map/costmap/TF and required action-server readiness | Active planning trial/live replanning state | notice() confirmations/errors | Scene warning, moving-obstacle error, planner selection, planning result summary and saved runs; stack/trial/Gazebo/RViz logs |
| Nav2 Tracker | Backend, Gazebo, controller server, ROS domain isolation and required feedback/action readiness | FollowPath run phase/progress, current controller/pose and terminal outcome | notify() transition alerts for domain conflicts or controller errors; do not repeat them every poll | Controller tuning, pose/path selection, run comparison and metric details; stack/trial/Gazebo/RViz logs |
| Nav2 Integration | Backend, simulation, Nav2 components, map/costmap/TF and required controller readiness | Batch/trial state, case/planner/controller and x/y progress | notice() confirmations/errors for start, run, cancel and stop | Latest-run error panel, last batch error, results/scorecard, calibration provenance and resource/topic detail; logs |
| Mission Case A | Mission backend, production-stack launch, ROS domain/Gazebo partition, required map/costmap/TF/topic/process readiness | Case A trial/batch progress and terminal outcome; include current pose/trial where available | inform() lifecycle-transition messages and action confirmations/errors | Case selection/setup state, configuration provenance, runtime ownership metadata, detailed map/topic/process/GPU and Gazebo/RViz diagnostics |

## Routing corrections and remaining gaps

The shared notification box and action-feedback adapters are now in place:

- One full-width `#notice.sc-notice` is created for every page, positioned below
  the title/hero (or the Hub top line), before telemetry and the workspace.
- Nav2 Planner, Tracker and Integration, Lighting, Camera & AprilTags, Mobility,
  Odometry, YOLO, Mesh, Performance and Lab Hub action-notice helpers call the
  same `window.SCROBOT.notify` API. Mission Lab promotes action errors through
  the same region while retaining its live batch detail in the action bar.
- The shared component no longer moves generic `message`, `configStatus`,
  `actionError`, `error` or `notice` nodes into Infrastructure Status based on
  their IDs. Their owning handler decides whether they are a notification or
  local context.
- Legacy standalone toast/notice nodes are no longer placed in the action bar.
- Camera's Gazebo GUI state stays beside the viewer control; it is not an
  experiment status or infrastructure fault when the simulation is healthy.
- Planner and Integration backend polling failures use the notice region and
  no longer overwrite the active experiment status.
- Mesh benchmark progress remains in Experiment Status. One-shot audit/action
  confirmations and errors use Notifications.

Remaining status-model work is separate from the notice presentation:

- Nav2 Tracker still combines controller health, simulation lifecycle and
  FollowPath progress in its action-state text. These facts should eventually
  be split between Infrastructure Status and Experiment Status.
- Nav2 Integration still combines simulation, trial and batch state in its
  action-state/publish-state fields. Batch progress is the foreground task;
  simulation health and static comparison context should remain separate.
- Mission Lab still uses part of its action-state line for simulation
  lifecycle. Its future Case A/B/C experiment model should own that line;
  infrastructure readiness should remain in the infrastructure region.
- Some configuration provenance and prerequisites remain in hero or panel
  paragraphs. Keep them local to their owning controls rather than promoting
  every hint into a global alert.
## Implementation contract

- Use `window.SCROBOT.notify(message, severity, options)` for one-shot user feedback. The shared component owns `#sc-notice-host` and `#notice`; lab adapters must not create duplicate global notice boxes.
- The notice host is inserted after the title/hero (or the Hub top line) and before telemetry/workspace content. Its full-width box grows naturally, preserves newlines and wraps long paths/commands without a height clamp or ellipsis.
- Use severity values `info`, `success`, `warning` and `error`. Errors remain visible until replaced; repeated identical messages are deduplicated. Do not emit notices on every poll.
- Keep one native state source per fact. Shared presentation may subscribe to existing state; it must not add duplicate HTTP/ROS polling or create a second source of truth.
- Infrastructure badges and the detailed infrastructure list must derive from the same polled runtime snapshot.
- Keep action-bar progress driven by the active operation state; do not parse text to infer whether an experiment is running.
- Preserve existing IDs, event handlers, API routes, backend status schemas and logging. Presentation adapters must preserve their domain semantics.
- Every message must have a defined severity and lifetime. A resolved infrastructure warning is removed; a notification expires or is replaced; an experiment status transitions to idle/terminal; contextual status remains with its owning control.
- All channels must be accessible to screen readers and keyboard users. Do not rely on color alone.

## Remaining migration order

1. Validate the shared notice box in the browser regression at FHD, QHD and narrow viewports, including a multiline ROS startup error.
2. Split Nav2 Tracker controller/runtime health from active FollowPath progress.
3. Separate Nav2 Integration simulation lifecycle, batch progress and static comparison context.
4. Move Mission simulation lifecycle out of the experiment slot as its Case A/B/C status model matures.
5. Continue moving configuration provenance and prerequisites beside their owning controls.

Keep this as a semantic routing migration, not a global CSS rename. Update this audit as each lab reaches the contract.

## Reference implementation: Lighting Lab (PR #41 baseline)

Lighting is the first approved implementation of the opt-in shared infrastructure-message presentation. Treat its current behavior and component contract as the visual and behavioral reference for subsequent migrations. This does **not** mean copying Lighting's Gazebo-specific probes or runtime assumptions into other labs.

### Shared presentation contract

Lighting opts into the shared infrastructure panel on its document body:

```html
<body class="sc-lighting" data-sc-message-prototype="shared">
```

The shared `lab_components.js` owns the infrastructure panel, connection badge, keyed message rendering, empty state, notice host and notification lifetime. The shared CSS owns their common appearance. Lab code supplies facts from its existing status snapshot; it does not create another polling loop.

Use these APIs from lab-owned handlers:

- `window.SCROBOT.setInfrastructureMessage(key, message, severity)` creates or updates one persistent infrastructure entry.
- `window.SCROBOT.clearInfrastructureMessage(key)` removes the entry when its condition resolves.
- `window.SCROBOT.notify(message, severity, options)` reports one-shot user feedback in the shared notice host.
- `window.SCROBOT.reportConnection(kind, message)` reports transport/API connectivity to the shared connection badge. Use the existing shared request/error adapter rather than inferring connection health from simulation state.

Infrastructure keys must be stable, unique within the lab and tied to a single condition. Repeated polling updates the same key; it must not append another row. Clear a key on recovery and when its condition is no longer applicable. Severity is `info`, `success`, `warning` or `error`; infrastructure entries default to `warning`.

### Lighting's ownership map

| Signal or event | Owner | Rendering |
|---|---|---|
| HTTP/API transport failure | Shared connection adapter | Connection badge; do not mirror the same failure as a second notice |
| Gazebo process failed / runtime starting / runtime ready / intentionally stopped | Lighting runtime adapter | Keyed Infrastructure entry while attention or explanation is needed; ready clears the active issue |
| Required world-statistics readiness | Lighting runtime adapter | Keyed Infrastructure entry |
| Required robot RGB camera readiness | Lighting runtime adapter | Keyed Infrastructure entry |
| Requested light-frame overlay cannot activate because the GUI marker service is unavailable | Lighting runtime adapter | Keyed Infrastructure entry; distinct from simulation readiness |
| Apply lights/materials, save/load YAML, export, viewer action | Lighting action handler | One-shot Notification |
| Exposure/clipping analysis, update timing, render budget, unsaved values and restart requirement | Owning Lighting panel/control | Contextual status |
| Gazebo/GUI/backend raw output and detailed errors | Diagnostics | Existing log/diagnostic surfaces |
| A benchmark or explicitly started measurement | Experiment handler | Two-line Experiment Status/action-bar slot |

The Lighting implementation intentionally distinguishes simulation state from optional GUI/viewer state. A closed Gazebo GUI is not, by itself, a failed simulation. Optional camera feeds and GUI overlays must not be promoted to required readiness checks unless the operation being performed explicitly requires them.

### Migration recipe for the next labs

1. Inspect the lab's existing status payload and identify its authoritative connection, process and required-readiness fields. Do not add duplicate polling or change backend schemas just to fit the component.
2. Opt the page into the shared infrastructure presentation only after its status adapter is ready. Preserve the lab's existing body classes and add the shared prototype data attribute.
3. Implement a lab-owned adapter that maps the existing snapshot to stable keyed infrastructure messages. Update/clear keys on every status refresh; handle a missing status response as a connection/transport problem, not as a fabricated Gazebo or ROS failure.
4. Route user-triggered confirmations and rejected actions through `SCROBOT.notify`; keep experiment progress in the action bar, local configuration hints beside their controls, and raw evidence in Diagnostics.
5. Remove duplicate legacy displays only after confirming that their facts are represented in the new owner location. Never display the same failure in Infrastructure, Notification and Experiment Status.
6. Add tests for healthy, starting, degraded, failed, stopped, disconnected and recovery states; verify that repeated polling does not duplicate messages and that clearing a condition removes its row.
7. Validate the rendered page at the repository's required viewport sizes and verify a live runtime separately when the migration changes runtime behavior.

Do not bulk-enable the prototype flag across the repository. Migrate one lab at a time, review its domain-specific mapping, and update the per-lab routing matrix and migration status only after its tests pass.

### Frozen baseline

PR #41 freezes Lighting's current message behavior as the approved reference point. Future message-system improvements and lab migrations belong in separate follow-up PRs. Do not change Lighting's page, runtime adapter or visible message behavior as part of another lab migration. If a shared-component change is unavoidable, keep Lighting behavior unchanged and run its dashboard/message regression tests. Changes to the shared contract must be deliberate, documented and regression-tested.



## MOBILITY and ODOMETRY migration (PR #49)

Both labs opt into the shared message presentation. The adapters use their existing status snapshots and action handlers; no additional polling loop, backend field or API route is introduced.

### MOBILITY routing

| Source fact or event | Owner | Destination |
|---|---|---|
| Backend/runtime error | Infrastructure | Keyed `mobility-runtime` message; clear on recovery |
| Simulation restarting | Infrastructure | Keyed `mobility-restarting` message; clear after restart |
| Gazebo body ground-truth stream stale while simulation is active | Infrastructure | Keyed `mobility-ground-truth` message; clear when fresh or simulation stops |
| Simulation lifecycle | Infrastructure | Existing `#top-status` source drives the shared Simulation badge |
| Wheel-controller feedback readiness | Infrastructure | Existing `#readiness` source drives the shared Controller badge/card |
| Step-response phase and terminal result | Experiment | Two-line action-bar status sourced from the existing `stage` value |
| Save, publish, run, cancel, import/export, restore, and simulation/viewer actions | Notification | `window.SCROBOT.notify()` |
| Physics changes/restart required, YAML provenance, publication parity, reference availability | Contextual | Existing `#physicsStatus`, `#labYamlStatus`, `#publishStatus` and `#referenceInfo` beside their controls |
| Gazebo/GUI output and run evidence | Diagnostics | Existing Runtime logs and result data |

### ODOMETRY routing

| Source fact or event | Owner | Destination |
|---|---|---|
| Backend/runtime error or failed runtime process | Infrastructure | Keyed `odometry-runtime` message; clear on recovery |
| Simulation restarting | Infrastructure | Keyed `odometry-restarting` message; clear after restart |
| Required wheel-odometry or Gazebo ground-truth stream stale while simulation is active | Infrastructure | One keyed `odometry-required-streams` message; clear when fresh or simulation stops |
| Runtime startup/degraded readiness | Infrastructure | Keyed `odometry-runtime-readiness` message, sourced from `runtime_contract.readiness` |
| Simulation lifecycle | Infrastructure | Existing `#top-status` source drives the shared Simulation badge |
| Wheel-controller feedback readiness | Infrastructure | Existing `#readiness` source drives the shared Controller badge/card |
| Active trajectory/recording phase and terminal outcome | Experiment | Two-line action-bar status sourced from `state`, `settings.profile` and elapsed time |
| Save settings/YAML, publish, start/stop/restart, run/cancel, export/save actions and rejected actions | Notification | `window.SCROBOT.notify()` |
| Selected profile, stream rates/timing, unsaved configuration, restart requirement, calibration/YAML handoff and accuracy/reference context | Contextual | Existing controls, `#runStatus`, `#rateStatus`, `#labYamlStatus`, `#mobilityYamlStatus`, `#publishStatus`, `#wheelSpeedStatus` and accuracy report |
| Gazebo/ROS process output and detailed run evidence | Diagnostics | Existing expandable Runtime logs and result report |

### Implementation constraints

- `dashboard.html` is the served ODOMETRY frontend; its inline application script owns the UI adapter. The unused `web/app.js` is not used by the HTTP handler.
- Shared runtime and message adapters consume the existing status response. They do not add HTTP/ROS polling.
- A stopped simulation is shown as stopped in the Simulation badge, not as an Infrastructure failure or an Experiment status.
- The same transport failure is reported through the shared connection badge and is not repeated as a Notification.
- The published-calibration mismatch stays beside its Publish controls as Contextual information; it is not Infrastructure health.
- User-triggered action outcomes go to Notifications. A continuing runtime/readiness condition stays in Infrastructure.
- The same shared message CSS contract is synchronized into all standalone page snapshots. Lighting remains visually unchanged by the new Mobility/Odometry selectors.
- The Experiment slot uses two direct children, `.sc-experiment-heading` and `.sc-experiment-detail`, matching Performance Lab. The desktop slot is governed by the fixed 25%-of-full-bar partition, not a per-lab 245–440px width cap; the secondary detail line must use normal weight rather than inheriting the bold heading weight.

### Validation checklist

- [ ] Shared asset synchronization passes for all standalone lab snapshots.
- [ ] Healthy, stopped, starting, degraded, failed and recovery states clear/update keyed Infrastructure entries correctly.
- [ ] Required stream age checks only report while the corresponding simulation is active.
- [ ] Repeated polling updates stable keys and does not append duplicate messages.
- [ ] Experiment phase/progress/terminal outcomes remain in the two-line action-bar slot.
- [ ] Save/publish/run/stop errors and confirmations use Notifications.
- [ ] Configuration, provenance, and restart-required information remain contextual.
- [ ] Existing log nodes, API routes, backend schemas and experiment handlers remain intact.
- [ ] Mobility and Odometry browser regressions pass at the supported desktop widths.


## Camera and YOLO migration (PR #52)

Camera and YOLO follow the MESH adapter pattern rather than introducing a second Infrastructure presentation. Their app code consumes the status object already returned by `/api/status`; it does not add a poller, alter a backend schema or infer state by parsing display text.

### Camera & AprilTags

- **Infrastructure:** `renderCameraInfrastructure(s)` reads `runtime_contract`, `readiness.checks.rgb_camera_stream`, `readiness.checks.apriltag_pipeline`, `phase` and the existing process snapshot. It updates stable `camera-runtime`, `camera-scene`, `camera-rgb-stream` and `camera-apriltag-pipeline` keys. AprilTag readiness is applicable only in AprilTags mode. The dedicated Simulation badge reflects the same snapshot; the legacy `#health` text is retained only as an update source and is not duplicated in the Infrastructure panel. Stopped simulation clears stale stream/pipeline warnings.
- **Experiment:** `renderCameraExperimentStatus(sweep)` maps the explicit `s.sweep.state` value into the shared two-line action-bar slot. Distance/heading, pose count and terminal outcome are shown without inferring state from button labels or local text. The sweep table/plot remains the detailed result view.
- **Notification:** existing action handlers call `SCROBOT.notify()` for accepted actions, confirmations and rejected actions. The shared notice host owns lifetime and severity.
- **Contextual:** YAML provenance, unapplied tag geometry, selected robot pose, sweep prerequisites and the optional Gazebo GUI explanation remain beside the relevant controls. Closing the optional GUI is not an Infrastructure failure.
- **Diagnostics:** existing Gazebo, image/info bridge, monitor and AprilTag detector logs plus detailed TF/pipeline evidence remain in the Diagnostics surface.

### YOLO

- **Infrastructure:** `renderYoloInfrastructure(s)` maps `runtime_contract`, `readiness.checks.camera_stream`, the existing Gazebo/image-bridge process snapshot and settle error into stable `yolo-runtime`, `yolo-runtime-readiness`, `yolo-image-bridge`, `yolo-camera-stream` and `yolo-scene-settle` keys. Its dedicated Simulation badge reports the Gazebo lifecycle; the existing `#sceneStatus` row remains a separate Infrastructure detail for scene/manifest readiness. The optional scene-settle check is not treated as a required runtime gate.
- **Experiment:** `renderYoloExperimentStatus(w)` reads the existing `workflow.tasks` flags for capture, inspection, import, training, validation and live comparison. Active task progress is summarized in the action bar; a task's exit status supplies its terminal outcome. Detailed stage counters and reports remain in their owning workflow panels.
- **Notification:** existing action handlers use `SCROBOT.notify()` for one-shot save/load/capture/inspect/train/validate/import and comparison feedback.
- **Contextual:** Camera/YOLO/Lighting YAML provenance, unsaved configuration, selected dataset/model, preview information and optional scene-settle details remain beside their owning controls and results.
- **Diagnostics:** the current task logs, process output, structural inspection evidence and validation/training reports remain in expandable Diagnostics or their local result panels.

### Shared constraints

- Camera and YOLO opt into `body[data-sc-message-prototype="shared"]`; neither opts into a service-grid mode.
- Their page-level Infrastructure CSS is the MESH CSS block scoped only to `.sc-camera` or `.sc-yolo`. The masthead keeps the dedicated Backend and Simulation badges; legacy generic runtime badges and duplicate `#connection` text are hidden.
- Notifications use the same host and visual treatment as MESH. Do not add a separate “Notification” heading/banner or a custom Camera/YOLO Experiment status style.
- CAMERA's `#health` line feeds its Simulation badge and is not repeated as an Infrastructure row. YOLO's `#sceneStatus` remains a distinct Infrastructure detail for scene/manifest readiness alongside its Simulation badge.
- Experiment Status uses the MESH two-direct-child structure: `.sc-experiment-heading` and `.sc-experiment-detail`, with the foreground task state driving the shared action-bar slot.
- One-shot user feedback goes through `SCROBOT.notify()`; configuration/provenance stays local; raw evidence stays in Diagnostics.
- Stable keys are updated on poll and cleared on recovery, stop or when their mode no longer applies. No message is emitted on every poll as a Notification.
- No new ROS/Gazebo/API poller, backend status field, route or alternate source of truth is introduced.
- Regression coverage checks keyed updates/clearing, connection state, Notification lifetime, Experiment presentation and FHD/QHD overflow.

