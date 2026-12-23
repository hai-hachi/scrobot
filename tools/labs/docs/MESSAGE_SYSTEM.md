# SCROBOT lab message system

## Purpose and scope

This document defines where dynamic user-facing messages belong across the standalone labs, Nav2 Planner/Tracker/Integration, Mission Lab and Lab Hub.

It covers operational messages and status indicators created by frontend code: connection state, runtime/readiness state, active-job progress, action confirmations/errors, configuration warnings and diagnostics. It does not attempt to catalogue every static instruction, empty-state sentence, metric value or table cell.

The goal is to make the message location describe the thing being reported. A ROS/Gazebo failure, a running experiment and a successful YAML save are different events and must not overwrite one another.

## Decision: five message families

Use three global surfaces and two local/detail families. Do not add more permanent global bars.

| Family | Canonical location | Lifetime | Main question answered |
|---|---|---|---|
| Infrastructure badge | Masthead, top right | Persistent, derived from current state | Is the backend/runtime connected and healthy? |
| Infrastructure status | Full-width area below the title/RTF control | Persistent while a condition exists | What infrastructure prerequisite is missing or degraded? |
| Experiment status | Two-line action-bar slot | While an operation is active; retain its terminal outcome until the next operation or explicit clear | What operation is running, and how far has it progressed? |
| Notification | Shared transient notification region | Brief for success/info; dismissible or persistent for warnings/errors | What just happened because of the action I took? |
| Contextual status | Beside the control, feature or result it describes | Until the local condition changes | What should I know about this setting, input or result? |

Detailed logs, stack traces, run records, plots and numeric measurements remain in Diagnostics, Results and Telemetry. They are not extra message channels.

### 1. Infrastructure badge

The masthead badge is a compact summary, not a sentence log. It may represent the local web/API connection and the high-level state of the lab runtime. Keep the concepts distinct:

- Backend: Connected / Disconnected.
- Simulation: Stopped / Starting / Running / Failed.
- Required subsystem: Ready / Degraded / Waiting / Failed.

Do not label HTTP connectivity as simulation readiness. Do not display experiment progress or a successful Save/Publish action here. Avoid one badge per ROS topic; aggregate related signals into a subsystem state and show detail in Infrastructure Status.

### 2. Infrastructure status

This is a persistent, multi-line list of current environment conditions. Add a message when a condition becomes relevant; remove or resolve it when the condition clears. It may contain concurrent conditions.

Belongs here:
- ROS environment missing or not sourced, backend/API unavailable, runtime process exited.
- Gazebo/world not running, simulation clock stale, required ROS node or controller unavailable.
- Required action server, topic stream, CameraInfo, detector, TF, map or costmap not ready.
- Required sensor stream or required observer offline.
- Required configuration/dependency missing or incompatible.
- Infrastructure resource pressure that affects the validity or availability of the experiment.

Use concise statements with a subsystem name and actionable detail, for example:
- “Gazebo · process exited.”
- “Controller · waiting for wheel feedback.”
- “AprilTags · detector stream not receiving frames.”
- “Nav2 · map-to-base TF unavailable.”
- “Clock observer · offline; timing measurements are incomplete.”

Do not put optional viewer state, routine telemetry, configuration provenance, or action confirmations here. A Gazebo GUI window being closed is not an infrastructure fault when the simulation is headless and healthy.

### 3. Experiment status / action-bar slot

The action bar describes the currently active user operation, not the overall machine. It has two lines:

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

When no experiment is active, show a neutral ready/idle state or leave the slot empty. Do not permanently show “Simulation stopped” here; simulation lifecycle belongs to Infrastructure Badge/Status. Starting or stopping a simulation may use a short notification, while the infrastructure state changes persistently.

A failed experiment should report its outcome here (for example, “Batch failed · 4/18 completed”), while its cause belongs in the local run diagnostic or Infrastructure Status if the cause is an infrastructure failure. An experiment failure does not automatically mean Gazebo or ROS failed.

### 4. Notifications — shared Nav2-style notice

The shared notification region is now implemented for all labs, Nav2 pages,
Mission Lab and Lab Hub. The shared shell creates one `#sc-notice-host` with a
`#notice.sc-notice` child. It is placed directly below the title/hero (or below
the Hub's top line) and above telemetry/workspace content, matching the Nav2
notice position.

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

### 5. Contextual status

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

## Routing rules

Use these tests in order:

1. Is it a continuing condition of the backend, simulation or required dependency? Infrastructure Badge/Status.
2. Is it the live state/progress/outcome of the active experiment? Experiment Status.
3. Is it feedback that a user action just succeeded, failed or was rejected? Notification.
4. Does it describe one control, configuration, prerequisite, result or visualization? Contextual Status.
5. Is it raw chronological output or detailed evidence? Diagnostics / Results / Telemetry.

Do not route by an element's current ID or CSS class. Route by semantic meaning. A generic element called message or notice is not automatically infrastructure; an element called readiness is not automatically experiment status.

## Per-lab message inventory and target routing

The following is the source-level routing audit of the current frontend. It identifies the main dynamic message elements and handlers, not every literal hint or metric label.

| Lab / page | Infrastructure Badge / Status | Experiment Status | Notification | Contextual / Diagnostics |
|---|---|---|---|---|
| Lab Hub | ROS environment and workspace backend state; selected workspace offline/starting/exited panel | None. Hub owns web-workspace sessions, not experiments | Existing notice() calls for Open/Close/Restart Workspace, profile capture/restore, errors and refresh results | Profile/YAML validity, installed-vs-source parity, saved-run index, managed process logs |
| Lighting | Gazebo process/clock/stats, required robot RGB frames, required GUI marker service or camera-pose dependency | Lighting benchmark or other explicitly running measurement job; only while active | toast() confirmations/errors for YAML, apply, rebuild, export and frame save | Render-budget status, exposure diagnosis, update timings, frame overlay state, camera measurements; runtime logs |
| Mobility | Backend/Gazebo lifecycle and wheel feedback/controller readiness | Step-response state/phase, elapsed time and completion/abort outcome | notify() action results/errors for save, start/stop/restart, publish, run, import/export/restore | Unsaved physics changes/restart-required, YAML provenance, publication parity, reference-data status, result metrics and logs |
| Odometry | Backend connection, simulation/controller state, required wheel/ground-truth streams | Active recording or odometry experiment phase and completion state | message() confirmations/errors | Run badge and selected scenario when idle, stream rates/timing, accuracy report, reference availability and logs |
| Camera & AprilTags | Camera/CameraInfo stream, AprilTag detector pipeline, required TF and required Gazebo services | Active distance/heading sweep state, pose count and progress | notify() confirmations/errors for start/stop, save, pose and configuration actions | Sweep prerequisites; tag measurements and TF detail; camera/tag/lighting YAML provenance; viewer-open/closed state beside Gazebo toggle; logs |
| YOLO | Required Gazebo/ROS runtime, camera bridge/throughput readiness, required scene/manifest dependencies | Active dataset capture, label inspection, training, validation or live comparison job | message() action confirmations/errors | Config status and YAML provenance; dataset/model/label availability; per-stage counters and QA; task logs |
| Mesh | Gazebo/runtime and required ROS readiness via renderMeshInfrastructure() and simulation badge | Benchmark state, elapsed/duration and sample progress | experimentNotice() only for one-shot action confirmations/errors; move polling progress out of notifications | Geometry audit state/error and detailed measurements; benchmark result; logs |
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

PR #41 freezes Lighting's current message behavior as the reference point. Future message-system improvements and migrations belong in PR #42 or later. Changes to the shared component contract should be deliberate, documented and regression-tested; do not silently alter Lighting while migrating another lab.
