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

## Known routing inconsistencies to migrate

The current shared adapter is not yet enforcing the target convention consistently:

- The legacy adapter sends Mobility and Odometry stage plus readiness into the action-bar slot. Keep stage/active experiment progress in the action bar; route wheel/controller readiness to Infrastructure Status.
- Performance sends top-status (simulation lifecycle) to the action bar. Route it to the infrastructure state; reserve the action bar for benchmark progress.
- Camera sends Gazebo GUI status into the action bar. Viewer open/closed belongs on the viewer toggle; only an actual viewer launch failure should create an infrastructure warning or notification.
- Lighting and Performance send one-shot toast/notice content through the shared status plumbing. Route one-shot action feedback to Notifications.
- Mobility, Odometry, Camera and YOLO place generic message/error/config-status nodes in or near the hero. Split action feedback from persistent dependency/readiness state and configuration provenance before routing.
- The shared masthead helper currently moves generic IDs such as message, configStatus, actionError and error into infrastructure messages when they are found in the hero. This is an unsafe ID-based heuristic; replace it with explicit semantic markers or a lab-owned adapter contract.
- Nav2 Planner can overwrite action-state with a server exception. Report the service disconnect through Infrastructure Status and a one-shot notification; do not overwrite an active trial state.
- Nav2 Tracker mixes controller failure, simulation lifecycle and FollowPath progress in action-state. Split controller/runtime health from the active trial progress.
- Nav2 Integration mixes simulation lifecycle, trial state and batch progress in action-state; publish-state also mixes batch identity/errors with the static comparison recipe. Separate active batch progress, infrastructure and contextual experiment selection.
- Mission currently reports simulation running/stopped in action-state and ROS startup pending in ros-state. Simulation/ROS state belongs to infrastructure; the action-bar slot should describe the Case A trial/batch. The current readiness text contains runtime ownership details, not a complete readiness summary.
- Mesh uses its action notice for both task progress and one-shot audit/action confirmations. Keep live benchmark progress in Experiment Status and send completion/error confirmations to Notifications.

## Implementation contract

- Prefer explicit semantic markup: data-sc-message="infrastructure", "experiment", "notification" or "context". Do not infer meaning from IDs like message, error, status or notice.
- Keep one native state source per fact. Shared presentation may subscribe to existing state; it must not add duplicate HTTP/ROS polling or create a second source of truth.
- Infrastructure badges and the detailed infrastructure list must derive from the same polled runtime snapshot.
- Keep notifications transition/action-driven, deduplicated and independent of polling cadence.
- Keep action-bar progress driven by the active operation state; do not parse text to infer whether an experiment is running.
- Preserve existing IDs, event handlers, API routes, backend status schemas and logging. Migrate presentation incrementally with tests.
- Every message must have a defined severity and lifetime. A resolved infrastructure warning is removed; a notification expires/dismisses; an experiment status transitions to idle/terminal; contextual status remains with its owning control.
- All channels must be accessible to screen readers and keyboard users. Do not rely on color alone.

## Suggested migration order

1. Add the shared Notification component/API and unit/browser coverage. Replace the different one-shot notice helpers without changing backend contracts.
2. Make infrastructure routing explicit in the shared masthead contract. Remove the current generic-ID relocation heuristic.
3. Fix the clearest wrong routes: Mobility/Odometry readiness, Performance top-status, Camera Gazebo GUI status, Planner connection errors.
4. Give Nav2 Integration, Tracker and Mission a single well-defined active-experiment status model.
5. Route Camera/YOLO/Mobility/Odometry configuration and prerequisite messages to their local context cards.
6. Remove obsolete duplicate status nodes only after all native handlers and tests have been migrated.

Do this as one message-system migration with a regression matrix, not as a global CSS rename. The frontend audit can be updated as each lab reaches the contract.
