# Lab action-bar inventory

This is the current source-level inventory for the action bars in the standalone
labs, Nav2 pages and Mission Lab. It documents the visible controls and their
meaning; it is not a replacement for the frontend component contract in
[FRONTEND.md](FRONTEND.md).

## Shared contract

Action bars use five groups in this order: **Session → Experiment →
Configuration → Viewers → Other**. All eleven active dashboards now declare explicit action metadata for the reviewed controls. The shared action classifier uses explicit
`data-sc-action-group` / `data-sc-action-order` metadata when present, then
falls back to the compact label vocabulary. Preserve existing button IDs,
handlers, API routes and tab ownership when changing labels or grouping.

| Group | Compact labels | Contract |
|---|---|---|
| Session | Start Sim, Stop Sim, Restart Sim, Respawn | Owns the lab simulation lifecycle. Respawn is a domain-specific robot reset, not a process restart. |
| Experiment | Run, Run Batch, Cancel, Cancel Batch, Benchmark, Distance Sweep, Heading Sweep, Capture, Cancel Capture, Inspect, Cancel Inspect, Train, Validate, Start Compare, Stop Compare | Starts or cancels a specific experiment within the current lab session. Use a contextual noun when multiple jobs are visible together. |
| Configuration | Load YAML, Save YAML, Save Settings, Save Validation, Save Live, Publish, Nominal Preset; planner/controller selectors | Loads or persists lab-owned settings, applies a named preset, or explicitly publishes selected settings to production. Publish is not Save. |
| Viewers | Gazebo, RViz | Toggles optional desktop viewers. Opening a viewer must not start or restart the simulation. |
| Other | Save Result, Export CSV, Export JSON, Import CSV, Restore Data, Refresh | Data management and utility actions outside the simulation and experiment lifecycle. |

Use short verbs when the surrounding tab makes the operation unambiguous.
Keep a short noun where two or more jobs coexist: YOLO uses **Cancel Capture**
and **Cancel Inspect** because both cancellation controls can be visible at the
same time. Likewise, keep **Run Batch** distinct from **Run** when the action
starts a multi-pose or multi-trial batch.

## Per-lab inventory

| Lab / page | Session | Experiment | Configuration | Viewers | Other |
|---|---|---|---|---|---|
| Lighting | Start Sim; Stop Sim | — | Load YAML; Save YAML; Publish | Gazebo | — |
| Mobility | Start Sim; Stop Sim; Restart Sim | Run; Cancel | Save YAML; Publish | Gazebo | Save Result; Export CSV; Export JSON; Import CSV; Restore Data |
| Odometry | Start Sim; Stop Sim; Restart Sim | Run; Cancel | Save YAML; Publish; Nominal Preset | Gazebo | Save Result |
| Camera & AprilTags — Camera tab | Start Sim; global Stop Sim | — | Save YAML; Publish | Gazebo | Export JSON |
| Camera & AprilTags — AprilTags tab | Start Sim; global Stop Sim | Distance Sweep; Heading Sweep; Cancel | Save YAML; Publish | Gazebo | — |
| YOLO — Scene | Start Sim; Stop Sim; Restart Sim | — | Save YAML | Gazebo | — |
| YOLO — Dataset | Start Sim; Stop Sim; Restart Sim | Capture; Cancel Capture; Inspect; Cancel Inspect | Save Settings | Gazebo | — |
| YOLO — Training | Start Sim; Stop Sim; Restart Sim | Train; Cancel | Save Settings | Gazebo | — |
| YOLO — Comparison | Start Sim; Stop Sim; Restart Sim | Validate; Start Compare; Stop Compare | Save Validation; Save Live | Gazebo | — |
| Mesh | Start Sim; Stop Sim; Restart Sim | Benchmark | Save YAML | Gazebo; RViz | — |
| Performance | Start Sim; Stop Sim | Benchmark; Cancel | Save YAML | Gazebo; RViz | — |
| Nav2 Planner | Start Sim; Stop Sim | Run; Cancel | Planner selector; Publish; Save YAML; Load YAML | Gazebo; RViz | — |
| Nav2 Tracker | Start Sim; Stop Sim; Respawn | Run Batch; Cancel | Controller selector; Publish; Save YAML; Load YAML | Gazebo; RViz | — |
| Nav2 Integration | Start Sim; Stop Sim; Respawn | Run Batch; Cancel | Save YAML; Load YAML | Gazebo; RViz | — |
| Mission — Case A | Start Sim; Stop Sim | Run Batch; Cancel Batch | Save YAML; Load YAML | Gazebo; RViz | Refresh |

Camera & AprilTags and YOLO controls are view-dependent. Their global Session
and Viewer actions remain available as defined by the page. Nav2's Planner,
Tracker and Integration are separate pages served by one Nav2 backend session.

YOLO also has a persistent configuration group (Load YAML, Save YAML, selected model and explicit Publish) across its tabs; stage-local actions remain in their owning tab. The inventory above records the compact target labels, not necessarily the raw pre-adapter HTML. Current authored control ownership is recorded in `../tests/action_bar_contract.json`; pane-specific grouping and existing compound publication controls are retained. See [CONTRACT_STATUS.md](CONTRACT_STATUS.md) for the reviewed baseline.

## Status slot

The action-bar status area is not a button group. It is reserved for the one
foreground experiment/job and uses two lines:

1. Active operation and primary state.
2. Progress, active case/variant, elapsed time or concise operation detail.

Examples include a FollowPath trial phase, sweep pose count, training epoch,
benchmark sample progress or integration batch number. Do not put persistent
simulation lifecycle, ROS/backend connectivity, dependency readiness or
routine “Saved YAML” confirmations here. Those belong to Infrastructure
Badge/Status, Notifications or local Contextual Status respectively.
Simulation start/stop may generate a brief notification while the persistent
runtime state is updated in Infrastructure.

On desktop the slot occupies about half of the available action-bar width,
leaving the rest for right-aligned action groups. On narrow viewports it
becomes full-width above the horizontally scrollable action row. Long lines
are truncated rather than increasing the fixed desktop bar height.

See [MESSAGE_SYSTEM.md](MESSAGE_SYSTEM.md) for the complete routing rules,
per-lab message inventory and migration findings.

## Change checklist

- Keep original element IDs and event listeners; change visible text only.
- Keep the action's group and order explicit when automatic classification
  would be ambiguous.
- Keep tab-scoped actions hidden with their owning tab; do not expose actions
  for inactive panes.
- Keep Save, Load and Publish distinct and preserve the existing validation
  and persistence boundaries.
- Keep viewer toggles independent from simulation start/stop.
- Run shared UI tests, snapshot synchronization checks and browser layout
  regression after changing shared action-bar behavior.
