# Lab action-bar inventory

This is the current source-level inventory for the action bars in the standalone
labs, Nav2 pages and Mission Lab. It documents the visible controls and their
meaning; it is not a replacement for the frontend component contract in
[FRONTEND.md](FRONTEND.md).

## Shared contract

Use four primary groups in this visual order: **Session → Lab Action →
Configuration → Viewers**. Add **Utilities** after Viewers only when the page
needs secondary or data-management controls. The shared action classifier uses
explicit `data-sc-action-group` / `data-sc-action-order` metadata when present,
then falls back to the compact label vocabulary. The human-facing **Lab Action**
group retains the existing `experiment` semantic classification. Preserve
existing button IDs, handlers, API routes and tab ownership when changing
labels or grouping.

The canonical desktop action bar reserves the leftmost **25% of the full
action-bar width** for the two-line Experiment Status slot. Its vertical divider
is fixed at the 25% boundary; the action groups occupy the remaining 75%.
This is 25% of the whole bar, not 25% of the width left after padding or other
content. Keep group dividers in the whitespace between button groups so they
never cut through or overlap a button. At widths `≤900px`, stack the status
slot above the horizontally scrollable action row instead of using the
desktop 25% split.

The visual order is fixed: **Start Sim → Stop Sim → Restart Sim | Lab Action |
Save YAML → Load YAML → Publish | Gazebo → RViz (optional) | Utilities
(optional)**. Omit unsupported controls without moving the remaining groups
out of order.

| Group | Compact labels | Contract |
|---|---|---|
| Session | Start Sim, Stop Sim, Restart Sim | Owns the lab simulation process lifecycle only. Workspace open/close and robot respawn are not simulation-process actions. |
| Lab Action (`experiment`) | Run, Run Batch, Cancel, Cancel Batch, Respawn, Benchmark, Distance Sweep, Heading Sweep, Capture, Cancel Capture, Inspect, Cancel Inspect, Train, Validate, Start Compare, Stop Compare | Starts, cancels or resets a domain-specific operation within the current lab session. Use a contextual noun when multiple jobs are visible together. |
| Configuration | Save YAML, Load YAML, Save Settings, Save Validation, Save Live, Publish, Nominal Preset; planner/controller selectors | Persists or loads lab-owned settings, applies a named preset, or explicitly publishes selected settings to production. Keep the visual order Save, Load, Publish. Publish is not Save. |
| Viewers | Gazebo, RViz (optional) | Toggles optional desktop viewers. Gazebo comes before RViz. Opening a viewer must not start or restart the simulation. |
| Utilities (optional) | Save Result, Export CSV, Export JSON, Import CSV, Restore Data, Refresh | Secondary data-management and utility actions. Keep these after the four primary groups. |

Use short verbs when the surrounding tab makes the operation unambiguous.
Keep a short noun where two or more jobs coexist: YOLO uses **Cancel Capture**
and **Cancel Inspect** because both cancellation controls can be visible at the
same time. Likewise, keep **Run Batch** distinct from **Run** when the action
starts a multi-pose or multi-trial batch.

## Per-lab inventory

| Lab / page | Session | Lab Action | Configuration | Viewers | Utilities |
|---|---|---|---|---|---|
| Lighting | Start Sim; Stop Sim | — | Save YAML; Load YAML; Publish | Gazebo | — |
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
| Nav2 Planner | Start Sim; Stop Sim | Run; Cancel | Save YAML; Load YAML; Publish; Planner selector | Gazebo; RViz | — |
| Nav2 Tracker | Start Sim; Stop Sim | Run Batch; Cancel; Respawn | Save YAML; Load YAML; Publish; Controller selector | Gazebo; RViz | — |
| Nav2 Integration | Start Sim; Stop Sim | Run Batch; Cancel; Respawn | Save YAML; Load YAML | Gazebo; RViz | — |
| Mission — Case A | Start Sim; Stop Sim | — | Save YAML; Load YAML | Gazebo; RViz | Refresh |

Camera & AprilTags and YOLO controls are view-dependent. Their global Session
and Viewer actions remain available as defined by the page. Nav2's Planner,
Tracker and Integration are separate pages served by one Nav2 backend session.

The Lab Hub is intentionally excluded. Its Open Workspace, Close Workspace
and Restart Workspace controls manage a web-backend process; they do not own
or control a lab's ROS 2/Gazebo simulation.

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

On desktop the slot occupies exactly the leftmost 25% of the full action-bar
width, with its divider fixed at that boundary; the right-aligned action groups
use the remaining 75%. The slot width and divider do not change with message
length, button count or the number of visible groups. At widths `≤900px`, it
becomes full-width above the horizontally scrollable action row. Long lines
are truncated rather than increasing the fixed desktop bar height.

See [MESSAGE_SYSTEM.md](MESSAGE_SYSTEM.md) for the complete routing rules,
per-lab message inventory and migration findings.

## Change checklist

- Keep original element IDs and event listeners; change visible text only.
- Keep the action's group and order explicit when automatic classification
  would be ambiguous. Follow the shared order: Session, Lab Action,
  Configuration, Viewers, optional Utilities; within Configuration use Save
  YAML, Load YAML, Publish.
- Keep tab-scoped actions hidden with their owning tab; do not expose actions
  for inactive panes.
- Keep Save, Load and Publish distinct and preserve the existing validation
  and persistence boundaries.
- Keep viewer toggles independent from simulation start/stop.
- Run shared UI tests, snapshot synchronization checks and browser layout
  regression after changing shared action-bar behavior.
