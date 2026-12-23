# SCROBOT Lighting Lab

Optional Gazebo Harmonic lighting and materials calibration dashboard.

## Start

Run from the repository root in a sourced ROS 2 Jazzy workspace:

```bash
sudo apt install python3-gz-transport13 python3-gz-msgs10 python3-pil
python3 tools/labs/lighting_lab/server.py
```

Open `http://127.0.0.1:8765`. Use `--no-browser` to suppress automatic
browser launch. The lab uses a temporary derivative court and does not start
the autonomy mission.

## Runtime and YAML controls

The server starts the Lighting Lab's owned Gazebo simulation on launch. The
action bar exposes **Start Simulation** and **Stop Simulation** for that
owned process group; stopping the lab does not terminate unrelated Gazebo
sessions. After a stop, Start Simulation rebuilds the temporary world using
the lab's current in-memory settings.

- **Load YAML** reads `tools/labs/configs/labs/lighting_lab.yaml` into the
  dashboard controls and the lab's working settings. It does not change the
  production world.
- **Save YAML** validates and saves the current Lighting Lab controls to that
  lab-owned file. The running Gazebo world is not restarted automatically.
- **Publish** is separate and explicitly copies validated saved calibration
  into the production `badminton_court.sdf` after confirmation.

A loaded or saved configuration can be applied to a stopped simulation by
starting it. Venue geometry and render-budget changes made while the simulation
is stopped are retained and used on the next start.

## Shared court positioner

Lighting uses the canonical court surface renderer in
`tools/labs/shared/court_map.js`, the same renderer used by NAV2 Planner and
the other lab positioners. Court geometry, colors, court coordinates, venue
scaling and pose-marker geometry belong to that shared module; do not add a
Lighting-specific duplicate drawing.

## Documentation

The detailed calibration procedure, world behavior, parameter definitions,
performance interpretation, save/publish workflow, and WARP/VPN notes are
maintained in the canonical
[Lighting Lab calibration guide](../../../docs/real_comparison/lighting_lab.md).

## Configuration boundary

The lab's working settings are stored in
`tools/labs/configs/labs/lighting_lab.yaml`. Saving changes that lab-only
record. Only the explicit, confirmed publish operation transfers validated
saved values into `src/scrobot_simulation/worlds/badminton_court.sdf`.
Review the production SDF diff and run the relevant Gazebo/navigation
acceptance tests before merging a published calibration.

For shared rules see [lab configuration ownership](../docs/CONFIGURATION.md)
and the [tool index](../../README.md).

## Message and status behavior

Lighting is the approved reference for the shared lab message presentation. Its
page opts into the shared component with
`data-sc-message-prototype="shared"`. The shared component owns the connection
badge, persistent Infrastructure panel, one-shot Notification host and their
visual presentation.

Lighting's status adapter reads the existing `/api/status` snapshot and maps
Gazebo lifecycle, world-statistics readiness, required robot RGB camera
readiness and requested light-frame marker-service availability into keyed
Infrastructure entries. A key is updated in place on subsequent polls and is
cleared when its condition resolves. Viewer state is not equivalent to
simulation readiness: closing the Gazebo GUI does not mean the Gazebo server
has stopped.

User-triggered actions such as applying lights/materials, saving/loading YAML,
exporting frames and opening/closing the viewer use Notifications. Exposure
analysis, render-budget/restart guidance and unsaved configuration information
remain beside their owning controls. Experiment progress belongs in the
action-bar status slot; raw Gazebo and GUI output remains in Diagnostics.

Use [the lab message-system contract](../docs/MESSAGE_SYSTEM.md) as the
migration guide for other labs. Do not copy Lighting-specific readiness probes
into another lab; map that lab's own authoritative status fields instead.
