# SCROBOT Laboratory Hub

Run from the sourced SCROBOT ROS 2 Jazzy workspace root:

```bash
python3 tools/labs/lab_hub/server.py
```

The local dashboard opens at `http://127.0.0.1:8760`. Pass `--no-browser` to suppress browser launch, or `--port` if 8760 is occupied. Existing `python3 tools/<lab>/server.py` entrypoints remain supported; the Hub is additive.

## Frontend shell contract

The Hub is a launcher, but it is not exempt from the lab frontend shell
standard in `tools/labs/docs/FRONTEND.md`. The target structure is one
`.sc-shell`, an optional `aside.sc-sidebar`, and exactly one
`main.sc-content`. The Hub's persistent top line and dynamic view host belong
inside that main element; the dynamic host should have a specific identity
such as `#hub-view-root`.

The Hub shell migration is implemented: its masthead is followed by
one `.sc-shell`, with `aside.sc-sidebar` and exactly one `main.sc-content`
as siblings. The dynamic workspace is hosted by `#hub-view-root` inside the
main element. The shell contract is covered by the shared frontend regression
tests. Do not reintroduce a generic nested `.content` wrapper or move the
session toolbar into an experiment action bar. The Hub remains session owner;
frontend changes must not alter its API or process lifecycle.

## What is shared now

- Four workspaces: **World** (Lighting, Mesh, Performance), **Robot** (Mobility, Odometry), **Perception** (Camera/AprilTags, YOLO), **Navigation** (Nav2 Planner/Tracker/Integration and Mission). Nav2 uses **one** backend for its three pages; Mission has its own isolated session.
- A left navigation panel, compact Nav2-style status/RTF strip, session control bar, recipe shortcuts and common logs page.
- **On-demand launch:** opening a workspace does not launch a Gazebo server. Clicking **Start lab** launches its existing backend with `--no-browser`. The active lab page opens in an embedded iframe; **Open standalone** opens the same session in another browser tab.
- **Exclusive managed sessions:** one active backend at a time, no silent switching. A pre-existing occupied lab port is treated as a conflict, never as permission to stop/attach to another process. Stop/restart terminates only the Hub-owned subprocess group. Native lab Run/Cancel/Save/Publish controls remain authoritative inside the embedded page.
- **Shared lab-only RTF cap:** uses the existing `shared.sim_speed` file; saving a cap does not guarantee measured RTF and may require restarting that lab.
- **Profiles & YAML:** read-only ownership inventory, Lab YAML snapshot, checksum-verified diff, explicit selective apply with optimistic concurrency, backups and a session-stopped requirement. This Hub **never publishes production settings**. Production vs ROS-installed configuration hashes are reported separately.
- **Saved runs:** bounded, read-only index of existing JSON/CSV/YAML outputs with previews. It does **not** reinterpret metrics or create a universal ranking. Existing per-lab history and plot inspectors remain authoritative.

## Not automatically unified

This first integration deliberately does not refactor controller equations, lab-specific experiment runners, YOLO training, ROS timing or Gazebo launch files. It also does **not** combine all worlds into one Gazebo process. The embedded native pages still display their own controls; replacing these with shared parameter/plot/scene components is a separate migration so existing runs are not broken.

Recipe shortcuts currently open the owning lab/page. They do not automatically trigger an experiment or replace a lab's own batch engine. Browser switching does not stop a running experiment; only **Stop session** or the owning lab's Stop control does.

A direct launch of a particular lab may start Gazebo as before. The Hub alone is idle until you select **Start lab**. The Hub process must be shut down cleanly (Ctrl+C) to stop managed children. No service or browser page automatically publishes to production.

## Files and ownership

- `catalog.py`: canonical group/entrypoint/recipe catalog.
- `runtime.py`: process lifecycle, exclusive resource ownership, log tails.
- `profiles.py`: Lab YAML inventory, snapshots, backups and confirmed restoration.
- `provenance.py`: production source vs installed config hashes.
- `runs.py`: read-only result discovery and safe previews.
- `server.py`: localhost-only JSON API, same-origin write protection and static HTML.
- `web/`: standalone Hub interface; existing lab web pages stay in their modules.
- `tests/`: offline backend and optional Chromium tests.
- `evaluation_results/lab_hub/`: profile snapshots, backup YAMLs, and managed server logs. Git ignores this directory.

## Verification

```bash
python3 -m unittest tools.labs.lab_hub.tests.test_hub -v
node --check tools/labs/lab_hub/web/app.js
python3 -m compileall -q tools/labs/lab_hub
python3 tools/labs/lab_hub/tests/browser_smoke.py  # Requires Python Playwright + Chromium
```

The browser smoke test uses mocked Hub API data and never starts ROS/Gazebo. Full physical Gazebo/ROS Nav2 validation must run on the actual workstation. A sourced ROS environment is recommended. A missing ROS environment is shown in the Hub and may cause the chosen backend to exit.

## Performance Lab RTF ownership

The Hub RTF control uses the existing Performance Lab `settings.max_rtf` in
`tools/labs/configs/labs/performance_lab.yaml`. Other standalone lab RTF caps live
in `simulation_speed.yaml` (Planner, Tracker and Integration share the Nav2
cap). No second Performance RTF key is created. Saving changes the lab-owned
YAML, not the currently running Gazebo process: restart the Performance Lab
session to apply it. This avoids the "Unknown lab for simulation speed:
performance" error on Hub startup.

## Shared Nav2-style interaction controls

The Hub and the owning lab pages share `tools/labs/shared/lab_components.js` and
`lab_components.css` through read-only local routes. Description visibility is
stored in the browser and does not hide errors or configuration provenance.
Diagnostics offer selectable sources, log-line filtering, pause-display, copy
and export. The Hub still owns session lifecycle, whereas lab-specific Run,
Cancel and Publish handlers remain within their original lab backend.
