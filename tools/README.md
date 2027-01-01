# SCROBOT tools — module map

All development labs live under `tools/`, outside the production ROS 2
packages in `src/`. Run them from their own module; the browser code,
backend, tests and resources should remain inside the owning folder.

| Folder | Owner / main entrypoint |
|---|---|
| [lighting_lab/README.md](labs/lighting_lab/README.md) | Court illumination, materials, shadows: `python3 tools/labs/lighting_lab/server.py` |
| [camera_lab/](labs/camera_lab/) | D435i modes, frames and AprilTags: `python3 tools/labs/camera_lab/server.py` |
| [mobility_lab/](labs/mobility_lab/) | Wheel contact/motor and PID calibration: `python3 tools/labs/mobility_lab/server.py` |
| [odometry_lab/](labs/odometry_lab/) | Wheel/IMU/magnetometer odometry experiments: `python3 tools/labs/odometry_lab/server.py` |
| [yolo_lab/](labs/yolo_lab/) | Shuttle datasets, labels, training, comparison: `python3 tools/labs/yolo_lab/server.py` |
| [mesh_lab/](labs/mesh_lab/) | Gazebo visual/collision/frame inspection, optional RViz and benchmark: `python3 tools/labs/mesh_lab/server.py` |
| [nav2_lab/](labs/nav2_lab/) | Nav2 Planner, Tracker and Integration comparisons: `python3 tools/labs/nav2_lab/server.py` |
| [mission_lab/](labs/mission_lab/) | Isolated full-stack mission validation; currently Case A — Global Localization: `python3 tools/labs/mission_lab/server.py` |
| [performance_lab/](labs/performance_lab/) | Full-stack simulated-time synchronization, CPU/GPU profiling and timed benchmarks: `python3 tools/labs/performance_lab/server.py` |
| [real_comparison/](real_comparison/) | Full mission evaluation runner; no lab YAML ownership |
| [hardware/](hardware/) | Physical STM32/serial bench diagnostics, not a Gazebo lab |
| [shared/](labs/shared/) | Common YAML registry, path ownership and log formatting |
| [configs/labs/](labs/configs/labs/) | Saved lab-only YAML state; **not** production ROS settings |

## Dashboard ports

| Lab | Local address |
|---|---|
| Lighting | http://127.0.0.1:8765 |
| Mobility | http://127.0.0.1:8766 |
| Odometry | http://127.0.0.1:8767 |
| Camera & AprilTags | http://127.0.0.1:8769 |
| YOLO | http://127.0.0.1:8770 |
| Mesh | http://127.0.0.1:8771 |
| Nav2 Planner, Tracker & Integration | http://127.0.0.1:8772 |
| Mission | http://127.0.0.1:8775 |
| Performance | http://127.0.0.1:8774 |

Nav2 Tracker opens at `/tracker`; Integration opens at `/integration` on port 8772. Commands in the module table above are run from the repository root. Use separate terminals when launching multiple labs.

## Consistent lab interface

Run active labs from the repository root with `python3 tools/<lab>/server.py`
after sourcing ROS 2 Jazzy and the built workspace. Each server opens its
dashboard in a **new browser tab by default**; pass `--no-browser` to opt out.
If automatic browser launch fails, open its printed localhost URL manually.

Gazebo-backed labs start their **headless simulation only after Start Sim** is
pressed in the lab. The **Gazebo** and **RViz** action-bar controls toggle
optional desktop viewers; neither viewer starts or restarts the simulation.
Viewer windows can reduce benchmark throughput.

All dashboard layouts have accessible **Runtime logs** at the end. Logs are
read-only, truncated tails of their existing local process log files; lab
output stays in each lab's evaluation_results or temporary session directory.
Labs that support production publication expose **Save YAML** and an explicit
**Publish** action. Other labs never modify production configuration.

Production `ros2 launch scrobot_bringup sim.launch.py` still opens Gazebo's
GUI as before; the headless option is enabled **only by the lab launchers**.

**Configuration boundary**: `tools/labs/configs/labs/*_lab.yaml` is working lab
state. Production simulation/robot YAML remains under `src/*/config/`.
A Save operation changes lab state; a Publish operation explicitly copies
validated data into its production destination. Details:
[lab configuration architecture](labs/docs/CONFIGURATION.md) and
[configuration ownership index](labs/configs/README.md).

**Nav2:** Planner, Tracker, and Integration are served from one entrypoint; the Integration dashboard is at `/integration`. Planner publishing is an explicit opt-in. Controller and experiment snapshots are not automatically deployed.

**UI layout**: The seven non-Nav2 labs use the shared Nav2-derived component
layout: compact masthead, twelve-track left-aligned section tabs, aligned cards
and controls, a fixed global action bar with a two-line status slot, and
collapsible runtime logs. Each lab keeps its
own experiment workflow, input IDs, handlers, plots, and ROS processes.
The canonical sources are `tools/labs/shared/lab_theme.css` and
`tools/labs/shared/lab_layout.js`; see the
[frontend standard](labs/docs/FRONTEND.md).
After edits, run `python3 tools/labs/shared/sync_lab_theme.py --write` and `--check`.
The optional `tools/labs/shared/browser_layout_check.py` checks responsive fit and
control preservation in Chromium without starting ROS/Gazebo. See the
[action-bar inventory](labs/docs/ACTION_BAR.md) for current controls and labels.

**Canonical entrypoints**: Shared helpers live in `labs/shared/`; hardware commands live in `hardware/`. The old `tools/labs/yolo_lab/legacy_debug/`
copies were removed because originals are still in `src/scrobot_debug/`.

**Tests** (headless wherever possible):

```bash
python3 -m unittest discover -s tools/labs/lighting_lab -p 'test_*.py' -v
python3 -m unittest discover -s tools/labs/camera_lab/tests -p 'test_*.py' -v
python3 -m unittest discover -s tools/labs/mobility_lab/tests -p 'test_*.py' -v
python3 -m unittest discover -s tools/labs/odometry_lab/tests -p 'test_*.py' -v
python3 -m unittest discover -s tools/labs/yolo_lab/tests -p 'test_*.py' -v
python3 -m unittest discover -s tools/labs/mesh_lab/tests -p 'test_*.py' -v
node tools/labs/lighting_lab/tests/test_dashboard_boot.js
```

Run lab-specific commands only after sourcing ROS 2 Jazzy and your workspace.
Machine-local datasets, model weights, output logs and caches are excluded
from Git by the root and per-lab `.gitignore` files.

Lab Hub is retired. Open each lab directly, or use
`python3 tools/labs/open_all_standalone.py` to open all dashboards.

## Shared component consistency

All labs (including Planner, Tracker, Integration and Mission) use
`tools/labs/shared/lab_components.js` and `.css` for optional descriptions,
viewers, diagnostic log inspection, topic tables and common action ordering.
Standalone HTML files receive generated snapshots through
`tools/labs/shared/sync_lab_theme.py --write`, while the Nav2 and Mission servers serve
read-only copies of the canonical assets. Do not edit generated copies of the
shared assets directly. See `tools/labs/shared/LAB_VISUAL_STYLE.md` for the full
component behavior and offline tests.

## Documentation

- [Lab documentation index](labs/docs/README.md)
- [Lab architecture and compatibility](labs/docs/ARCHITECTURE.md)
- [Lab configuration ownership](labs/docs/CONFIGURATION.md)
- [Frontend design and implementation standard](labs/docs/FRONTEND.md)
- [Action-bar inventory](labs/docs/ACTION_BAR.md)
- [GitHub Actions CI and workflow checks](../docs/ci/README.md)
- [Repository-wide documentation index](../docs/README.md)

## Repository-wide maintenance

Shared documentation lives in [docs/](../docs/). Cross-lab regression tests live in [tests/](labs/tests/); run `python3 -m pytest tools/labs/tests -q` from the repository root. Module-specific tests stay with their owners.
