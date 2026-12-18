# SCROBOT Mission Lab

Standalone validation environment for the production autonomous robot stack. The first case is **Case A — Global Localization**.

## Start

From the repository root in a sourced ROS 2 Jazzy workspace:

    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    python3 tools/labs/mission_lab/server.py

Open http://127.0.0.1:8775. Use --no-browser to suppress browser launch. The Lab Hub also lists Mission Lab under Navigation.

## Frontend reuse

Mission Lab serves the same Nav2 Planner stylesheet directly from tools/labs/nav2_lab/planning/web/style.css; it does not maintain a fork of the common Planner/Integration layout. It also loads the canonical lab_components.css, lab_components.js and court-map.js assets through the shared browser asset router.

The page uses Nav2's content, hero, metrics, metric, section-tabs, planner-view, panel, between, scene-layout, scene-controls, scene-map, scene-subsection, triplet, quad, btn, actionbar, action-status and actions patterns. It loads the exact Nav2 `rtf_control.js` script; the only adapter is the `/api/sim-speed` endpoint, which reads/writes the Mission Lab-specific cap. The script accepts a page-level scope label so its save feedback correctly identifies Mission Lab. Mission-specific CSS is limited to Case A evaluation details.

## Runtime ownership

The web server starts without launching Gazebo. Press **Start** to launch the production scrobot_bringup sim.launch.py composition in ROS domain 81 and a Mission Lab-specific Gazebo partition. Mission autostart is disabled, YOLO is disabled, and no shuttles are spawned. Mission Lab stops only the process group it owns. It does not attach to or terminate another lab's simulation.

The world is a derivative of the production court with the Mission Lab RTF cap applied. Production world and ROS parameter files are never edited. A live ROS launch process is not treated as proof that all nodes, topics, TF or sensors are ready.

## Case A configuration

Settings are stored in tools/labs/configs/labs/mission_lab.yaml through the shared versioned lab configuration registry. Ground-truth spawn pose, localization acceptance thresholds, search speed and batch count are validated before saving. Ground truth is evaluation-only and must never be supplied to EKF or the global localizer.

**Implementation boundary:** this foundation provides the standardized frontend, Lab Hub registration, isolated production-stack lifecycle, configuration persistence and runtime diagnostics. The Case A ROS action runner, live localization observer, independent ground-truth evaluator, batch orchestration and result browser remain to be implemented. The UI does not claim localization results.
