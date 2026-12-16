# SCROBOT Full Run Lab - Case A

Standalone end-to-end global localization experiment using production ROS/Gazebo.

## Run

```bash
cd ~/scrobot_ws
colcon build --symlink-install --packages-up-to scrobot_bringup scrobot_localization scrobot_navigation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 tools/full_run_lab/server.py
```

Open http://127.0.0.1:8775. The UI opens automatically; Gazebo starts headless only when running an experiment.

## What this tests

- Hand-authored spawn presets using a clickable court and drag-to-orient heading editor. Checkboxes select exactly which saved poses Run batch will test. Run single uses the highlighted preset, even if its batch checkbox is off.
- Fresh production simulation, EKF, IMU/magnetometer, production AprilTag perception and global localization in each trial.
- One search strategy: rotate in place to detect a valid AprilTag, then stop and collect stationary localization samples. No alternate strategy or random seed is exposed.
- Explicit production /relocalize acquisition and independently measured sustained XY/yaw accuracy.
- ROS /clock-based convergence timing, ground-truth and estimate traces, detection timing, detailed per-run logs.
- Separate Case A YAML, batch configuration provenance SHA-256 hashes, result inspector and court-position heatmap.

The observer reads /evaluation/ground_truth_odom for scoring only; it never publishes GT to the estimator or navigation. The map estimate is considered uninitialized until the localization action commits. All trials use new ROS and Gazebo processes. The lab makes no production calibration edits. The lab-only RTF cap is applied to a temporary court SDF copy, never the checked-in SDF.

The robot always rotates in place until an AprilTag detection is observed. The existing production Relocalize action then collects stationary samples (default: 15 valid measurements) and commits map -> odom. The optional post-localization hold (formerly Maintenance) verifies that the estimate remains within the tolerance while stationary; 0 s disables the hold.

Results: evaluation_results/full_run_lab/<batch>/run_NNN/{stack.log,localizer.log,trial.log,live.json,summary.json}. YAML: tools/configs/labs/full_run_case_a.yaml.

Case B and C, SMC/RPP comparisons and collection are intentionally not part of this phase.

## Checks

```bash
python3 -m unittest tools.full_run_lab.tests.test_case_a -v
python3 -m compileall -q tools/full_run_lab
node --check tools/full_run_lab/web/app.js
```

Full end-to-end Gazebo/ROS runtime validation must be done on the ROS 2 Jazzy workstation; it cannot be claimed from these offline tests.

## UI consistency

The Case A dashboard uses the Nav2 Planner Lab base CSS, the same dark navy / teal compact panels, top SCROBOT navigation, full-width layout, metric strip, section tabs and a true viewport-wide bottom action bar. The green Run action has white text. The RTF slider is positioned at the top of the lab, above the metrics. Both live localization error and saved-run trajectory/error inspectors use the same vendored Plotly asset as the Nav2 Tracker Lab (with independent XY/Yaw axes and unrestricted plot zoom). The expandable Diagnostics panel appears below all tabs, with live/saved ROS, localizer and Gazebo logs. Configuration sources appear in a left list with a read-only YAML/parameter-text preview to the right. Logs and saved trace data are read from the owning Case A backend, not generated in the browser. The corresponding GET endpoints accept only verified batch/run identifiers.

## Current limits

The UI includes live pose/odometry overlays and error plots including a low-rate real RGB camera preview where OpenCV is available, but not direct-click court spawn or an RViz toggle yet. A Gazebo UI open/close toggle is available during an active run. These can be added after the actual localization workflow is verified. The existing production /relocalize action uses a wall-clock timeout internally, while overall run metrics use simulation time; failures caused by a slow simulation are preserved in the diagnostics.