# SCROBOT Nav2 Integration Lab — UI / configuration skeleton

Open http://127.0.0.1:8772/integration after launching:

```bash
git switch feat/nav2-integration-lab-outline
python3 tools/nav2_lab/server.py
```

The lab reuses the Planner Lab's court pose / obstacle editing gestures and
inherited Nav2 CSS and speed-cap widget. The page has one common start and goal
(default start (0,0,0 degrees), goal (-2,0,0 degrees)) and three selectable
environment presets: empty, static cubes, and dynamic cubes plus moving cylinders.
All three cases are saved together in
`tools/configs/labs/nav2_integration.yaml`. Existing Planner Lab scene YAML
and production navigation config are not modified.

Controller A is fixed RPP, while B selects one of SMC-y1, SMC-x1 or SMC-x2.
The source tuning values remain owned by Tracker Lab:
`tools/configs/labs/tracking.yaml` through `/api/tracker/config`. The UI reads
the validated Tracker Lab config and intentionally does not duplicate SMC gains.

The optional disturbance uses delay and duration in simulated seconds, a planar
force magnitude and world-frame angle (0 degrees = +X), and signed yaw torque.
The settings are validated and persisted, but **no force is currently applied
to Gazebo**. The planned 18-run batch is **not yet executable**: the Planner
Lab is stationary and the Tracker Lab currently follows fixed benchmark paths.
The combined physical Nav2 planning / FollowPath runner and disturbance adapter
must be implemented and validated before enabling Start / Run / Stop buttons.

The results endpoint reads actual integration JSON summaries from
`evaluation_results/nav2_lab/integration/*.json` when present; the dashboard
never invents zero-valued run results. The scorecard compares RPP and SMC only
within the same case, planner, and run key, highlights the smaller value in
each of nine metrics, and totals winners only for successful paired runs.

Planned runner requirements:
- generate identical initial path per planner/case pair for RPP and SMC;
- trigger simulated-time replanning in the dynamic environment;
- freeze replanning inside the position tolerance during terminal alignment;
- use active accepted path for cross-track and heading RMSE/ISE during main
  tracking, accumulating across replan boundaries;
- record travel length and total navigation time, replans excluding first
  plan, and final position/heading errors;
- apply configured planar wrench with world-frame direction and signed torque
  for the selected interval, without including disturbance off as a batch case;
- save controller config snapshot, active path revisions, failures, logs and
  performance metadata with each result.

Regression tests (once dependencies are available):

```bash
python3 -m unittest discover -s tools/nav2_lab/integration/tests
```

## UI parity

The environment panel now copies the Planner Lab's four placement controls
(start pose, goal pose, cube, moving cylinder), interactive court rendering,
slider inputs, map/controls/obstacles spacing and responsive layout. The two
obstacle controls remain visible but are disabled when the chosen case does
not support that type. Diagnostics combines Planner-style map readiness,
calibration, topic/process/GPU panels with Tracker-style nested runtime logs.
The bottom action bar uses the same fixed placement and action grouping as
the Planner and Tracker tabs. These are UI structures and placeholders until
physical integration telemetry is implemented.

Run UI structure checks with:

```bash
python3 -m unittest discover -s tools/nav2_lab/integration/tests
```
