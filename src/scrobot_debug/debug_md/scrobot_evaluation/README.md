# scrobot_evaluation Regression

## Local odometry

Start simulation, production perception, control, and local localization,
then. YOLO may remain disabled; perception is required for the filtered depth
scan used by the production collision monitor:

```bash
ros2 launch scrobot_evaluation local_odom_eval.launch.py \
  test_type:=suite \
  run_name:=local_odom_suite_01
```

Analyze:

```bash
ros2 run scrobot_evaluation analyze_local_odom \
  ~/scrobot_ws/evaluation_results/local_odom/local_odom_suite_01
```

The test runner requests MANUAL mode, publishes through
`/cmd_vel_manual_input`, and restores AUTO after the sequence. The evaluator
compares wheel odometry and EKF against `/evaluation/ground_truth_odom`;
AprilTag/map correction is intentionally excluded from local-odometry metrics.

## Collection session

```bash
ros2 launch scrobot_evaluation collection_session_eval.launch.py
```

Record at minimum:

```text
mission duration
path length
collected / remaining shuttles
collection rate
sweep time
local-collection time
return-to-sweep time
relocalization count
position RMSE
errors/timeouts
capture checks started / passed / failed
collection-event vs ground-truth count delta
```

The ideal result is zero failed capture checks. The current full-mission
runner accepts at most one failed capture check (`capture_checks_failed <= 1`)
because the historical accepted 50/50 run had one failed attempt and later
recovered. Report this attempt-level metric separately from total shuttle
removals and final mission state.

Use this evaluator during the final full-mission acceptance run.
