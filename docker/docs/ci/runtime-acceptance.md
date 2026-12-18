# SCROBOT runtime acceptance workflows

This document describes the two levels of live simulation acceptance and the
workstation runner needed for the complete mission test.

## 1. GitHub-hosted headless Gazebo smoke

Workflow: `.github/workflows/gazebo_runtime_smoke.yml`

The smoke workflow runs for matching PR changes and pushes to `main`, and it
can also be started manually. It uses GitHub-hosted Ubuntu 24.04, installs
ROS 2 Jazzy and Gazebo Harmonic, builds `scrobot_simulation` and its workspace
dependencies, starts the SCROBOT badminton-court world with the robot in
headless mode, and checks for actual messages on:

- `/clock`
- `/camera/camera/imu`
- `/imu/mag`
- `/evaluation/ground_truth_odom`

The evidence is uploaded as the `gazebo-runtime-smoke` artifact and includes
the Gazebo launch log, a JSON manifest, and one received message per topic.

This workflow is a startup-and-sensor smoke, not a navigation or mission
acceptance. It does not start the Nav2 mission stack, run YOLO, or claim that
the robot can collect shuttles.

## 2. Full 50-shuttle Gazebo mission

Workflow: `.github/workflows/full_mission_self_hosted.yml`

The full mission is intentionally manual and can run only from `main`. It
must execute on a dedicated Ubuntu 24.04 x86_64 workstation runner with ROS 2
Jazzy, Gazebo Harmonic, a compatible GPU (or a sufficiently fast CPU), and the
trained shuttle detector model already present on disk.

The workflow expects the runner to advertise these labels:

| Label | Purpose |
|---|---|
| `self-hosted` | Runner is managed by the repository owner |
| `linux` | Linux host |
| `x64` | x86_64 architecture |
| `ros2-jazzy` | ROS 2 Jazzy is installed at `/opt/ros/jazzy` |
| `gazebo-harmonic` | Gazebo Harmonic and its ROS integration are installed |
| `yolo-shuttle-model` | The trained YOLO model is available on the workstation |

The last three are custom labels. Add them to the runner after registering it
under **Repository Settings → Actions → Runners**. The actual workstation
runner should be dedicated to this repository, kept up to date, and not used
to execute untrusted pull-request code. This workflow has no
`pull_request` trigger, and the job condition rejects manual runs against a
branch other than `main`.

### Required workstation setup

1. Use Ubuntu 24.04 x86_64.
2. Install ROS 2 Jazzy, Gazebo Harmonic, the ROS-Gazebo bridge and control
   packages, colcon, and rosdep.
3. Verify that `source /opt/ros/jazzy/setup.bash` makes `ros2` available.
4. Place the trained shuttle YOLO `.pt` file on the workstation. The default
   path is
   `/home/sea/Desktop/yoloshuttle/artifacts/models/gazebo_simple_v2.pt`;
   override the workflow's `model_path` input when the model is stored
   elsewhere.
5. Register the runner and add the custom labels
   `ros2-jazzy`, `gazebo-harmonic`, and `yolo-shuttle-model`.
6. Keep the runner online for the duration of the build and mission.

The workflow rebuilds the SCROBOT ROS packages, verifies that the supplied
model file exists, then calls the repository's full-mission regression runner
with `--count 50`, `--no-rviz`, `--no-debug-image`, and
`--local-only`. The local-only setting keeps ROS discovery and Gazebo
Transport on localhost, avoiding the WARP/VPN route problem documented in
the workstation regression guide.

### Dispatch inputs

Run **Actions → Full Gazebo 50-Shuttle Mission Acceptance → Run workflow**
and select the `main` branch.

| Input | Default | Meaning |
|---|---|---|
| `profile` | `october_baseline` | Select historical no-magnetometer baseline or magnetometer-enabled profile |
| `model_path` | Documented workstation path | Absolute path to the trained `.pt` model on the runner |
| `device` | `0` | Ultralytics inference device; set `cpu` if GPU inference is unavailable |

The workflow has a 120-minute job limit and gives the mission itself a
90-minute wall-clock limit. It writes evidence to
`~/scrobot_ws/evaluation_results/collection_session/<run-name>/`.

### Acceptance criteria and evidence

A successful run must produce a runner manifest with `status: PASSED` and an
evaluator `summary.csv` satisfying all of the repository's current criteria:

- terminal mission state is `COMPLETE`;
- exactly 50 eligible and 50 collected shuttles;
- zero remaining eligible shuttles;
- zero collection-event delta;
- position RMSE no greater than 0.20 m; and
- no more than one failed capture check.

The workflow uploads the runner manifest, evaluator CSVs, ROS/Gazebo launch
log, build log, and dispatch inputs as a 30-day artifact. The model itself is
not copied into the artifact.

Do not interpret a green build, dry-run, hosted smoke, or a queued
self-hosted workflow as a successful full mission. The full mission is
validated only when the self-hosted job completes and its uploaded manifest
and evaluator output show the acceptance criteria passed.
