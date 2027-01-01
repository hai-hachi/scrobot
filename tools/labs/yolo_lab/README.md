# SCROBOT YOLO Lab — all stages in one repository

Standalone, localhost-only shuttlecock detection laboratory with **four
tabs**: Scene, Dataset & Labels, Training, and Compare Models.

Old research code is consolidated here from
[hai-hachi/yoloshuttle](https://github.com/hai-hachi/yoloshuttle)
and `scrobot_debug`, without requiring a second source checkout.

## Launch

```bash
cd ~/scrobot_ws
git switch main
git pull --ff-only origin main
python3 tools/labs/yolo_lab/server.py
```

Dashboard (opens a new tab by default): **http://127.0.0.1:8770**.
Use `--no-browser` if desired; the Gazebo desktop stays closed until requested.

The server and Gazebo use ROS domain **83** and isolated Gazebo partition
`scrobot_yolo_lab_<uid>_83`. Gazebo runs headless until requested via
**Open Gazebo UI**, which attaches to the existing server.

### Dependencies

- Gazebo Harmonic and ROS 2 Jazzy with `ros_gz_image`,
  `ros_gz_bridge`, and `ros_gz_sim`.
- `PyYAML`, `numpy`, `opencv-python`, `ultralytics`, `torch`, and
  `matplotlib` for the full detector/training pipeline.
- `python3 -m pip install -r tools/labs/yolo_lab/requirements.txt` in your
  intended environment.
- When using a separate Python environment for training, set
  `SCROBOT_YOLO_PYTHON=/absolute/path/to/venv/bin/python` before
  launching the lab. The live ROS inference node and Gazebo collector
  use the Python interpreter running the lab, which must also import
  `rclpy` and `ultralytics`. A venv created with
  `python3 -m venv --system-site-packages .venv` can expose system ROS
  Jazzy packages if versions are compatible.
- Existing compiled `scrobot_simulation` and `ros_gz_sim` packages
  must be installed for Gazebo to resolve models and `ros2 run`.
- Directly use `python3 tools/labs/yolo_lab/server.py` after sourcing ROS and
  the workspace. `bash tools/labs/yolo_lab/start.sh` remains a compatible wrapper.

## Ownership and shared YAML

| Owner | Saved source | Consumer |
|---|---|---|
| CAMERA Lab (read-only consumer) | `tools/labs/configs/labs/camera_lab.yaml` | YOLO RGB/depth modes, inspection scene and capture sensor |
| Lighting Lab | `tools/labs/configs/labs/lighting_lab.yaml` | YOLO court lights, shadows, HSV materials and venue |
| YOLO Lab | `tools/labs/configs/labs/yolo_lab.yaml` | One shared configuration for Scene, Dataset, Training, Validation and Live inference across all four tabs |

CAMERA Lab is the sole owner of `camera_lab.yaml`; YOLO reads that saved
configuration without exposing duplicate camera controls. YOLO has one
`yolo_lab.yaml` for every setting across Scene, Dataset, Training, Validation
and Live inference. A fixed action-bar group exposes one **Load YAML** and one
**Save YAML** action on every tab. Save writes the complete set of currently
displayed YOLO controls as one validated configuration; Load restores those
settings across all four tabs. Workflow launch actions may merge their own
stage's current controls into that same file before running, preserving the
other stages' saved values. A scene/capture is generated from the saved YAMLs,
**not unsaved sliders**. This does not change production perception YAML or
deployed model weights. If another lab saves lighting or camera settings,
restart the YOLO scene or start a fresh dataset to take the new snapshot.

When the YOLO page opens, it loads the most recently saved `yolo_lab.yaml`
into its controls automatically. The camera configuration is read from the
latest saved `camera_lab.yaml` whenever a scene or capture starts. The
configuration paths are backend-owned and are not shown as dashboard status
text.

### Runtime readiness

The backend tracks two distinct Gazebo runtime modes. The inspection scene
requires the continuous RGB image bridge, raw camera meter, and a fresh RGB
frame received on `/camera_lab/color` within two seconds. Its throttled preview
is diagnostic-only. Dataset capture replaces that stack with a triggered RGB
image bridge, a CameraInfo bridge, and the dataset collector. In dataset mode
the continuous meter and inspection preview are intentionally stopped and are
not readiness dependencies. The active dataset bridges and collector determine
simulation readiness. Diagnostics include separate Gazebo, RGB bridge,
CameraInfo bridge, meter, preview, and capture logs.

## Dataset capture reliability and performance audit

The dataset collector uses persistent ROS-Gazebo endpoints instead of
starting a `gz service` and `gz topic` process for every camera viewpoint.
It calls the bridged `/world/yolo_dataset/set_pose` service asynchronously,
checks the returned success flag, and verifies the observed camera-rig pose
from the Gazebo PosePublisher stream before requesting RGB. The Bool trigger
and Pose_V pose stream are configured in `yolo_dataset_bridge.yaml`; the
`SetEntityPose` service is bridged by a dedicated
`pose_service_bridge` process with explicit `gz.msgs.Pose` request and
`gz.msgs.Boolean` response types, because ros_gz_bridge's YAML file format is
for topic bridges. A saved frame
must still pass the changed-render then identical-stable-render CRC gate.
That gate is intentionally retained to reject stale Ogre images.

Each viewpoint is written to `capture_attempts.csv`, including the requested
and observed camera pose, position/orientation errors, render/trigger counts,
and stage timings. `dataset_summary.json` stores the final outcome counts,
capture yield, average/P50/P95 timing, wall duration, images per wall second,
the effective simulation RTF cap, camera/scene settings, and a hash of the
shuttle layout. The runtime readiness contract also requires the image,
CameraInfo, and set-pose service bridges. Image and YOLO label files are
atomically committed together; a failed label or metadata write removes the
corresponding image. The lower-resolution dashboard overlay is refreshed
every five saved frames (and on the final frame), while every successful
training image and YOLO label is still saved.

### Compare RTF caps

For a controlled speed comparison, keep the Camera YAML, YOLO settings, seed,
and shuttle distribution unchanged. Capture one dataset with the YOLO RTF cap
at `0.25`, then another with it at `1.0`. The benchmark refuses to compare
the two unless the camera profile, scene settings, and exact shuttle-layout
hash match:

```bash
python3 tools/labs/yolo_lab/scripts/benchmark_capture.py \
  evaluation_results/yolo_lab/datasets/<dataset_at_0_25> \
  evaluation_results/yolo_lab/datasets/<dataset_at_1_0> \
  --output evaluation_results/yolo_lab/capture_benchmark.json
```

Review throughput alongside yield and failure counts. A faster run is not
an improvement if its capture yield or image/label integrity regresses. The
historical 712/750 result is approximately 94.9%; use it as a comparison
target, not as a substitute for verifying that the new runs contain correctly
paired camera frames and labels.

## The four tabs

**Shared camera configuration and telemetry.** YOLO reads the saved D435i
RGB/depth configuration owned by CAMERA Lab. It does not expose a duplicate
camera editor or a Camera tab. Raw ROS wall FPS, timestamp/sim FPS, and image
throughput are displayed as telemetry, measured after the `ros_gz_image` bridge.

**Scene.** Generates a full Lighting Lab-calibrated court and deterministic
production shuttle models using their real collision meshes. The scene
supports single, random (uniform/center/net), seven-line weighted clusters
(14 independent left/right weights), and mixed distributions. After an
adjustable dynamic interval, Gazebo poses must stabilize; the world is then
reloaded with all shuttle models static at their actual settled 3D poses.
If pose collection or stability checks fail, the scene stays dynamic and
shows a settling error rather than inventing static poses. The overhead
robot pose selector supports click-to-place and drag-to-set-yaw, and the
camera uses the real robot camera mount transform. It is only
a scene preview, **not an automatically labelled dataset**.

**1 · Dataset & Labels.** Launches a fresh triggered-sensor Gazebo world
and the migrated `scripts/dataset_capture.py`, which previously lived
under `scrobot_debug`. It generates `dataset_Nov14_01`-style folders (Vietnam local day + index) under
`evaluation_results/yolo_lab/datasets/`; datasets are never silently
overwritten. The captured world has camera resolution and rate from the
saved CAMERA Lab YAML, calibrated Lighting Lab court visuals, and static
shuttles spawned from the exact production shuttle mesh. The collector
uses actual Gazebo camera intrinsics, projection of the exact shuttle
STL vertices, and a **changed-render then stable-render** check after
every camera teleport before saving a frame and its YOLO label.
The captured frames include valid empty-label negative examples.

Data layout:

```text
evaluation_results/yolo_lab/datasets/dataset_Nov14_01/
    data.yaml
    metadata.csv                   # Pose, split, group, image CRC
    dataset_summary.json
    images/{train,val,test}/*.jpg
    labels/{train,val,test}/*.txt
    preview/                       # Made by Label Inspector
    inspection.json                # Passed / failed QA report
```

Train/val/test splitting uses a deterministic hash of camera position and
yaw groups (~70/15/15), not naive consecutive frame splitting. This
reduces viewpoint leakage and exact duplicates.

**Dataset QA in the same tab.** Runs the migrated
`scripts/validate_generated_dataset.py` via a dedicated background process.
Checks image-label pairing, all class IDs and normalized boxes, empty
negative labels, duplicate SHA1 hashes, old camera pose metadata and
train/val/test split sizes. Renders several **actual bounding-box overlay
images**, with Previous/Next controls. Training is enabled by the
backend only after inspection passes and the dataset has a complete
train/val split. This is structural QA only: exact mesh projections
can still include occluded/truncated geometry, which should be
visually reviewed.

**2 · Training.** Runs the migrated Ultralytics
`scripts/train_finetune.py`; uses saved epochs/batch/imgsz and an
explicitly selected model checkpoint. Default training recipe uses
AdamW with a configurable initial learning rate (`lr0`), optimizer (AdamW, SGD, Adam, RMSProp or auto), early-stopping patience, mosaic augmentation and rectangular batches (`rect`). Defaults are lr0=0.0001, AdamW, patience=8, mosaic=1.0 and rect disabled. It saves raw experiments
under `tools/labs/yolo_lab/runs/detect/<run_name>/` and copies the
best checkpoint to `tools/labs/yolo_lab/artifacts/models/<run_name>.pt`,
updating `artifacts/latest_model.txt`. Training stops Gazebo to avoid
competing GPU load. Use **Stop training** to interrupt an active run.
Monitor epochs, recall and mAP from the actual `results.csv`.

All four tabs use the same persistent action-bar **Load YAML** and
**Save YAML** controls. Save writes the complete set of displayed YOLO
settings to the single `yolo_lab.yaml`; Load restores the complete set across
tabs. Workflow start actions may also merge the relevant stage's latest
control values into that same file before running, preserving saved settings
for the other stages:

- **Scene:** spawn distribution, robot pose and shuttle settling
- **Dataset & Labels:** target images and positive camera-pose fraction
- **Training:** epochs, batch, image size, lr0, optimizer, patience, mosaic, rect
- **Compare Models:** validation batch/input size and live confidence/input size

Previously saved YOLO YAMLs are accepted. Missing validation/live
parameters receive their current defaults when loaded and saved.

The Dataset & Labels tab supports checkbox selection, readable suffixes and
confirmed batch deletion. Historical training logs are not rewritten.

## Model selection and management

The **Starting checkpoint** picker automatically discovers local `.pt`
files under `models/pretrains/` (user-renamed originals), the legacy
`models/pretrained/`, `models/trained/`, `artifacts/models/`, and
`runs/detect/*/weights/best.pt`. No import-button or original filename is
required. **All contents of the pretrains/pretrained folders are immutable
from the dashboard**; original checkpoints are never renamed/deleted.
Training-run checkpoints are likewise read-only.

For user-trained checkpoints stored under `models/trained/` or
`artifacts/models/`, check their boxes under **Manage user-trained models
and artifacts** to rename one or delete several at once. A browser
confirmation is required before deletion. If an artifact is renamed,
`artifacts/latest_model.txt` is updated when it points to that file. The `lab_` prefix is mandatory on renamed trained model files (for example, `lab_nano_720p.pt`). New training runs and copied artifacts likewise start with `lab_` and use a local day/index, e.g. `lab_Nov14_01`.

### Dataset names and management

New dataset folders use the **local Vietnam calendar day and a per-day
index**, e.g. `dataset_Nov14_01`, `dataset_Nov14_02`. Existing timestamp-style folders
remain supported. A renamed dataset gets a readable suffix such as
`dataset_evening_720p` (the `dataset_` prefix is mandatory). Use checkboxes in **Dataset & Labels** to
rename one or permanently delete one or more. Confirmation is required,
and actions are blocked during data capture and training/evaluation.

## 3 · Compare Models

The former Validation and Live Detection tabs are consolidated. Pick two
different checkpoints A/B from local models.

- **Run A/B validation** evaluates A then B *sequentially* with the same
  inspected dataset, split, resolution, batch and CPU/GPU device. Both
  reports are stored separately in `evaluation_results/yolo_lab/compare/`,
  and the page renders a bar plot of precision, recall, mAP@50 and
  mAP@50–95, plus side-by-side measured metrics. Each validation runs with
  Ultralytics `plots=True`, saving its real confusion matrix, normalized
  confusion matrix, PR curve, F1-confidence, precision-confidence and
  recall-confidence curves in separate `compare/plots_a` and `compare/plots_b`
  directories. The UI displays the two matrices and selectable curves
  side by side when those image files actually exist.
- **Start side-by-side live detection** runs two independent inference
  processes subscribed to the same `/camera_lab/color` ROS stream, up to
  8 processed FPS per model. Their annotated frames, frame counts,
  inference latency and throughput are shown side by side. Frames are
  **not guaranteed to be timestamp-synchronized**. This is a qualitative
  live comparison; use held-out dataset metrics for fair accuracy ranking.
- **Stop comparison** stops active A/B evaluation or inference. Running
  both detectors concurrently costs more GPU memory than a single model.

Validation and live inference keep separate tunable image sizes, with
shared saved YOLO Lab YAML and stage-specific Save buttons.

## Original source migration map

The authoritative *active* sources are under `tools/labs/yolo_lab/`:

| Old source | Migrated location |
|---|---|
| `yoloshuttle/scripts/train_finetune.py` | `scripts/train_finetune.py` |
| `yoloshuttle/scripts/validate_model.py` | `scripts/validate_model.py` |
| `yoloshuttle/scripts/validate_generated_dataset.py` | `scripts/validate_generated_dataset.py` |
| `yoloshuttle/scripts/test_shuttle.py` | `scripts/test_shuttle.py` |
| `yoloshuttle/scripts/plot_metrics.py` | `scripts/plot_metrics.py` |
| `yoloshuttle/scripts/download_original_dataset.py` | `scripts/download_original_dataset.py` |
| `yoloshuttle/scripts/ubuntu_cuda_smoke.sh` | `scripts/ubuntu_cuda_smoke.sh` |
| `yoloshuttle/docs/SCROBOT_YOLO_Training_Crash_Course.md` | `docs/SCROBOT_YOLO_Training_Crash_Course.md` |
| `src/scrobot_debug/scripts/yolo_dataset_fast_capture.py` | `scripts/dataset_capture.py` |
| `src/scrobot_debug/models/yolo_*/*` | `models/yolo_*/*` |
| `src/scrobot_debug/config/yolo_dataset_bridge.yaml` | `assets/yolo_dataset_bridge.yaml` |

The old `legacy_debug/` copies were removed from the active tools tree
because all ten were byte-for-byte duplicates of tracked files in
`src/scrobot_debug/`. Those original ROS debug scripts and launch entry
points remain available and unchanged. The production ROS node
`src/scrobot_perception/scripts/yolo_shuttle_detector.py` is purposely
left in the perception package because the actual robot's installed
detector launch depends on it; this new lab is not changing that
production launch.

## Acceptance and limits

- The lab covers 2D detection, datasets, model training and evaluation.
  Model checkpoints remain local until the user selects one in the action-bar
  model picker and confirms **Publish**. Publication copies the checkpoint to
  `evaluation_results/yolo_lab/production/shuttle_yolo.pt`, updates the
  production `yolo_shuttle_detector.yaml` model path, writes rollback backups,
  and verifies the SHA-256 hash. Rebuild the ROS workspace and restart the main
  simulation before the new checkpoint is loaded. Explicit launch
  `model_path:=...` and `SCROBOT_YOLO_MODEL` overrides take precedence.
  Compare candidates to the previous model on held-out synthetic and
  ultimately real D435i green-court images before deployment.
- Auto-labels are geometric projections of STL vertices; without
  rendered instance/visibility masks, a shuttle blocked by another
  object may receive a loose box. Inspect label previews before
  training and consider instance masks in a later improvement.
- GitHub Actions performs **offline** tests of SDF geometry,
  Camera/Lighting handoffs, CLI wiring, saved datasets and HTML syntax.
  GPU training, Gazebo's triggered sensor, and real ROS topic throughput
  require live verification on the workstation.

## Test

```bash
python3 -m unittest discover -s tools/labs/yolo_lab/tests -p 'test_*.py' -v
```

Generated images, `.pt` imports, run logs and artifacts remain local and
ignored by Git. The YOLO Lab server binds to localhost only.


## Scene debugging and logs

Scene spawn settings are saved in the existing YOLO Lab YAML: mode, shuttle
count, deterministic seed, random density, mixed fraction, and the 14 editable
left/right zone weights. The advanced physical settling interval is also a
YOLO Lab choice. Court length/width/margin, all seven court-line X positions,
cluster sigma X/Y, left/right cluster centers, fixed single-shuttle pose,
and spawn height are read directly from
`src/scrobot_simulation/config/shuttle_spawn.yaml` at scene generation
(and presented read-only in the Scene tab). Changing that source YAML
changes the next scene without copying dimensional values into YOLO YAML.
Previously saved YOLO YAMLs with copied dimension fields are migrated
safely: these legacy keys are ignored, and saving rewrites only the editable
settings. The Scene tab now puts shuttle spawning in one box, with a separate
robot pose map next to the actual robot camera preview.

The browser strips ANSI terminal control sequences and truncated partial
log lines using `tools/labs/shared/log_text.py`, while the original `*.log` files
remain untouched for full diagnostics. The same shared sanitizer is used
by the Camera Lab and the YOLO workflow task logs.

**Caveat:** Static freezing is an intentional Gazebo server reload. The
camera preview briefly disconnects; the Gazebo GUI is reopened if previously
active. Run on the workstation to verify physical settling and camera pose:

```bash
cd ~/scrobot_ws
git switch main
git pull --ff-only origin main
python3 -m unittest discover -s tools/labs/yolo_lab/tests -p 'test_*.py' -v
bash tools/labs/yolo_lab/start.sh
```


## Live label preview and early finish

Dataset capture writes the training JPEG, YOLO text labels, and metadata row
before generating an **independent, small annotated JPEG** in
`<dataset>/capture_preview/latest.jpg` (with `latest.json` metadata).
It is not part of the train/val/test data and is not a detector prediction.
The Dataset & Labels tab polls it to show the most recently saved frame,
with geometric ground-truth boxes or a NEGATIVE marker for empty labels.

**Finish early & keep dataset** writes `.finish_early.request` to the
active dataset directory. The capture ROS node notices this request at the
next capture timer step, finalizes `dataset_summary.json`, and exits without
discarding the completed image/label pairs. A partial dataset becomes
eligible for structural inspection when it contains matched images and labels
and has nonempty training and validation splits. Run **Validate labels &
generate previews** in the same tab to approve it before training.

The capture diagnostics show elapsed times for the Gazebo pose request,
image triggering, waiting for a changed and repeated-stable RGB render,
mesh-projected labels, JPEG/metadata writing, and live preview creation.
The changed/stable CRC safeguard remains active to avoid stale-image labels.
For faster collection, start by reducing RGB resolution and keeping Gazebo
GUI closed. Dataset originals are still saved with JPEG quality 95; a lower
quality preset could reduce disk/encoding time, but should be validated
against small-object label quality before adopting.

**Script ownership:** see [scripts/README.md](scripts/README.md) for the
capture, label inspection, fine-tuning, validation and live inference entry
points. Shared configuration and log handling live under `tools/labs/shared/`.
