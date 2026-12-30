# SCROBOT Camera Lab — minimal, independent camera performance test

This version is **rebuilt from scratch**. It uses none of the former
`tools/perception_labs` code, training logic, Nav2, lighting GUI
or YOLO files. The Camera performance controls and AprilTags experiment
now run as one combined test: camera settings, received image data and CPU/memory
occupy the top row, shared AprilTag geometry sits below, and the Robot Positioner
and Live Robot Camera POV share a 50/50 row above the sweeps.

The Camera Lab Gazebo world keeps a floor, target and camera rig but now
uses the **saved Lighting Lab YAML** for its full light array, shadows,
floor color and venue dimensions. AprilTags mode loads the same saved
Lighting YAML for the complete court, materials and walls. The scene
uses a frozen Lighting calibration snapshot until restarted.

### Camera configuration controls

The **Camera Settings**, **Received Image Data**, and **CPU and Memory**
cards share one row on desktop. **Save YAML** writes the current Camera Lab
settings; **Load YAML** restores the saved Camera Lab values into the
controls without restarting or changing a running simulation. The single
**Start Sim** action launches the RGB/depth camera pipeline and AprilTag
detector together using the currently selected camera settings. **Restart Sim**
restarts that combined scene; **Stop Sim** stops it. Start is disabled while
the simulation is running.

The AprilTags position selector uses the same shared court SVG renderer and
click/drag pose interaction as Lighting and NAV2. Click the venue floor to
set robot X/Y and drag from the selected point to set heading.

## Start

```bash
cd ~/scrobot_ws
git switch main
git pull --ff-only origin main
bash tools/labs/camera_lab/start.sh
```

Open **http://127.0.0.1:8769** and use **Start Sim** to test the selected
camera configuration and AprilTag detector together. **Restart Sim** restarts
the combined scene; **Stop Sim** stops it.

ROS 2 Jazzy, Gazebo Harmonic, `ros_gz_image`, `rclpy` and
`sensor_msgs` must already be installed. The runner sources
`/opt/ros/jazzy/setup.bash` and, if present, the workspace
`install/setup.bash`. A ROS package build is not required for this lab.

AprilTags pose placement and waypoint sweeps also require the Gazebo
Transport and Messages Python bindings:

```bash
sudo apt install python3-gz-transport13 python3-gz-msgs10
```

The lab uses ROS domain 82 and the isolated Gazebo partition
`scrobot_camera_lab_<uid>_82`. It starts headless by default. Do not run
concurrent Gazebo benchmarks while measuring CPU.

AprilTag pose placement runs through a small supervised
`gazebo_pose_worker.py` helper process. The helper is the only CAMERA
component that imports Gazebo's native Python Transport bindings; the HTTP
server communicates with it over a JSON-lines pipe. This isolates native
Transport crashes from the dashboard process. Helper diagnostics are written
to `evaluation_results/camera_lab/gazebo_pose_worker.log`. The HTTP server
also keeps YAML parsing and production-publication checks out of routine
status polling: it caches those checks until a source file's modification
time or size changes, while reporting any configuration errors separately.

The distance sweep chart groups samples by stationary waypoint and plots
2D ground-plane robot-position RMSE against the **true camera-to-tag range**.
The heading sweep chart plots heading RMSE against the **true robot heading**.
Each chart contains only its corresponding error metric; both use the
interpolated Gazebo waypoint trajectory as ground truth.

### Optional Gazebo desktop UI

The combined workspace has one **Open Gazebo UI / Close Gazebo UI** toggle
above the Camera and AprilTags controls. Start the combined simulation, then click **Open Gazebo UI**. It launches a separate, GUI-only process:

```bash
gz sim -g -v 3
```

The button launches the command from the same environment as the
existing `gz sim -s` server, including the matching `GZ_PARTITION`,
`GZ_IP`, and `GZ_SIM_RESOURCE_PATH`, so it attaches to the
**current running world**, not a second simulator.

In the Gazebo desktop 3D scene, use the normal orbit/pan/zoom controls
to explore the court geometry, tag mounting, lighting and robot proxy.
**Close Gazebo UI** terminates only this GUI process and does
**not** stop the server, image bridge, AprilTag detector or sweep.
Closing the main lab simulation automatically closes its GUI as well.
You can also close the desktop Gazebo window normally; the dashboard
then reflects the client process status.

This requires a graphical desktop (`DISPLAY` or `WAYLAND_DISPLAY`).
If the GUI exits without a window, expand **Gazebo UI diagnostics** in
the dashboard; the separate client log is also written to
`evaluation_results/camera_lab/gazebo_gui.log`.

**Performance:** Opening a 3D view increases GPU and sometimes CPU
rendering work. To compare true transport or detector FPS, close the
Gazebo GUI before running a benchmark. If it is closed, the headless
Gazebo server and camera sensors keep running.

## AprilTags Lab — appended to this same standalone dashboard

The **AprilTags Lab** controls are arranged below the Camera performance
cards in the same dashboard. This implementation does **not** import or
launch any code from the old `tools/perception_labs/` directory; the
camera throughput measurement and AprilTag detection are exercised together
in one combined runtime mode.

### Camera range, live view rate and publishing

Both Gazebo RGB and depth sensors in the independent Camera Lab now
have a **20 m far clipping plane**; the standalone camera near plane
remains 0.1 m. The main simulation's D435i RGB far clip was already
20 m and its depth far clip is now 20 m as well. These are **simulated
rendering limits**, not a claim of 20 m reliable depth accuracy for the
physical D435i. Changing the far clip can increase rendering cost.

Beside the live AprilTag camera image, the dashboard reports:
- **RGB input resolution and measured FPS:** actual incoming ROS Image
  width/height and wall-clock frame arrival rate (rolling three seconds)
- **JPEG preview resolution and FPS:** actual dimensions after downsizing
  to at most 960 px wide, and wall-clock overlay generation rate; the
  browser requests an updated preview at most twice per second
- **Detector throughput:** independently measured from detection-array
  output, not the preview rate

**Save AprilTags Lab YAML** stores the shared tag geometry, test pose/noise,
and four production localization/approach parameters at
`tools/labs/configs/labs/apriltags_lab.yaml`, without touching production.
**Publish saved AprilTags YAML** reads this saved YAML only, never unsaved
sliders. On confirmation, it updates:

1. `src/scrobot_localization/config/court_landmarks.yaml`:
   `tag_edge_size`, `tag_height`, computed `tag_mount_radius`,
   `tag_global_localizer.max_tag_distance`,
   `tag_global_localizer.relocalization_max_distance`,
   `tag_approach_controller.max_detection_distance`, and
   `tag_approach_controller.default_target_distance`.
   This updates both the generated main Gazebo tag model and the
   production localization/approach behavior.
2. `src/scrobot_perception/config/perception.yaml`:
   the `apriltag` detector's `size` and all four `tag.sizes`, so
   PnP pose estimation agrees with the rendered geometry.

The original YAML files are backed up under
`evaluation_results/camera_lab/tag_published_backups/<timestamp>/`.
Changes are written via temporary files and verified; if a later write
fails, previously modified files are restored from their backups.

**Important:** `perception.yaml` is shared by the main simulator and
the physical robot launch. Publishing therefore changes the real
AprilTag detector's assumed physical tag edge size as well. Use this
button for production only if the real printed tags match the size.
The lab's Gaussian **RGB pixel noise is not published**; it is a
test-only image effect, not a physical tag property.

Rebuild the main simulation and production detector and restart Gazebo
after publishing:

```bash
cd ~/scrobot_ws
colcon build --symlink-install --packages-up-to scrobot_bringup
source install/setup.bash
ros2 launch scrobot_bringup sim.launch.py
```

The four range/approach controls are independent of the 20 m Gazebo
rendering far clip. Their defaults preserve the existing production values:

| Parameter | Default | Effect |
|---|---:|---|
| `tag_global_localizer.max_tag_distance` | 10.0 m | Outer maximum range for global-localizer tag observations |
| `tag_global_localizer.relocalization_max_distance` | 10.0 m | Additional range gate while relocalization acquisition is active; cannot exceed `max_tag_distance` |
| `tag_approach_controller.max_detection_distance` | 10.0 m | Maximum tag range accepted by the tag-approach controller |
| `tag_approach_controller.default_target_distance` | 0.90 m | Default `base_link` stand-off target; cannot exceed the approach detection range |

The controls are saved with the AprilTags Lab YAML and only affect
production after the explicit Publish action. The lab validates the two
related limits before saving/publishing. Existing saved YAML without the
new keys remains compatible and receives the current defaults. The
20 m far clip remains a Gazebo rendering limit, not a guaranteed
AprilTag detection or localization range. Camera calibration publishing
continues to update `camera_calibration.yaml`; RGB noise and the lab test
robot pose are never published.

### Reset pose errors and update all AprilTags together

**Every successful robot relocation**, including each distance/heading sweep
step, creates a new AprilTag measurement epoch. The lab clears prior
translation/range/bearing/normal errors, detector counts, and the old
camera preview immediately. The observer also discards delayed detection
messages and TF poses belonging to image frames from the previous pose,
and waits briefly for the static camera to settle before collecting
new samples. During that interval, RMSE values display **—** instead
of retaining the old location's error.

**All four tags share one geometry**: the *Active tag edge* and *Tag
center height* sliders apply to IDs 0–3, regardless of the selected
target tag. Press **Apply geometry to all 4 tags** to regenerate the
four physical plates and set all four detector size parameters in
one operation. This restarts the isolated AprilTags scene (required
for Gazebo mesh updates), but preserves the configured camera, robot
X/Y/yaw, target selection and RGB noise. The scene's calculated pole
radius continues to prevent tag-plate intersection. Errors are reset
because the detector and court geometry have changed.

**Publish saved AprilTags YAML to main simulation** is a separate,
explicitly confirmed action. It publishes the shared tag edge, height,
mount radius, both global-localizer distance limits, the approach
controller's maximum detection distance and its default stand-off to
`court_landmarks.yaml`, plus all four detector tag sizes to
`perception.yaml`. Both production files are backed up and verified.
It does not publish the lab's simulated image noise or test robot pose.
Rebuild and restart the main simulation to regenerate the production tag
model and load the updated ROS parameters; the production detector YAML
is shared with the real robot, so printed tags must have the same edge
size.

### Robot placement and live camera overlay

- Set a robot pose with the **interactive overhead court** (click to
  set X/Y) plus numeric X/Y/yaw, or use **Face selected tag at 2 m**.
  Click **Place / rotate robot** to move the static camera rig through
  Gazebo's `/world/camera_lab/set_pose` service. The camera uses the
  calibrated SCROBOT mount and looks down 15 degrees.
  **Robot placement now extends outside the green court mat**, across the
  calibrated Lighting Lab venue floor. The limits are loaded directly from
  `tools/labs/configs/labs/lighting_lab.yaml`, independent of
  whether they have been published to the main simulation SDF. The lab
  regenerates the floor/walls using those dimensions and retains a 0.30 m
  outer margin for the robot proxy. With the current Lighting Lab
  clearances (X=2.8 m, Y=2.4 m per side), the floor is 21 × 12 m
  and robot-center limits are ±10.2 m in X and ±5.7 m in Y.
  The overhead GUI displays both the mat and its surrounding clearance.
  Restart the lab after changing Lighting Lab venue settings.
- Adjust the active AprilTag edge size (40–250 mm), height above court
  (120–1500 mm), or RGB Gaussian pixel-noise standard deviation
  (0–50 out of 255).
- **Apply geometry to all 4 tags** after changing size or height. This
  regenerates the four authentic 16h5 textures and OBJ meshes with
  `scrobot_simulation/scripts/generate_court_apriltags.py` using temporary
  lab YAML and restarts only the AprilTags test scene. Production
  landmarks, tag textures and localization parameters are **not** edited
  until the separate Publish button is explicitly confirmed.
- **Apply noise live** applies the Gaussian intensity noise to RGB frames
  before `apriltag_ros` receives them. The noise and JPEG preview run
  in `tag_monitor`; the detector's CPU and memory are measured
  **separately**.
- Observe the actual RGB image with detected corner boundaries and
  coordinate axes from AprilTag TF pose estimates, when TF is available.
  The JPEG preview is intentionally throttled; it is not used for the
  detection FPS meter.

The mounted plate includes a one-cell quiet border on every side, so
`plate_edge = active_tag_edge * 8/6`. On each net pole, the two
plate normals are separated by 90 degrees. To prevent those two
orthogonal plates from intersecting, the lab calculates the center-to-pole
mount radius automatically:

```text
mount_radius = max(plate_edge/2 + 0.010, pole_radius + 0.006)
pole_radius = 0.025 m
```

This leaves at least 10 mm tangential separation at the projected
plane intersection, also clearing the actual pole radius. The requested
height must also leave at least 8 mm clearance above the floor at the
bottom of the rendered plate. These dimensions are only used in the
**AprilTags Lab test world**.

### If RGB arrives but AprilTag detector messages stay at zero

An operating `apriltag_ros` node publishes a detection-array message for
**every synchronized image/CameraInfo pair**, even if the array is empty.
Zero **detector messages** with many received RGB frames is therefore a
camera pipeline / timestamp / QoS issue, **not** proof that the tags are
out of range.

The lab explicitly republishes **synchronized** RGB and CameraInfo to
`/camera_lab/tag/image_rect` and `/camera_lab/tag/camera_info`,
preserving an identical image timestamp for each pair. CameraInfo intrinsics
are copied from the bridged Gazebo color sensor, with a projection matrix
filled from K if the bridge supplies no valid P. The detector subscribes
to these matching camera-namespace topics, not raw unmatched CameraInfo.
RGB noise is applied only to the image before this paired publication.

Check the browser's pipeline health and these counters:
`RGB received`, `synchronized image/info pairs`, `image subscribers`,
`info subscribers`, and `detector messages`. In a new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/scrobot_ws/install/setup.bash
export ROS_DOMAIN_ID=82
ros2 node info /apriltag
ros2 topic info --verbose /camera_lab/tag/image_rect
ros2 topic info --verbose /camera_lab/tag/camera_info
ros2 topic info --verbose /camera_lab/detections
tail -n 60 ~/scrobot_ws/evaluation_results/camera_lab/detector.log
```

Expected: matching image and CameraInfo topic subscriptions, steadily
increasing synchronized pair and detector message counters. Only after
that should tag visibility, geometry, noise or detection range be assessed.
To rule out image quality, first use sigma=0 and the 2 m head-on preset.

### All-tag localization, detector metrics and ground truth

The lab starts the real `apriltag_ros/apriltag_node` configured for
tag family **16h5, IDs 0–3**, and the current active edge size. The detector
processes every synchronized RGB/CameraInfo frame and reports every configured
tag it recognizes. Detection success counts a frame as a hit when **at least
one** of IDs 0, 1, 2 or 3 is detected; the pose/sweep reference ID is not a
filter on localization.

For each detector frame, the monitor matches the detection-array timestamp
against TF transforms for `observed_tag_0` through `observed_tag_3`. It
accepts only transforms whose parent matches that exact RGB image's optical
frame. Each valid tag transform is converted into an independent world-frame
robot-pose candidate using that tag's known court pose and the calibrated
camera-to-robot extrinsics. The monitor waits briefly for the other TFs from
the same image, then performs robust same-frame fusion. It selects the
largest agreeing group using position and wrapped-heading gates; detector
decision margin and hamming count weight candidates within that group.
The weighted X/Y mean and circular weighted yaw mean reject a single
inconsistent tag estimate without averaging it into the robot pose.
**One image timestamp produces at most one fused robot pose sample.**
If only one tag is visible, that tag supplies the estimate.
This is same-frame multi-tag fusion; it does not average detections across
different images, run an EKF, or apply a temporal pose filter.

The live robot-pose RMSE uses only accepted fused samples from the **most
recent five seconds**. It is a rolling time window, not a count of the last
N samples and not an all-session average. After relocation, the accuracy
epoch resets and the monitor first observes its short settling interval.
Missing detections or invalid/mismatched TFs produce no pose sample and are
never treated as zero error.

The browser displays:

- Detection success percentage: processed detector frames containing any
  configured tag.
- Detector wall FPS and image-to-detection P50/P95 latency.
- Robot X, Y, XY-position and heading RMSE over the latest five seconds.
- Raw image, detector-message, tag-hit, accepted per-tag TF and fused
  robot-pose sample counters.
- The latest detected tag IDs and the tag TF/image-frame diagnostics.

The older tag-geometry diagnostics (3D translation, range, bearing and
plane-normal errors) remain comparisons of actual detector TFs against the
known geometry. A missed tag is **not** a zero-error measurement. Check both
detection success and pose accuracy when judging reliability. Color/depth
resolution and frame rate remain configurable in the shared Camera Lab
controls.

### Automated experiments

**Distance sweep:** choose target tag, minimum/maximum robot-base
distance, and path interpolation step (0.4–12.0 m). The robot visits
each generated distance along the selected tag's outward normal and
faces directly toward the tag, holding at every waypoint.

**Heading sweep:** choose a fixed robot-base distance (0.4–12.0 m),
minimum/maximum angle offsets, and angular interpolation step (within
±90°). The robot stays at the fixed location and visits each heading
offset in sequence. 0° means it faces the tag.

The interpolation step controls the number of stationary waypoints;
there is no fixed 45-point cap. Choose a **settling time per step**
(0.2–10 seconds). At each generated waypoint the robot is commanded to
the target pose, held stationary for that interval, and timestamp-matched
fused pose samples are collected before advancing to the next waypoint.
The dashboard estimates total time as:

`number of waypoints × settling time + inter-waypoint pose-command time
+ 0.6 s final frame-drain allowance`.

Pose-command time starts with a conservative one-second estimate and adapts
to the median of recent verified Gazebo pose-command durations. The estimate
and progress update as the sweep runs; actual time can still vary with
Gazebo scheduling and detector load. Both sweeps offer Cancel. The
plots display a robust-smoothed trend; brief detector dropouts do not
fragment the line, while longer periods without accepted pose samples
remain visible as gaps. Raw samples remain available from the Plotly
legend. Plot smoothing does not modify saved measurements or RMSE.

Completed sweeps are automatically saved to
`evaluation_results/camera_lab/tag_sweeps/apriltag_*.json`, preserving
the camera profile, tag geometry, noise, test poses, and all per-pose
metrics. No automatic changes are made to real robot pose or physical
AprilTag parameters.

**Dependencies in the ROS environment:** `apriltag_ros`,
`apriltag_msgs`, `tf2_msgs`, `ros_gz_bridge`, `ros_gz_image`,
`python3-opencv` with `cv2.aruco`, `numpy`, `yaml` and Gazebo
Harmonic. The first AprilTag launch generates textures with the same
utility used by the existing SCROBOT simulation model.

**Known limitation:** The simulation-independent regression suite checks
geometry, mode selection and wiring, but cannot verify an actual
Gazebo → ROS image/CameraInfo → AprilTag → TF live pipeline in CI.
Confirm this once with a static robot facing tag 0 at 2 m before
trusting the plotted accuracy, because camera optical-frame conventions
must be checked with the exact installed bridge/detector versions.

## D435i USB 3 available modes

These USB 3.1 mode combinations come from RealSense D400 Series datasheet
Table 4-2 (2024 revision):

[RealSense D400 Datasheet](https://realsenseai.com/wp-content/uploads/2024/10/Intel-RealSense-D400-Series-Datasheet-October-2024.pdf)

| RGB resolution | RGB FPS |
| --- | --- |
| 1920x1080 | 6, 15, 30 |
| 1280x720 | 6, 15, 30 |
| 960x540 | 6, 15, 30, 60 |
| 848x480 | 6, 15, 30, 60 |
| 640x480 | 6, 15, 30, 60 |
| 640x360 | 6, 15, 30, 60 |
| 424x240 | 6, 15, 30, 60 |
| 320x240 | 6, 30, 60 |
| 320x180 | 6, 30, 60 |

| Depth resolution | Depth FPS |
| --- | --- |
| 1280x720 | 6, 15, 30 |
| 848x480 | 6, 15, 30, 60, 90 |
| 640x480 | 6, 15, 30, 60, 90 |
| 640x360 | 6, 15, 30, 60, 90 |
| 480x270 | 6, 15, 30, 60, 90 |
| 424x240 | 6, 15, 30, 60, 90 |

These are **per-stream USB 3 modes**, not a guarantee every RGB and depth
pair can stream together at full FPS. USB 2 supports fewer options.
Check the exact physically connected D435i using
`rs-enumerate-devices` or RealSense Viewer. This lab tests simulated
Gazebo camera throughput; it does not drive a real D435i over USB.

## What is measured

The smallest pipeline is:

```text
Gazebo RGB/depth sensors -> ros_gz_image image_bridge
                        -> ROS Image (BEST_EFFORT, KEEP_LAST=1)
                        -> camera_lab/monitor.py
```

The monitor never decodes or saves image pixels. It reads the image message
timestamp, width, height, and raw data length.

- **Delivered image data speed (MB/s):** sum of raw ROS `Image.data`
  lengths in a 3-second wall-clock window, divided by the elapsed time.
  It excludes Gazebo internal transport, DDS framing, and any compression.
- **Wall FPS:** frames received per monotonic *real* second.
- **Sim FPS:** received frames per simulated second, using message timestamps.
  If Gazebo runs at 1.2x real time, a 50 Hz simulated stream can appear
  at about 60 wall FPS. QoS cannot generate new unique sensor frames.
- **CPU utilization:** Gazebo, image bridge and monitor each have a
  separate CPU reading, including descendant processes. 100% is one
  fully occupied logical CPU core; multithreaded processes may exceed 100%.
- **RAM:** resident memory per process group (shared pages may double-count).
- **Requested bandwidth estimate:** RGB8 is 3 bytes/pixel and simulated
  Gazebo depth 32FC1 is 4 bytes/pixel. The physical USB depth stream Z16
  is 2 bytes/pixel; these ROS transfer figures are **not USB bitrates**.

The browser displays only text and tables. There is no camera preview or
image encoding, avoiding extra CPU cost in the measurement process.

## Save results and simulation settings

**Save benchmark JSON** writes the current requested settings, observed rates,
CPU and RAM to `evaluation_results/camera_lab/benchmark_*.json`. At least
30 frames per enabled stream must have arrived, with matching dimensions.

**Save Camera Lab YAML** writes the chosen RGB/depth resolution and FPS
to `tools/labs/configs/labs/camera_lab.yaml`. It does not
change the production camera. **Publish saved Camera YAML** reads that
saved YAML only; after browser confirmation, it updates
`src/scrobot_simulation/config/camera_calibration.yaml`, preserving
the previous file in `evaluation_results/camera_lab/backups/`.
This does not implicitly publish recent unsaved slider values.

Use **Save benchmark JSON** independently for actual delivered
wall-clock FPS, sim FPS, MB/s and CPU results; performance measurements
remain separate from the saved camera configuration.

The main Gazebo `simulation.launch.py` loads this simulation-only YAML
after rebuilding or synchronizing the installed config. The physical D435i
hardware driver is not modified.

After changing the YAML:

```bash
cd ~/scrobot_ws
colcon build --symlink-install --packages-up-to scrobot_bringup
source install/setup.bash
ros2 launch scrobot_bringup sim.launch.py
```

**Verification caveat:** Offline regression tests check the mode table,
SDF/XML, endpoint contracts, and the camera configuration chain.
Actual Gazebo image throughput and CPU utilization require a live test on
your machine. We must confirm the Gazebo server and ROS image_bridge
start correctly there before trusting any benchmark.
