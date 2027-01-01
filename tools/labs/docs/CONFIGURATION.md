# SCROBOT Lab YAML architecture

Every active calibration lab owns one **saved lab YAML**. Lab YAML files live in `tools/labs/configs/labs/` and are
working calibration records; the **normal simulation** has separate production
SDF/ROS YAMLs. A lab's Save button only writes its own YAML. A lab's Publish
button copies the **saved, validated YAML values** into the specific production
configuration(s), with backups where applicable.

Lab YAMLs live together so other labs can read them without copying values
into their own YAML or having to publish to main simulation first.

| Lab | Persistent saved YAML | Production publication |
| --- | --- | --- |
| Lighting | `tools/labs/configs/labs/lighting_lab.yaml` | `src/scrobot_simulation/worlds/badminton_court.sdf` (lights, colors, venue) |
| Camera | `tools/labs/configs/labs/camera_lab.yaml` | `src/scrobot_simulation/config/camera_calibration.yaml` |
| AprilTags | `tools/labs/configs/labs/apriltags_lab.yaml` | `src/scrobot_localization/config/court_landmarks.yaml` and `src/scrobot_perception/config/perception.yaml` |
| Mobility | `tools/labs/configs/labs/mobility_lab.yaml` | `src/scrobot_simulation/config/mobility_calibration.yaml` |
| Odometry | `tools/labs/configs/labs/odometry_lab.yaml` | `src/scrobot_simulation/config/odometry_calibration.yaml` |
| YOLO | `tools/labs/configs/labs/yolo_lab.yaml` | Explicit Publish copies the selected .pt checkpoint to evaluation_results/yolo_lab/production/shuttle_yolo.pt and updates src/scrobot_perception/config/yolo_shuttle_detector.yaml (with rollback backups) |
| Nav2 | `tools/labs/configs/labs/nav2_lab.yaml` (planner), `tools/labs/configs/labs/nav2_scene.yaml` (scene) | Confirmed Planner Publish updates only `planner_server` in production Nav2 YAML; scene and Integration do not publish; see ownership clarification below |
| Mesh | `tools/labs/configs/labs/mesh_lab.yaml` | No production publication; inspects existing robot/shuttle geometry and consumes saved Lighting YAML |
| Performance | `tools/labs/configs/labs/performance_lab.yaml` | No production publication; benchmarks the actual full-stack launch with copied RTF-capped court and snapshots published + saved calibration |

| Mission | `tools/labs/configs/labs/mission_lab.yaml` | No production publication; evaluates published production configuration |

## Rules

1. **Save first, publish second.** Publishing does not pick up unsaved slider
   changes, live ROS observations, or temporary session JSON. The lab YAML
   is the explicit handoff. Saving doesn't write to production.
2. **Read another lab's YAML, not its publication.** Camera-only and AprilTags
   worlds load the saved Lighting Lab YAML, using exactly the Lighting Lab's
   array placement, shadow allocation, HSV materials and venue clearances.
   AprilTags additionally imports the selected Camera Lab configuration on
   dashboard initialization, then maintains its own independent tag geometry
   YAML. The AprilTags Lab world is regenerated on restart.
3. **Freeze a run's inputs.** Camera / AprilTags take a Lighting YAML snapshot
   when creating the Gazebo world. If Lighting Lab is saved again during
   a run, the current scene remains unchanged; restart to pick up changes.
   The dashboard shows that the shared YAML has changed since startup.
4. **Validation on both ends.** The producer validates before saving, and
   each consumer validates before reading or publishing.
5. **One writer per calibration.** Camera owns RGB/depth settings, AprilTags
   owns common tag sizes/pose test config, Lighting owns court appearance,
   Mobility owns contact/motor calibration, and Odometry owns sensor rates.
   No lab should change another lab's YAML just because it reads it.
6. **Published simulation settings apply only after restart** (and rebuild
   when ROS installed configurations or generated tag meshes require it).
   Camera and Mobility publications do not alter real hardware settings;
   the production AprilTags detector configuration is shared with physical
   operation, so only publish sizes matching real printed tags.
7. **YOLO consumes CAMERA Lab configuration read-only.** CAMERA Lab alone
   owns and writes the shared `camera_lab.yaml`; YOLO reads its saved D435i
   RGB/depth modes when creating the inspection and dataset worlds. YOLO's
   independent `yolo_lab.yaml` records all YOLO-owned settings across
   Scene, Dataset, Training, Validation and Live inference. One persistent
   action-bar group provides Load YAML, Save YAML, the model selector and
   explicit Publish on every tab. Save writes the complete set of YOLO
   controls to that one validated file; workflow launch actions may merge
   their stage-specific current values into the same file while preserving
   other stages. Its four tabs provide a shuttle inspection scene,
   synchronized Gazebo dataset collection, automatic label QA, Ultralytics
   training, and A/B validation/live comparison. These stages reuse the saved
   Lighting YAML. Model checkpoints and datasets are local artifacts; the lab
   **deploys weights only after an explicit Publish action**. Publish copies the selected checkpoint to a stable machine-local production path, updates the production detector YAML, creates rollback backups, and verifies the checkpoint SHA-256 hash. Rebuild the ROS workspace and restart the main simulation before it loads the new model. Explicit model_path launch arguments or the SCROBOT_YOLO_MODEL environment variable override the published YAML path.
8. **Legacy settings migration.** Mobility and Odometry continue reading
   their older `evaluation_results/<lab>/settings.json` as a fallback when
   no new YAML has been saved. Live edits may continue to update that
   temporary JSON draft, but publication now **requires** the explicit
   `Save <Lab> YAML` action. Once YAML exists, it wins on the next launch.
9. **Performance authority:** The full-stack Performance Lab uses the **published** production camera/physics/odometry settings and production world, while recording saved lab YAML checksums. Speed capping only modifies an isolated copied world; it never silently publishes unvalidated draft calibration.
10. **Shared library:** `tools/labs/shared/lab_configs.py` is the one path registry and
   YAML reader/writer used for the modern labs. Lighting Lab retains its
   historic unwrapped `lights/colors/venue` YAML schema for compatibility;
   other lab YAMLs use `schema_version: 1`, `lab: <id>`, and `settings:`.

The Mesh Lab reads a validated snapshot of the saved Lighting YAML at startup,
generates a temporary court world and never publishes geometry or settings to production.
Its saved YAML contains inspection preferences, not mesh edits.

## Concrete workflow

1. Run **Lighting Lab** and adjust your light array, floor/wall/court color,
   shadow count and venue clearance. Press **Update lab config YAML**. This
   does not yet publish to the main court.
2. Run **Camera Lab**. Start the scene: it automatically pulls the Lighting
   Lab YAML. Select RGB/depth resolution/FPS, press **Save Camera Lab YAML**.
3. Switch to **AprilTags Lab**. Its camera controls load the saved Camera Lab
   YAML; Gazebo lighting and court appearance load the saved Lighting Lab
   YAML. Set common tag edge and height, press **Apply geometry to all
   4 tags**, then **Save AprilTags Lab YAML**.
4. Use the labs' **Publish saved ... YAML** buttons when you want to transfer
   each calibrated domain into the main simulation. You can publish Lighting,
   Camera, and AprilTags independently and in any order because they own
   non-overlapping production fields.
5. Mobility and Odometry follow the same separate Save/Publish process.
   Odometry can read Mobility Lab's saved YAML for provenance, but its
   current Gazebo launcher still consumes **published** mobility actuation:
   publish Mobility and restart that simulation before comparing odometry
   under a changed motor model.

## Not part of this new authority chain

`tools/perception_labs/` is the **older Perception Labs v3** implementation,
retained for historical comparison. It has a legacy camera benchmark
publication flow and does not own the modern Camera/AprilTags saved YAML.
Use `tools/labs/camera_lab/` for RGB, AprilTags and tag publication. Do not run
the legacy Perception Labs publisher alongside the modern camera workflow.

The ROS debug/scenario launch files in `src/scrobot_scenarios/` are test
harnesses (not independent calibrated lab dashboards); they consume main
simulation configuration only. The `tools/real_comparison/` session
evaluation scripts likewise do not own calibration YAML.

The old `src/scrobot_simulation/config/*_lab.yaml` location is deprecated. On
upgraded checkouts, saved lab YAMLs are tracked in `tools/labs/configs/labs/`.
Missing Mobility/Odometry saved YAMLs are created on first save. The shared
registry supports reading older files when a new file has not yet been saved.
Production YAMLs (`camera_calibration.yaml`, `mobility_calibration.yaml`,
`odometry_calibration.yaml`, and `shuttle_spawn.yaml`) stay in `src/`.

## December 2026 Nav2 lab ownership clarification

- `nav2_lab.yaml`: Planner tuning, with a separate confirmed Publish action that updates only `planner_server` in `src/scrobot_navigation/config/nav2_params.yaml` on the checked-out branch. This is the current Planner publication boundary.
- `nav2_scene.yaml`: the Planner's virtual scene; never published.
- `tracking_lab.yaml`: saved RPP/SMC controller tuning; consumed by Tracker and Integration as the shared source of truth. Not automatically published.
- `nav2_integration.yaml`: Integration cases, shared poses, disturbance and stopping thresholds. Written through the shared atomic lab YAML registry; no production publish.
- `simulation_speed.yaml`: lab-only caps. Planner, Tracker and Integration share `nav2` as the canonical speed key; older `tracking` is retained for compatibility. This file does not change sensor simulated-Hz targets.

Legacy Perception Labs v3 is not present in the current branch. Do not restore it during cleanup. Keep checked-in controller and planner tuning unchanged when reconciling the divergent `real-comparison` branch.
