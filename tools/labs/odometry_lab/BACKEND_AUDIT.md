# ODOMETRY Backend Audit

## Scope

This audit covers the backend used by the documented launch command in `README.md`:

```bash
python3 ~/scrobot_ws/tools/labs/odometry_lab/server.py
```

The active request path is:

```text
server.py
  -> backend/http_api.py
      -> backend/runtime.py
          -> shared.lab_configs
          -> ROS adapter (ros_adapter.py)
          -> Gazebo / ROS 2 process
          -> YAML and recording files
```

The related recorder/analysis path was also reviewed: `monitor.py`,
`monitor_entry.py`, `run_lab.py`, `analyze.py`, and the shared
`experiment_results.py` / `http_responses.py` helpers. The legacy
`web_server.py` and its `gui.py` compatibility entry point were inspected
separately; they are not the backend launched by the README command.

## Findings and changes in this revision

| Priority | Finding | Resolution |
|---|---|---|
| Critical | The active HTTP handler rejected request bodies over 100 KB. The browser sent the complete batch, including every stored trajectory and error series, for a one-item Remove operation. This caused the reported `Invalid request size`. | Add/select/remove now use targeted JSON requests. The bulk compatibility endpoint has a 4 MiB cap and returns HTTP 413 with a size-specific error. |
| High | Small batch mutations returned the entire batch history, sending large result arrays back to the browser unnecessarily. | Targeted add/select/remove responses now contain only their result metadata. The active status response no longer duplicates batch results inside both `pipeline_batch` and `batch_run`. |
| High | Settings, pipeline and batch methods could mutate in-memory state before persistence completed. A disk/YAML error could leave memory inconsistent with the saved configuration. | Settings and pipeline values are committed after persistence. Batch mutations validate first, persist under the runtime lock, and roll back the in-memory batch if saving fails. |
| High | A server shutdown could overlap a batch worker or a restart and allow a worker to launch Gazebo while the server was closing. | Added a closing state, restart/start and state-mutation guards, serialized process transitions, and batch-worker drain on shutdown. Failed process/GUI/bridge shutdown retains its process or bridge handle and reports incomplete cleanup rather than discarding ownership. |
| High | Non-finite ROS sensor values could reach metric calculations or strict JSON serialization. | The live ROS adapter, passive monitor, core metric functions and offline CSV reader reject NaN/Infinity samples before recording or analysis. |
| High | ODOMETRY generated motion commands without the same physical wheel speed and acceleration limits used by NAV2. | Added `tools/labs/shared/drive_limits.py`, which derives wheel geometry from the URDF and is shared by NAV2 and ODOMETRY. Robot commands are curvature-preserving speed-scaled, then left/right wheel acceleration-limited in simulation time at 100 Hz. The ideal reference generator is now separate and never calls the limiter. |
| Critical | The ideal reference was integrated from the output of the same physical wheel limiter used by the robot. This rounded square corners and let the reference inherit command-shaping effects that should be measured. | Replaced it with an independent time-indexed reference generator. Square geometry is four exact 0.5 m sides with zero-translation 90-degree turns; its command schedule stops before each corner. Figure-eight geometry is a closed analytic Gerono curve with forward-only curvature-derived commands. The ideal reference is never passed through `WheelCommandLimiter`. |
| High | Results only reported estimator-versus-Gazebo error, so physical deviation from the ideal path was mixed into the odometry assessment or invisible. | Analysis now reports physical tracking deviation (Gazebo ground truth versus ideal reference) separately from estimator accuracy (filtered odometry versus Gazebo ground truth). Both groups include position, yaw, linear-velocity and angular-velocity RMSE/ISE and time-series data. Batch rows rank estimator accuracy and display physical position/yaw deviation separately. |
| Critical | The ROS bridge survives managed Gazebo restarts. Clearing the cached clock and then allowing the timer to accept a sample from the old clock epoch could turn the expected new-world rewind into an experiment abort ("Gazebo clock reset"). | Added an explicit clock-epoch handshake: capture the old epoch before stopping Gazebo, hold commands and block readiness while the process is stopped, acknowledge the replacement process launch, then accept the new clock epoch. Unexpected backward jumps after that handshake still abort. Batch readiness then requires fresh wheel, ground-truth and EKF streams. |
| Critical | The persistent ROS driver published a zero Twist every 10 ms during the expected clock-reset wait and while `diff_drive_controller` was lifecycle-inactive. The controller rejects every message and floods Gazebo logs with "Can't accept new commands. subscriber is inactive". | The driver now publishes nothing during the clock handshake or whenever `controller_manager/list_controllers` does not report `diff_drive_controller` active. Readiness and experiment start require the active controller state. The service is polled asynchronously so the 100 Hz timer never blocks. If the controller becomes inactive during a run, the run aborts without publishing into its inactive subscription. |
| Critical | When the published Mobility motor model is `first_order`, ODOMETRY sends targets to `/cmd_vel_motor_target`, but the separate `sim_motor_response` process is the actual publisher to `/diff_drive_controller/cmd_vel`. Its 100 Hz timer continued publishing filtered zero commands while the controller was inactive, bypassing the ODOMETRY driver's publisher gate. | Added an opt-in `gate_controller_active` parameter to `sim_motor_response`. ODOMETRY enables it; the process polls `/controller_manager/list_controllers` asynchronously and publishes nothing until `diff_drive_controller` is active. On deactivation it clears its wheel state, discards the target and stops publishing. The default remains disabled to preserve Mobility/other lab behavior. |
| High | The EKF had no explicit initial x/y/yaw matching the robot's known spawn pose, while independent path re-zeroing could hide an incorrect initial estimate. | Define one validated `ODOMETRY_INITIAL_POSE` shared by the Gazebo spawn arguments and the generated 15-element `robot_localization.initial_state`. Compare EKF and ground truth in the same Gazebo initial-pose frame; do not independently re-zero the EKF. Late startup is handled by interpolating the first common timestamp without discarding initial pose error. |
| Medium | The Experiment view exposed independent linear/yaw sliders despite the requested repeatable profile comparison; Results did not keep the Plotly plotting domain square and the comparison table was nested in the two-column grid. | Replaced motion sliders with a profile dropdown and fixed 0.40 m/s / 2.00 rad/s nominal targets. Profile commands derive their segment velocities from these targets and are passed through the shared curvature/acceleration limiter. Results now use a 50/50 split, a square trajectory plotting domain, four equal-height metric cards alongside it, and a separate full-width configuration-comparison row. |
| Medium | The offline monitor retained every timing sample in memory for the lifetime of a run. | Replaced the unbounded timing-row list with constant-memory cumulative counters and Welford variance statistics. The live stream meters and ROS history/run buffers remain bounded. |
| High | A failed recording write could leave a partially populated final recording folder. | Recording files are written into a staging directory and made visible with one directory rename only after every file is written successfully. Failed writes remove the staging directory. |
| High | Published calibration was replaced before its staged YAML had been reloaded and validated. | The staged calibration is parsed and validated before replacement. A concurrent modification check prevents overwriting a file changed since the initial read; the backup is written and flushed before the atomic replace. |
| Medium | The active local HTTP service relied on loopback binding but did not validate the Host/Origin headers or request media type. | Requests must use a local Host and same-origin HTTP Origin when present. POST requests must use JSON; request bodies must decode to a JSON object with a valid declared length. Malformed saved YAML is returned as a controlled HTTP error instead of dropping the request thread. |
| High | The launch command accepted ROS domain 0 (the physical-robot domain), and managed sessions inherited an arbitrary Gazebo partition from the shell. | Domain 0 is rejected; domain 77 is reserved for Mobility Lab unless explicitly attaching. Managed ODOMETRY sessions set a fresh per-session `GZ_PARTITION`. |

### Batch API contract

The normal UI uses these small request bodies:

- `POST /api/pipeline/batch/add`: `{"config": {...}}`
- `POST /api/pipeline/batch/select`: `{"config_id": "...", "selected": true}`
- `POST /api/pipeline/batch/remove`: `{"config_id": "..."}`

Removal deletes the saved configuration and its associated result records in the same validated YAML update. The legacy bulk `POST /api/pipeline/batch` route remains available for compatibility, but the UI no longer uses it for ordinary add/select/remove actions.

## Remaining risks and follow-up work

1. **Two HTTP implementations remain.** The documented `server.py` entry point imports the tested `backend/http_api.py`; `gui.py` still delegates to the older `web_server.py` / `LabService` implementation. The older implementation has a different API and its own 128 KB body limit. The two paths should be consolidated or the legacy launcher explicitly retired after compatibility is confirmed. The reported error text in this issue comes from the active backend's former 100 KB check.
2. **Configuration load uses GET.** `GET /api/config/load` restores saved settings and updates runtime state. This is a state-changing operation and should become POST in a follow-up UI/API contract change.
3. **Status polling performs filesystem reads.** Each status request re-reads and validates the saved ODOMETRY/MOBILITY YAML and published calibration, in addition to reading log tails. This is acceptable for the current local lab but should be cached or versioned if polling frequency or batch history grows.
4. **Legacy recorder validation is less strict.** The `run_lab.py` / `monitor.py` path validates selected rates and stress limits, but does not use the active backend's complete settings/pipeline validators. If this standalone legacy CLI remains supported, it should get a dedicated schema validator and tests for its hardware, topic, motion and QoS sections.
5. **Live ROS/Gazebo integration is not established by offline CI.** The automated suite validates transport, persistence, analysis and UI contracts. A local run should still exercise start/stop/restart, one complete multi-configuration batch, cancellation during a batch, and shutdown during startup on the ROS 2 Jazzy/Gazebo host.

## Regression coverage added

The ODOMETRY tests now cover:
- a saved batch larger than the old 100 KB HTTP threshold, followed by targeted removal and result cleanup;
- add/select/remove persistence, and rollback when YAML saving fails;
- large JSON body acceptance, global body-limit rejection, object-only JSON, localhost Host checks, JSON Content-Type, and the targeted remove route;
- non-finite odometry and offline CSV samples;
- constant-memory timing statistics;
- atomic calibration failure behavior and recording staging cleanup;
- restart/stop and mutation guards during shutdown, including retained ownership when a process refuses to exit;
- malformed YAML HTTP error handling;
- ROS domain and Gazebo partition isolation at launch;
- expected Gazebo /clock epoch rewind across sequential managed batch restarts, with unexpected runtime clock resets still rejected;
- exact shared x/y/yaw initial pose applied to robot spawn and EKF initial_state;
- shared URDF wheel speed/acceleration envelopes, curvature-preserving scaling and independent wheel ramps;
- exact square and analytic Gerono reference geometry, acceleration-aware stop-spin-go square commands, and forward-only curvature-based figure-eight commands;
- first-shared-sample comparison in a common Gazebo initial-pose frame, preserving EKF startup offset, including delayed EKF startup;
- physical ground-truth-versus-reference errors kept separate from filtered-estimator-versus-ground-truth errors in metrics, recordings, YAML batch summaries and per-configuration chart traces;
- legacy limiter-shaped batch results are retained but excluded by the `ideal-reference-v1` comparison-model marker until the configurations are rerun;
- 50/50 Results layout, square Plotly trajectory domain, equal-height metric stack, full-width comparison row and dropdown-only profile control;

No production controller configuration is changed by the batch API. Publishing remains a separate, explicit operation that writes only the simulation calibration file and creates a timestamped backup.
