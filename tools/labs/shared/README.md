# Shared lab infrastructure

- `lab_configs.py` — canonical lab YAML registry, validation-aware
  atomic read/save and fallback for old saved paths. YAMLs are under
  `tools/labs/configs/labs/`.
- `log_text.py` — normalize CR progress output and strip terminal control bytes from browser log tails,
  leaving original log files unchanged.
- `processes.py` — owned process-group status, interrupt and SIGINT/TERM/KILL shutdown escalation. Callers must launch owned groups with `start_new_session=True`; attached processes must never be passed to the stop helper.
- `python_env.py` — canonical child-process environment builder. It preserves the sourced ROS/workspace environment, prepends `tools/labs` and the repository root to `PYTHONPATH`, and applies lab-owned ROS/Gazebo overrides without mutating the parent process.
- `runtime_status.py` — common additive runtime envelope for owned and attached lab sessions: lifecycle state, start time/elapsed time, process PID/exit code/ownership, named required and optional readiness checks, error text, and log reference. Each lab owns its probes; experiment state and metrics remain lab-specific.
- `http_responses.py` — shared bytes/JSON response serialization, content-length and no-store headers, browser MIME/security headers, and safe client-disconnect handling. Lab handlers retain responsibility for routes, request validation, authentication/local-host checks and domain error codes.
- `process_metrics.py` and `gpu_metrics.py` — reusable scoped CPU/RAM and GPU samplers. Their reported scope and missing-data semantics must remain explicit.
- `experiment_results.py` — additive common run metadata and atomic JSON result writes; domain-specific metrics and result layouts remain owned by each lab.

Individual labs import these shared modules directly.

## Backend runtime contract

Runtime-owning services expose the common object as `runtime_contract`.
The envelope uses `state` values `stopped`, `starting`, `ready`,
`degraded`, or `failed`; `process` describes ownership and exit state;
`readiness.checks` names required and optional probes; and `error` /
`log_ref` provide diagnostic context. The Hub's HTTP bind; Lighting and Camera's image/world streams; Mobility
and Odometry's managed or attached Gazebo server; YOLO's camera stream; Mesh's
world statistics; Performance's monitor observer; and Navigation's map,
health and monitor reports remain lab-owned probes. Mission's existing
`runtime` response and each lab's legacy top-level fields are retained for
API compatibility.

Readiness is not inferred from process liveness when a lab declares required
domain checks. Attached sessions use `managed=False` and must report at
least one explicit external readiness probe before they can be considered
ready. Optional telemetry (such as Mission's clock telemetry, optional camera
previews, and Mesh's optional Gazebo transport binding) is visible but does
not block readiness.

All current process-owning lab runtimes—Hub, Mission, Lighting, Camera,
Mobility, Odometry, YOLO, Mesh, Performance, Nav2 Planner, Tracker and
Integration—expose `runtime_contract`. Each keeps its experiment state,
sampling, and domain-specific status fields. Child-process Python/ROS setup
uses `lab_python_environment`; process groups are stopped through the shared
owned-process helper.


- `sim_speed.py` — shared RTF caps; the Planner, Tracker and Integration aliases use one Nav2 setting.
- `lab_ui.py` — optional Gazebo GUI lifecycle and bounded, cleaned log tails.
- `lab_configs.py` now also registers `nav2_integration` for an atomic, validated saved YAML.


## Frontend source of truth

The shared lab frontend is defined in
[`../docs/FRONTEND.md`](../docs/FRONTEND.md). Its canonical shell is one
`.sc-shell` containing an optional sidebar and exactly one
`main.sc-content`. The action-group sequence, button inventory and fixed
status-divider geometry are specified in
[`../docs/ACTION_BAR.md`](../docs/ACTION_BAR.md); message ownership,
Infrastructure presentation, masthead badges and notification treatments are
specified in [`../docs/MESSAGE_SYSTEM.md`](../docs/MESSAGE_SYSTEM.md).
Shared theme tokens live in `lab_theme.css`;
cross-lab component styling lives in `lab_components.css`; shared browser
behavior lives in `lab_components.js`; `lab_layout.js` is only a legacy
markup adapter pending full shell normalization.

Do not introduce a new generic `.content` or `.shell` wrapper, duplicate
shared component CSS in a lab stylesheet, or make the Hub an exception to the
single-main contract. Lab-owned CSS should describe domain-specific layout
and visualization geometry only.

## Shared message presentation

`lab_components.js` and `lab_components.css` own the common message
presentation. The message-system prototype is opt-in through
`body[data-sc-message-prototype="shared"]`; do not enable it for a lab until
that lab has a domain-owned adapter and tests.

The shared API is:

- `SCROBOT.setInfrastructureMessage(key, message, severity)`
- `SCROBOT.clearInfrastructureMessage(key)`
- `SCROBOT.notify(message, severity, options)`
- `SCROBOT.reportConnection(kind, message)`

Infrastructure messages are keyed persistent conditions. Repeated polling updates
the same key; recovery clears it. Notifications are one-shot user feedback.
Connection state is separate from simulation and subsystem readiness. The shared
component does not poll ROS, Gazebo or lab APIs and does not own experiment state.
Each lab maps its existing status snapshot into these presentation APIs.

MESH is the concrete reference for the standalone runtime adapter pattern:
`renderMeshInfrastructure()` publishes a keyed Infrastructure condition,
`renderMeshExperimentStatus()` writes the two-line action-bar status, and
`meshNotify()` delegates action feedback to `SCROBOT.notify()`. Camera and YOLO
follow this ownership model. Lighting remains the visual baseline for the shared
Infrastructure panel and notice presentation; see
[`MESSAGE_SYSTEM.md`](../docs/MESSAGE_SYSTEM.md) for the routing matrix and
migration requirements.

Lighting Lab is the approved reference adapter and visual baseline; see
[`MESSAGE_SYSTEM.md`](../docs/MESSAGE_SYSTEM.md) for its ownership map and
the required migration sequence.
