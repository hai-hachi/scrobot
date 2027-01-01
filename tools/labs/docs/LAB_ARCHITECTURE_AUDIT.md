# SCROBOT Labs Architecture Audit

**Snapshot:** `feature/mission-lab-case-a-foundation`, 22 December 2026  
**Scope:** `tools/labs/`, its documentation and test workflows.  
**Excluded:** production ROS packages under `src/`, Full Run, robot hardware behavior.

This is a source-level audit of the feature branch, not a claim that every
simulation has passed live acceptance. The Lab Hub catalog and the checked-in
source tree are treated as the inventory authorities. Runtime claims are
qualified by the available test level.

## Executive assessment

The labs are not an unstructured collection of unrelated dashboards. There
are already substantial shared foundations: a canonical Hub catalog, exclusive
Hub-managed sessions, a saved-YAML registry, shared process termination,
process metrics, reusable browser assets, shared frontend rules, and a
read-only result index.

The actual problem is **partial adoption and inconsistent contracts**:

1. The Hub and individual labs have different session and experiment state
   models. Every lab has a status endpoint, but the payloads are not one
   common infrastructure/experiment/evaluation model.
2. Process shutdown had several local implementations with slightly different
   escalation behavior. This audit starts consolidating those call sites onto
   `shared.processes.stop_process`.
3. Result metadata is shared by several labs, but the metadata envelope is
   still minimal and some workflows retain independent record formats.
4. The saved-YAML ownership rules are much more consistent than the runtime
   API and results contracts.
5. The frontend has an authoritative standard and regression checks, but
   compatibility markup and adapters remain.
6. Server boot, browser layout and live runtime checks exist, but they prove
   different things and must not be described as one level of acceptance.

The correct direction is incremental migration behind compatibility
adapters—not a repository-wide rewrite.

## 1. Inventory and ownership

The current Hub catalog defines **nine independent backend sessions**. Nav2's
Planner, Tracker and Integration are three pages/workflows under one Nav2
server and one session entry. The Hub is a separate manager, not a tenth
experiment backend.

| Hub entry | Port | Pages/workflows | Configuration ownership |
|---|---:|---|---|
| Lighting | 8765 | Scene, Lighting, Rendering | `lighting` |
| Mesh | 8771 | Geometry, Lighting, Benchmark | `mesh`; reads Lighting |
| Performance | 8774 | Overview, Clock, Profiler, Results | `performance` |
| Mobility | 8766 | Experiment, Calibration, Results | `mobility` |
| Odometry | 8767 | Experiment, Sensors, Analysis | `odometry`; reads Mobility |
| Camera & AprilTags | 8769 | Camera, AprilTags | `camera`, `apriltags`; reads Lighting |
| YOLO | 8770 | Camera, Scene, Dataset, Training, Compare | `yolo`; reads Camera and Lighting |
| Nav2 | 8772 | Planner, Tracker, Integration | `nav2`, `tracking`, `nav2_integration`; consumes upstream lab calibrations |
| Mission | 8775 | Setup, Live Run, Results | `mission`; evaluates the production stack in an isolated session |

The Hub listens on port 8760. It starts the selected lab on demand, keeps at
most one Hub-managed lab session active, and does not silently attach to or
terminate an unrelated process occupying a lab port. A lab can also be
started directly through its standalone `server.py` entrypoint.

### Configuration dependency graph

The following are documented data/configuration relationships, not a claim
that every dependency is automatically enforced by a workflow:

- **Lighting → Mesh, Camera/AprilTags, YOLO, Nav2:** consumers read the saved
  court appearance/venue calibration rather than reading another lab's
  unsaved browser state.
- **Camera → AprilTags and YOLO:** detector and image workflows share the
  saved camera calibration where documented.
- **Mobility → Odometry → Nav2:** drivetrain calibration informs odometry;
  odometry and drivetrain settings are among Nav2's consumed calibration
  inputs.
- **Nav2 → Mission:** Mission uses the production navigation/localization
  stack and evaluates the resulting behavior. It does not replace the
  Planner or Tracker experiment.
- **Performance** is an overlay benchmark of the full stack, not the final
  step in a strictly linear calibration dependency chain.

YOLO training data/model artifacts are separate from calibration YAML. A
trained checkpoint is not automatically deployed to the production robot.

## 2. Directory and module structure

Most standalone labs now have a recognizable entrypoint and backend package:

- `server.py`: CLI entrypoint and HTTP server construction.
- `backend/runtime.py`: runtime/session state and orchestration.
- `backend/http_api.py`: HTTP routing for the migrated labs.
- `web/`: canonical dashboard assets.
- Domain modules and tests remain at the lab root or in domain subdirectories.

This is a useful migration shape, but it is not yet uniform:

| Area | Current structure | Remaining inconsistency |
|---|---|---|
| Camera, Lighting, Mesh, Mobility, Odometry, Performance, YOLO | Root domain modules plus `backend/runtime.py` and `backend/http_api.py` | Some domain logic and monitoring are still imported from root-level modules |
| Mission | `backend/runtime.py`, `backend/trial_runner.py`, etc.; HTTP handler remains at lab root | HTTP transport has not moved into `backend/` |
| Nav2 | Planner has a nested backend; Tracker uses `service.py`/runner modules; Integration has its own service/runtime modules | It is a multi-workflow subsystem, not the same shape as a single-page lab |
| Lab Hub | Catalog, runtime, profiles, provenance, runs and backend service are separated | Hub lifecycle is intentionally distinct from a lab's experiment lifecycle |
| Shared | Frontend assets, YAML registry, process utilities, monitoring and result helpers | Adoption differs by backend |

The root-level domain modules and compatibility entrypoints should not be
moved or deleted merely to make folder trees look identical. Before relocating
a module, verify package imports, direct CLI use, tests, asset routes and
historical result readers.

## 3. Shared infrastructure: current state

| Concern | Existing source of truth | Audit finding |
|---|---|---|
| Lab discovery | `lab_hub/catalog.py` | Canonical nine-session catalog; keep page/workflow grouping here |
| Hub session ownership | `lab_hub/runtime.py` | Exclusive Hub-managed session; standalone entrypoints remain supported |
| Saved lab YAML | `shared/lab_configs.py` | Central 12-key registry, validation-aware reads and atomic saves |
| Simulation speed | `shared/sim_speed.py` | Shared lab-only RTF cap storage; Nav2 aliases are intentional |
| Process shutdown | `shared/processes.py` | Common owned-process-group escalation helper; call-site migration is now applied on this branch |
| CPU/RAM sampling | `shared/process_metrics.py` and lab samplers | Reusable sampler exists, but not every lab exposes identical metrics or scopes |
| GPU sampling | `shared/gpu_metrics.py` | Shared NVIDIA/DRM helper where adopted; GPU scope remains explicitly qualified |
| Browser shell/components | `shared/lab_theme.css`, `lab_components.css/js`, `lab_layout.js` | Common source exists; generated/canonical page use and legacy adapter remain migration concerns |
| Browser asset routing | `shared/browser_assets.py`, `shared/web_assets.py` | Reused by Hub and newer standalone pages |
| Experiment metadata | `shared/experiment_results.py` | Atomic JSON writer and small common metadata header; not yet a complete run schema |
| Result discovery | `lab_hub/runs.py` | Read-only index; owning labs remain authoritative for metric meaning |

### Process lifecycle

Before this audit's code changes, Mesh, Mobility, Odometry, Performance,
the Hub and Nav2 had local process-group shutdown sequences. They were broadly
similar but had different timeouts and escalation details.

The active runtime managers now use
`tools/labs/shared/processes.py:stop_process` for owned subprocess groups:
Camera, Lighting, Mesh, Mobility, Odometry, Performance, YOLO, Mission,
Nav2 Planner, Nav2 Tracker and the Lab Hub.

The helper sends SIGINT first so normal shutdown handlers can run, then
escalates to SIGTERM and SIGKILL using caller-specific timeouts. It only
accepts processes launched in an owned process group
(`start_new_session=True`). It does **not** claim that all descendants have
exited merely because the group leader exited. Nav2 Tracker therefore retains
an additional ROS-domain/Gazebo-partition cleanup pass for orphaned
Gazebo/controller descendants; that domain cleanup is not redundant.

A central regression test now checks adoption by every managed runtime and
protects the Nav2 Tracker descendant-cleanup path.

### Configuration ownership

The lab YAML registry currently contains 12 logical keys:
`lighting`, `camera`, `apriltags`, `mobility`, `odometry`, `yolo`,
`nav2`, `tracking`, `nav2_integration`, `mesh`, `performance` and
`mission`.

The standard format is versioned (`schema_version: 1`, `lab`, `settings`).
Lighting retains its historical top-level `lights/colors/venue` format for
compatibility. The writer validates before saving; consumers validate again
when reading. Save remains separate from confirmed production publication.
YOLO weights, datasets, and large generated artifacts are not lab YAML.

## 4. API and lifecycle contract gaps

All individual lab handlers expose a status endpoint, and most use GET/POST
HTTP handlers. The surrounding routes and response envelopes are not
standardized. Examples include:

- startup routes such as `/api/start`, `/api/runtime/start` and
  `/api/scene/start`;
- stop/cancel routes such as `/api/stop`, `/api/runtime/stop`,
  `/api/abort`, `/api/task/stop` and `/api/batch/abort`;
- different status payloads for session health, current experiment, logs,
  metrics, and final evaluation.

These names often reflect legitimate domain boundaries. Do not rename them
all at once. Introduce a common adapter/envelope while retaining existing
routes until each dashboard, Hub integration, test and script has migrated.

The target conceptual model should keep three independent status channels:

| Channel | Answers | Examples |
|---|---|---|
| Infrastructure | Can this runtime support the experiment? | ROS sourced, Gazebo ready, required topics/action servers/TF available |
| Experiment | What operation is executing? | Idle, preparing, running, cancelling, completed, cancelled |
| Evaluation | What did the experiment establish? | Pass, fail, inconclusive, invalid due to infrastructure failure |

An experiment can complete as software while failing its engineering criteria.
A Gazebo crash is an infrastructure failure and should not be disguised as an
ordinary metric failure. This three-channel model is a **target contract**;
the current lab status responses are not yet uniform.

## 5. Result and provenance contract gaps

`shared.experiment_results.run_metadata` currently supplies a small additive
header: schema version, lab, kind, run ID, outcome and creation timestamp.
`write_result` atomically replaces a completed JSON result.

Camera, Lighting, Mesh, Mobility, Odometry and Performance use this helper.
Nav2 Planner has its own run-directory/history structure. Mission writes
manifests, per-trial records, trajectories and batch summaries suited to
sequential full-stack trials. YOLO preserves dataset, training and checkpoint
artifacts in a workflow-specific structure. These differences are reasonable;
their provenance is not yet represented by one complete cross-lab schema.

A compatible next schema should add (not replace existing fields):

- exact configuration snapshot path and SHA-256;
- Git commit and ROS/Gazebo/tool versions when available;
- start/end timestamps and explicit time basis;
- runtime/experiment/evaluation outcomes;
- artifacts and log references;
- structured errors and cancellation reason.

Do not rename or reinterpret existing metrics. Mobility rise/settling time,
Odometry position/heading error, YOLO precision/recall, Nav2 path metrics and
Mission acceptance criteria are not interchangeable. The Hub should continue
to index metadata and link to the owner-specific inspector rather than invent
a universal score.

## 6. Frontend compliance

`tools/labs/docs/FRONTEND.md` is the single visual/structural authority.
The target page shell is one `.sc-shell`, optional sibling `aside.sc-sidebar`,
and exactly one `main.sc-content`. The Hub now follows this structure and
uses a named `#hub-view-root` inside its main content.

The migration is not fully complete:

- `shared/lab_layout.js` still adapts older source markup and maintains a
  legacy `.content` alias for compatibility.
- Nav2 and Mission source pages still carry a legacy `.content` class on
  their main element.
- The old selectors/aliases should be removed only after all lab-owned and
  shared CSS/JS callers have migrated to `.sc-content` or semantic roles.

The branch has shell/component tests and browser layout regression coverage.
Those tests should remain the enforcement mechanism; the Markdown standard
alone will not prevent drift. Preserve IDs, event handlers, tab ownership,
values, routes and experiment behavior during any DOM migration.

## 7. Validation coverage

| Level | Existing check | What it proves | What it does not prove |
|---|---|---|---|
| Static/unit | Python compilation, lab unit tests, geometry/math tests, YAML tests | Source syntax and isolated calculations/contracts | ROS node readiness or Gazebo behavior |
| Architecture/contracts | Package architecture, shared process/config/result tests | Import boundaries, ownership and selected invariants | Full simulation success |
| HTTP boot | `tools/labs/tests/test_lab_server_smoke.py` | All nine lab servers and the Hub can import, bind in isolated test workers, and serve dashboards/assets | A live ROS/Gazebo runtime |
| Browser/layout | Shared browser shell/component/layout checks | Rendered structure, interaction and FHD/QHD layout for covered pages | Physical accuracy or full-stack mission success |
| Live runtime | `.github/workflows/lab_runtime_live.yml` (manual dispatch on self-hosted ROS/Gazebo runner) | Selected runtime starts, reports expected process/idle state, serves HTTP and cleans up the session it owns | Every experiment's engineering acceptance criteria |
| Engineering acceptance | Per-lab controlled trials against stated thresholds | Accuracy, repeatability, performance and behavior under test conditions | Only valid for the tested configuration/environment |

The per-lab tree has uneven local test distribution: Nav2 has the largest
suite; Performance has broad timing/integration coverage; Mission's tests are
centralized under `tools/labs/tests/` rather than in a local `tests/`
directory. This is a documentation/organization difference, not proof that
Mission has no tests.

A green HTTP boot or browser check must never be presented as proof that
Gazebo launched correctly, an action server became ready, the robot moved
correctly, or an acceptance threshold passed.

## 8. Applied fixes in this audit change

1. Consolidated owned process-group termination onto the shared
   `stop_process` helper in Mesh, Mobility, Odometry, Performance, Hub,
   Nav2 Planner and Nav2 Tracker. Camera, Lighting, YOLO and Mission were
   already using the helper.
2. Preserved lab-specific shutdown timeout policies and Nav2 Tracker's
   extra orphan-descendant cleanup.
3. Added a central static regression guard so new lab runtime managers cannot
   quietly reintroduce separate shutdown implementations.
4. Corrected the Hub README's stale claim that its page still used the old
   nested `main > .content` structure.
5. Added this source-based audit and linked it from the labs documentation
   index.

No production ROS package, world file, controller equation, calibration
value, result metric definition or production publication behavior is changed
by this audit work.

## 9. Prioritized implementation backlog

| Priority | Work | Acceptance criteria |
|---|---|---|
| P0 | Shared process shutdown adoption | Every managed process group uses the shared helper; attached/external processes are never signaled; Nav2 orphan cleanup remains covered |
| P1 | Architecture inventory and regression enforcement | Catalog, ownership, API routes, source layout, test levels and legacy compatibility are documented and CI-checked |
| P1 | Complete frontend shell migration | One shell/main, no generic wrapper aliases, all browser checks pass at FHD/QHD |
| P2 | Common lifecycle/status envelope | All labs expose infrastructure, experiment and evaluation state without removing legacy routes |
| P2 | Versioned run/provenance schema | Every completed run links frozen config/checksum, code/environment, metrics/artifacts/logs, with old readers still working |
| P2 | Shared diagnostics/telemetry adapters | Common units, sampling scope, availability semantics and error reporting; domain-specific metrics remain owned |
| P3 | Incremental backend separation | Thin entrypoints; HTTP transport, runtime/session management, experiment execution and evaluation have tested module boundaries |
| P3 | Legacy retirement | Remove compatibility code only after import, direct CLI, result-reader and runtime callers are proven absent |

### Recommended migration order

1. Finish the audit and process contract (this change).
2. Define the lifecycle and result schemas, add readers/tests, and migrate one
   representative lab at a time.
3. Migrate the remaining labs through adapters, keeping old API routes and
   result fields until their consumers are verified.
4. Complete the remaining frontend shell cleanup.
5. Retire compatibility modules only after static references and live
   workflows confirm they are unused.

The governing rule is **one shared infrastructure contract, many
domain-specific experiment implementations**.

## 8. Follow-up frontend decisions — 23 December 2026

The shared frontend work has since made the following decisions explicit:

- The shared action taxonomy is **Session → Experiment → Configuration →
  Viewers → Other**. Visible labels use compact verbs (Start Sim, Stop Sim,
  Restart Sim, Run, Cancel, Publish) and retain contextual nouns where
  multiple operations coexist (Capture, Inspect, Train, Validate, Benchmark,
  Run Batch).
- The action-bar status element remains two lines and 36px high. It now takes
  about half of the available desktop action-bar width so the primary state
  and progress/detail line can display more text. At narrow widths it becomes
  full-width above the horizontally scrollable action row.
- Section tabs—not telemetry cards—use twelve equal desktop tracks with
  left-aligned labels. Telemetry keeps the responsive equal-width auto-fit
  grid and the shared three-row label/value/detail structure.
- `court_map.js` is the canonical court surface, palette, coordinate-transform
  and pose-marker implementation. A shared Positioner interaction module
  remains a separate migration target; existing lab-specific interaction
  handlers are not falsely described as already consolidated.
- Mission Lab's current implementation is Case A — Global Localization.
  Case B / Case C orchestration and richer cross-case comparison remain
  future scope; they must not be presented as implemented.

## Current frontend standard — 1 January 2027

The decisions recorded under 23 December 2026 are historical. The following
current rules supersede the older five-group action taxonomy and the
approximately-half-width desktop status slot:

- The action bar reserves exactly 25% of its full desktop width for the
  two-line Experiment Status area. Its divider is fixed at the 25% boundary;
  the remaining 75% is for action groups. At narrow widths the status area
  stacks above the horizontally scrollable action row.
- The visual action-group order is **Session → Lab Action → Configuration →
  Viewers**, followed by optional **Utilities**. Configuration order is
  **Save YAML → Load YAML → Publish**; Gazebo precedes optional RViz.
- The shared page shell keeps the same masthead, title/description toggle,
  speed-cap card when applicable, Infrastructure card and telemetry structure
  across labs. Applicable status badges stay aligned in the masthead's
  top-right cluster.
- Infrastructure uses one shared card anatomy; all labs use the same
  two-tier action-bar message, status-badge geometry and colored notification
  treatment.
- Visual standards (color, typography, spacing, borders and control geometry)
  remain shared. Workspace composition stays flexible: use narrow cards,
  side-by-side related cards and stacked fields/sliders/dropdowns where they
  make better use of the available width without harming readability.
- This is a documentation/design contract, not evidence that every existing
  lab implementation has already been migrated. The lab pages remain
  untouched by this documentation update.

The action-bar inventory is maintained in `ACTION_BAR.md`; detailed component
and layout requirements remain in `FRONTEND.md`; message ownership and visual
routing remain in `MESSAGE_SYSTEM.md`. The CI workflow guide at
`docs/ci/README.md` remains the authority for workflow triggers, checks and
validation evidence.

These are source/documentation decisions, not evidence of a live Gazebo
acceptance run. Use the validation-level table above to qualify any runtime
claim.
