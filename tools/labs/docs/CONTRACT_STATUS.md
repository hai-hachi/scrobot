# Lab contract status — CI refactor baseline

Reviewed source at `96cb6cc3b090ce23c7ddf1bb13718ea56964ad16`. The normative
rules are FRONTEND, ACTION_BAR, MESSAGE_SYSTEM, CONFIGURATION and ARCHITECTURE.
This is an adoption record, not live or browser acceptance evidence. The standalone catalog (`tools/labs/catalog.py`) is the authority for backend
inventory: seven single-dashboard labs, Mission, and one Nav2 backend with
three pages (nine backends, eleven dashboard pages).
Legacy alternate pages are not additional backends.

| Page | Shell | Action construction | Message routing | Configuration keys owned | Result format |
| --- | --- | --- | --- | --- | --- |
| Lighting | canonical | adapter | shared reference | lighting | shared metadata |
| Mesh | canonical | adapter | shared | mesh | shared metadata |
| Mobility | canonical | adapter | shared | mobility | shared metadata |
| Odometry | canonical | adapter | shared | odometry | shared metadata |
| Camera/AprilTags | canonical | adapter | shared, mode-specific | camera, apriltags | shared metadata |
| YOLO | canonical | adapter | shared, task-specific | yolo | dataset/model workflow |
| Performance | canonical | adapter | performance prototype; benchmark-only slot | performance | shared metadata |
| Nav2 Planner | canonical | native | planning progress; publication context in Planning card | nav2 (scene separate) | native run history |
| Nav2 Tracker | canonical | native | FollowPath/batch progress; keyed domain/controller health | tracking | native run history |
| Nav2 Integration | canonical | native | batch/trial progress; comparison context in Controllers card | nav2_integration | native batch history |
| Mission Case A | canonical | native | batch state; config/case context remains local | mission | trial/batch manifests |

All active pages author one main workspace. Adapter-based construction is
supported, not a failure. A source-level match is not proof of computed
geometry, state transitions or live simulation readiness. The result formats
are not interchangeable: preserve domain metrics and existing readers.

## Intentional exceptions

- Mission is desktop-only (1920x1080 and 2560x1440); only Case A is implemented.
- Camera/AprilTags share one backend and have separate YAML ownership.
- Nav2 has three pages sharing a backend and one RTF cap; preserve the
  Planner/Tracker/Integration routes and ownership boundaries.
- Mesh/Performance/Integration/Mission do not publish calibration to production.
  YOLO explicitly publishes a selected model; publication is not YAML Save.
- Existing lighting schema, native run histories, YOLO artifacts and legacy
  readers remain supported. Do not require one universal result metric.

## Enforcement and review boundary

S1–S5 changes preserve all retained lab implementation files. The owner explicitly
approved retiring Lab Hub; Hub-only tests and features are removed, with shared
helpers and standalone coverage retained. Newly identified
frontend deviations are recorded, not silently normalized or enforced as new
blocking rules. Browser checks use offline fixtures; live runtime and
engineering acceptance remain separate manual/self-hosted checks.

S6 is a separate frontend-only review; the owner approved starting S6 after all six PR workflows passed at `1448685`. Preserve backend routes/payloads,
runtime behavior, experiment logic, saved settings, original IDs and the
currently approved appearance. Review action-group metadata, message ownership,
shared component usage and rendered FHD/QHD geometry one page at a time.
Do not change any backend or production ROS code. The owner must review the resulting frontend before acceptance.

## Lab Hub retirement — draft PR #54

The expanded shared suite exposed a missing asset in the former Hub-only offline
Camera preview. Lab Hub was subsequently retired at the owner's request, rather
than repaired. The obsolete preview test and Hub-specific UI and results-index
tests were removed with their implementation. Normal Camera asset serving remains
covered by the server boot checks. All shared utilities and existing saved lab
configurations/results are retained. The standalone launcher and manual runtime
smoke now use the standalone catalog. The S6 pass removes the remaining retired Hub toolbar role from the shared
component source and its synchronized generated snapshots.

The expanded canonical-path guard also exposed the historical, tracked
`tools/configs/labs/full_run_case_a.yaml` outside the modern lab scope. The guard
allows that specific real directory/file only, continues rejecting symlinks and
other entries, and preserves the historical YAML without modification.

## S6 first review pass

- All eleven active pages declare action group and order metadata for their
  reviewed 103 controls; standalone adapters retain original nodes and pane
  ownership. The static action inventory lives in `tests/action_bar_contract.json`.
- The browser layout regression checks that declared groups match the rendered
  action clusters for the seven standalone dashboards at the existing widths.
- Planner, Tracker, Integration, Mission and Performance action slots show
  experiment state rather than simulation readiness, settings feedback or
  saved-run selection. Existing API fields, action handlers and trial logic
  remain authoritative. Planner publication context, Tracker inspected-group
  context and Integration comparison context remain visible in local cards.
- Preserve current card grids, plots, parameters, and domain-specific layout.
  Do not replace the standalone layout adapters or plot renderers in this pass.
  Further component/layout migration is review-only until the owner approves
  the visible frontend. Browser fixtures are offline, not live ROS evidence.
