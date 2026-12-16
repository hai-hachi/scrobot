# R7 legacy cleanup inventory

Scope: tools only; Full Run and production ROS packages excluded.

| Path | Disposition |
| --- | --- |
| tools/nav2_lab/web_server.py | Retain compatibility launcher; delegates to planning.web_server |
| tools/nav2_lab/server.py | Retain Hub entrypoint |
| tools/nav2_lab/core.py and runner.py | Legacy experiment implementation; retain until imports, tests and direct CLI usage are verified |
| tools/nav2_lab/web and launch | Retain until asset and launch references are audited |
| tools/odometry_lab/web_server.py and web | Alternate implementation; retain until feature parity and callers are verified |
| tools/lab_configs.py and log_text.py | Retain compatibility imports |
| tools/mesh_lab/http_api.py | Retain compatibility import for backend package |

R4–R6 regression suites passed according to workstation validation. R5 auxiliary writers and live simulation checks remain outstanding. Do not delete compatibility modules or generated frontend snapshots while callers still depend on them. Before deletion, audit repository references, direct launch commands, tests and runtime behavior. Preserve historical results and saved configurations. No destructive cleanup has been approved by this inventory alone.

## R7 findings

- Nav2 root core.py remains directly exercised by tests/test_core.py and imported by the legacy runner. Retain both and their supporting assets until retirement is explicitly verified.
- Odometry alternate web_server.py remains exercised by tests/test_web.py, including HTTP and motion preflight. Retain its web assets and entrypoint.
- R6 compatibility links remain intentional; canonical web paths are used by the theme generator and Hub previews.
- Mesh recorder tests now opt out of native Gazebo statistics subscription because their sample function is mocked. Production and attach mode retain subscriptions. This avoids unrelated native dependency warnings without filtering them. Actual upstream compatibility remains dependent on the installed Gazebo/Protobuf versions.
- Mesh RViz config lookup corrected after runtime relocation.

No legacy feature or historical result has been deleted. Before merge, run full regressions and live smoke tests for each lab, including attach, restart, publication and experiment completion.
