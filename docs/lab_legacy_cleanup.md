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

R4, R5 and R6 remain partial. Do not delete compatibility modules or generated frontend snapshots while callers still depend on them. Before deletion, audit repository references, direct launch commands, tests and runtime behavior. Preserve historical results and saved configurations. No destructive cleanup has been approved by this inventory alone.
