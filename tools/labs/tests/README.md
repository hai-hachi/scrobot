# Lab tests

Lab-specific tests remain in their owning modules. Browser checks require
Playwright and Chromium.

## Frontend structure and consistency

The canonical shell and shared visual contract are defined in
[`../docs/FRONTEND.md`](../docs/FRONTEND.md). Frontend changes should verify
both the common component dimensions and the actual page structure.

The target DOM contract is:

- One `.sc-shell` per page.
- Exactly one `main.sc-content`, directly inside `.sc-shell`.
- An optional sidebar is a sibling of `main.sc-content`, never a wrapper
  around it.
- No nested generic `.content` or `.sc-content` wrapper and no
  `main.shell` or `main.content` authoring pattern.


When migrating a legacy lab, preserve IDs, event handlers, values, tab state,
API routes and experiment behavior. Test the standalone entrypoint and all its native dashboard routes.

## Contract inventory and test ownership

`contract_registry.json` is a test-only inventory checked against the existing
standalone catalog, YAML registry and CI matrix. It does not configure the running
labs. See [CONTRACT_STATUS.md](../docs/CONTRACT_STATUS.md) for adoption and
intentional exceptions.

- Structure: `test_lab_structure.py`, `test_no_legacy_links.py`
- Actions: `test_action_bar.py`
- Message routing: `test_message_routing.py`
- Configuration: `test_configuration_ownership.py`
- Runtime lifecycle: `test_runtime_lifecycle.py`
- Diagnostics: `test_log_integrity.py`
- Results: `test_result_contract.py`, `test_odometry_results_contract.py`
- Geometry and styles: `test_lab_visual_style.py`, `test_lab_wide_layout.py`
- Shared helper implementations: `../shared/tests/`

The former `test_lab_cleanup.py` and `test_lab_ui_consistency.py` methods
were redistributed without dropping assertions. The full shared Python
suite and shared JavaScript suites run in Lab · Shared Contracts. Keep
per-lab domain tests in their own directories (Mission currently uses
`test_mission_lab.py`); run labs in separate Python processes to avoid
colliding legacy module names. The server boot test has its own CI job.

## Recommended checks

```bash
python3 -m unittest tools.labs.tests.test_lab_visual_style tools.labs.tests.test_lab_structure tools.labs.tests.test_action_bar tools.labs.tests.test_runtime_lifecycle tools.labs.tests.test_odometry_results_contract -v
python3 -m unittest tools.labs.shared.tests.test_components -v
python3 tools/labs/shared/browser_layout_check.py --screenshots /tmp/scrobot-layout
python3 tools/labs/shared/tests/browser_components.py
```

Run the browser checks at FHD (1920×1080) and QHD (2560×1440), plus the
configured intermediate widths. A source-level selector check is not a
replacement for checking the rendered DOM and computed layout.

## Server and dashboard startup

Every standalone lab server is started by its own `server.py` entrypoint. Check both import/CLI startup and
the HTTP dashboard routes across all labs with:

```bash
python3 tools/labs/tests/test_lab_server_smoke.py -v
```

This boots each real HTTP handler in an isolated child process, requests its
dashboard and separately served JavaScript/CSS assets, and checks each
entrypoint's `--help` import path. The standalone launcher and smoke tests
use `shared/python_env.py` so package-style imports such as
`lighting_lab.backend` resolve when server scripts are started from the repo
root. It deliberately does not construct a ROS or Gazebo runtime.

For a full simulation check, stop all standalone lab servers, source ROS 2
Jazzy and the workspace, then manually run the **SCROBOT Live Lab Runtime
Smoke** workflow on the self-hosted Gazebo workstation. It checks that all
lab ports are free before starting anything, launches each runtime through
its real API action, checks the process state, and stops the owned session
before continuing. Existing standalone servers are never terminated. This
check is manual because the workstation is also used for interactive lab
sessions; it must not collide with or take over a developer's open dashboards.

The live runtime pass is automated on the dedicated ROS 2 Jazzy / Gazebo
self-hosted runner by `.github/workflows/lab_runtime_live.yml`. It launches
each standalone lab sequentially, checks the expected simulation process
(or intentional idle state), verifies its HTTP routes, and stops the session
before the next lab. It does not start experiments or publish production
calibration. Run this workflow after changing launch files, runtime
dependencies, or lab startup code.

To rerun only a failed lab after a full live smoke run, use the same sourced
workstation environment with, for example:

```bash
python3 tools/labs/tests/live_lab_runtime_smoke.py --lab mission \\
  --timeout 180 --log-dir /tmp/scrobot-live-smoke-mission
```

The full port preflight is retained. A selected run reports
`SELECTED LAB STARTUP CHECKS PASSED`, not full-suite acceptance.
The Mission test client uses its existing local JSON request header;
no backend security restriction is relaxed.
