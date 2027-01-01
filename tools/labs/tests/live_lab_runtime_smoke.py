#!/usr/bin/env python3
"""Sequential live runtime smoke using standalone lab entrypoints.

Manual, dedicated ROS/Gazebo workstation only. Never starts experiments or
publishes calibration; never signals a pre-existing server.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from tools.labs.catalog import BY_KEY
from tools.labs.shared.python_env import lab_python_environment
from tools.labs.shared.processes import stop_process


LAB_CHECKS = {
    "lighting": {
        "routes": ("/", "/api/status", "/api/sim-speed"),
        "health": ("/api/status", ("gazebo_alive",), True),
        "start_action": ("/api/simulation/start", {}),
    },
    "mobility": {
        "routes": ("/", "/api/status", "/api/result", "/api/sim-speed"),
        "health": ("/api/status", ("gazebo_alive",), True),
        "start_action": ("/api/simulation/start", {}),
    },
    "odometry": {
        "routes": ("/", "/api/status", "/api/result", "/api/sim-speed"),
        "health": ("/api/status", ("gazebo_alive",), True),
        "start_action": ("/api/simulation/start", {}),
    },
    "camera": {
        "routes": ("/", "/api/status", "/api/modes"),
        "start_action": ("/api/start", "camera-default"),
        "health": ("/api/status", ("processes", "gazebo"), True),
    },
    "yolo": {
        "routes": ("/", "/api/status", "/api/options"),
        "start_action": ("/api/scene/start", {}),
        "health": ("/api/status", ("processes", "gazebo", "alive"), True),
    },
    "mesh": {
        "routes": ("/", "/api/status", "/api/audit"),
        "health": ("/api/status", ("gazebo_running",), True),
        "start_action": ("/api/start", "mesh-saved"),
    },
    "performance": {
        "routes": ("/", "/app.js", "/style.css", "/api/status"),
        "start_action": ("/api/start", {}),
        "health": ("/api/status", ("stack_running",), True),
    },
    # Start the application runtime, but do not start a benchmark, planner
    # trial, dataset capture, training run, or Mission batch.
    "nav2": {
        "routes": ("/", "/tracker", "/integration", "/api/status",
                   "/api/tracker/status", "/api/integration/status"),
        "start_action": ("/api/start", {}),
        "health": ("/api/status", ("stack_running",), True),
    },
    "mission": {
        "routes": ("/", "/style.css", "/mission-style.css", "/app.js",
                   "/api/status", "/api/config"),
        "start_action": ("/api/runtime/start", {}),
        "health": ("/api/status", ("runtime", "state"), "running"),
    },
}


def request_json(url: str, payload=None, timeout=8.0, *, lab_key=None):
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    headers = {"Accept": "application/json"}
    if data is not None:
        headers["Content-Type"] = "application/json"
        if lab_key == "mission":
            headers["X-SCROBOT-LAB"] = "mission"
    request = Request(url, data=data, headers=headers)
    try:
        with urlopen(request, timeout=timeout) as response:
            body = response.read()
            try:
                parsed = json.loads(body.decode("utf-8")) if body else {}
            except (UnicodeDecodeError, json.JSONDecodeError):
                parsed = body.decode("utf-8", "replace")
            return response.status, parsed
    except HTTPError as exc:
        body = exc.read()
        try:
            parsed = json.loads(body.decode("utf-8"))
        except Exception:
            parsed = body.decode("utf-8", "replace")
        return exc.code, parsed


def nested(data, path):
    value = data
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return object()
        value = value[key]
    return value


def fail(message):
    raise RuntimeError(message)


def port_is_open(port: int) -> bool:
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.2):
            return True
    except OSError:
        return False


STOP_ROUTES = {
    "lighting": "/api/simulation/stop",
    "mobility": "/api/simulation/stop",
    "odometry": "/api/simulation/stop",
    "camera": "/api/stop",
    "yolo": "/api/scene/stop",
    "mesh": "/api/stop",
    "performance": "/api/stop",
    "nav2": "/api/stop",
    "mission": "/api/runtime/stop",
}


def wait_server(base, process, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            fail(f"Standalone server exited: {process.returncode}")
        try:
            code, data = request_json(base + "/api/status", timeout=2)
            if code == 200 and isinstance(data, dict):
                return
        except (OSError, URLError, TimeoutError):
            pass
        time.sleep(0.25)
    fail(f"Standalone server did not become ready: {base}")


def stop_simulation(base, key, timeout):
    code, data = request_json(base + STOP_ROUTES[key], {}, timeout=45, lab_key=key)
    if code != 200 or (isinstance(data, dict) and data.get("error")):
        fail(f"{key} stop failed: HTTP {code}, {data!r}")
    route, fields, running = LAB_CHECKS[key]["health"]
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        code, status = request_json(base + route, timeout=10)
        if code == 200 and isinstance(status, dict) and nested(status, fields) != running:
            return
        time.sleep(1)
    fail(f"{key} did not leave its running state after Stop Simulation")


def check_app(lab_base, key, timeout):
    spec = LAB_CHECKS[key]
    responses = {}
    for route in spec["routes"]:
        try:
            code, data = request_json(lab_base + route, timeout=10)
        except Exception as exc:
            fail(f"{key} {route} request failed: {exc}")
        if code != 200:
            fail(f"{key} {route} returned HTTP {code}: {data!r}")
        responses[route] = data
        if route in ("/", "/tracker", "/integration", "/index.html"):
            if not isinstance(data, str) or "<html" not in data.lower():
                # request_json parses JSON only; HTML remains a string
                fail(f"{key} {route} did not return an HTML document")
    route, field_path, expected = spec["health"]
    if nested(responses.get(route), field_path) == expected:
        fail(f"{key} started simulation before the explicit Start action")
    start_action = spec.get("start_action")
    if start_action:
        start_route, payload = start_action
        if payload == "camera-default":
            modes = responses.get("/api/modes")
            payload = modes.get("default") if isinstance(modes, dict) else None
            if not isinstance(payload, dict):
                fail(f"{key} /api/modes did not provide a saved default camera config: {modes!r}")
        if payload == "mesh-saved":
            payload = responses["/api/status"].get("settings")
            if not isinstance(payload, dict):
                fail("Mesh status does not expose saved settings")
        code, started = request_json(lab_base + start_route, payload, timeout=45, lab_key=key)
        if code != 200:
            fail(f"{key} start action {start_route} returned HTTP {code}: {started!r}")
        if isinstance(started, dict) and started.get("error"):
            fail(f"{key} start action {start_route} failed: {started!r}")

    deadline = time.monotonic() + timeout
    last = responses.get(route)
    while time.monotonic() < deadline:
        value = nested(last, field_path)
        if value == expected:
            return {
                "mode": "simulation-process",
                "health_field": ".".join(field_path),
                "health_value": value,
                "routes": list(spec["routes"]),
            }
        time.sleep(2.0)
        code, last = request_json(lab_base + route, timeout=10)
        if code != 200:
            fail(f"{key} health endpoint returned HTTP {code}: {last!r}")
    fail(
        f"{key} did not report {'.'.join(field_path)}={expected!r} "
        f"within {timeout}s. Last status={last!r}"
    )


def run(timeout: int, log_dir: Path, lab_keys=None):
    # Refuse to interfere with already running dashboards. Start only one
    # owned server at a time; the lab itself owns its simulation children.
    if set(LAB_CHECKS) != set(BY_KEY) or set(STOP_ROUTES) != set(BY_KEY):
        fail("Live smoke inventory does not match the standalone catalog")
    selected = set(BY_KEY if lab_keys is None else lab_keys)
    if not selected or not selected <= set(BY_KEY):
        fail("Unknown or empty lab selection")
    # Keep the full port guard even when rerunning only one lab.
    occupied = [f"{key}=:{lab.port}" for key, lab in BY_KEY.items()
                if port_is_open(lab.port)]
    if occupied:
        fail("All lab ports must be free; existing servers left untouched: "
             + ", ".join(occupied))
    log_dir.mkdir(parents=True, exist_ok=True)
    env = lab_python_environment(ROOT)
    env.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", GZ_IP="127.0.0.1",
               QT_QPA_PLATFORM="offscreen")
    results = {}
    for key, lab in BY_KEY.items():
        if key not in selected:
            continue
        if port_is_open(lab.port):
            fail(f"Port became occupied before starting {key}; left untouched")
        base = f"http://127.0.0.1:{lab.port}"
        print(f"=== START {key} ===", flush=True)
        with (log_dir / f"{key}.log").open("w", encoding="utf-8") as stream:
            process = subprocess.Popen(
                [sys.executable, str(ROOT / lab.entrypoint), "--no-browser"],
                cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                wait_server(base, process, timeout)
                try:
                    results[key] = check_app(base, key, timeout)
                finally:
                    primary_error = sys.exception()
                    if process.poll() is None:
                        try:
                            stop_simulation(base, key, timeout)
                        except Exception as cleanup_error:
                            if primary_error is None:
                                raise
                            primary_error.add_note(f"Also failed to stop {key}: {cleanup_error}")
            finally:
                if not stop_process(process, timeouts=(30, 10, 5)):
                    fail(f"Owned {key} server group did not exit")
            if port_is_open(lab.port):
                fail(f"{key} port remains occupied after shutdown")
        print(f"PASS {key}: {json.dumps(results[key], sort_keys=True)}", flush=True)
    print("ALL LAB STARTUP CHECKS PASSED" if selected == set(BY_KEY)
          else "SELECTED LAB STARTUP CHECKS PASSED", flush=True)
    print(json.dumps(results, indent=2, sort_keys=True), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=int, default=180)
    parser.add_argument("--log-dir", type=Path, required=True)
    parser.add_argument("--lab", action="append", choices=tuple(BY_KEY),
                        help="Run only this lab; repeat for multiple labs (default: all).")
    args = parser.parse_args()
    run(args.timeout, args.log_dir, args.lab)
