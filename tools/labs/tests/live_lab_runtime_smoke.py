#!/usr/bin/env python3
"""Live SCROBOT lab startup smoke through the real Lab Hub process manager.

Runs only on the dedicated ROS 2 Jazzy / Gazebo workstation. Each lab is
started, checked, and stopped in sequence so the Hub retains exclusive
ownership of its process group. Experiments are never started and production
calibration is never published.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from tools.labs.lab_hub.catalog import BY_KEY


LAB_CHECKS = {
    "lighting": {
        "routes": ("/", "/api/status", "/api/sim-speed"),
        "health": ("/api/status", ("gazebo_alive",), True),
        "simulation": True,
    },
    "mobility": {
        "routes": ("/", "/api/status", "/api/result", "/api/sim-speed"),
        "health": ("/api/status", ("gazebo_alive",), True),
        "simulation": True,
    },
    "odometry": {
        "routes": ("/", "/api/status", "/api/result", "/api/sim-speed"),
        "health": ("/api/status", ("gazebo_alive",), True),
        "simulation": True,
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
        "simulation": True,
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


def request_json(url: str, payload=None, timeout=8.0):
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    headers = {"Accept": "application/json"}
    if data is not None:
        headers["Content-Type"] = "application/json"
        headers["X-SCROBOT-HUB"] = "1"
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


def wait_hub(base, timeout):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            code, last = request_json(base + "/api/status", timeout=2)
            if code == 200 and isinstance(last, dict):
                return last
        except (OSError, URLError, TimeoutError):
            pass
        time.sleep(0.25)
    fail(f"Lab Hub did not become ready within {timeout}s; last status={last!r}")


def port_is_open(port: int) -> bool:
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.2):
            return True
    except OSError:
        return False


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as stream:
        stream.bind(("127.0.0.1", 0))
        return int(stream.getsockname()[1])


def start_hub(log_path: Path, port: int):
    log_path.parent.mkdir(parents=True, exist_ok=True)
    stream = log_path.open("w", encoding="utf-8")
    command = [
        sys.executable,
        str(ROOT / "tools/labs/lab_hub/server.py"),
        "--port", str(port),
        "--no-browser",
    ]
    process = subprocess.Popen(
        command,
        cwd=ROOT,
        stdout=stream,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        env=os.environ.copy(),
    )
    return process, stream


def stop_hub(process, stream):
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=4)
    stream.close()


def hub_log(base):
    try:
        code, data = request_json(base + "/api/logs", timeout=4)
        if code == 200 and isinstance(data, dict):
            return str(data.get("text", ""))[-7000:]
    except Exception as exc:
        return f"Could not retrieve Hub log: {exc}"
    return ""


def wait_session(base, key, timeout):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        code, last = request_json(base + "/api/status", timeout=5)
        if code != 200:
            fail(f"Hub status returned HTTP {code}: {last!r}")
        if last.get("lab") == key and last.get("state") == "ready":
            return last
        if last.get("lab") == key and last.get("state") == "exited":
            fail(f"{key} exited during startup: {last!r}\n{hub_log(base)}")
        if last.get("state") == "exited":
            fail(f"Hub reports exited {key} session: {last!r}\n{hub_log(base)}")
        time.sleep(1.0)
    fail(f"{key} did not become HTTP-ready within {timeout}s: {last!r}\n{hub_log(base)}")


def check_app(base, key, timeout):
    spec = LAB_CHECKS[key]
    lab_base = f"http://127.0.0.1:{BY_KEY[key].port}"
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
    if expected is None:
        # A running HTTP/API server is the expected state for idle-on-launch
        # navigation apps. Mission's explicit no-autostart contract is checked
        # by its stopped runtime status above.
        return {"mode": "server-only", "routes": list(spec["routes"])}
    start_action = spec.get("start_action")
    if start_action:
        start_route, payload = start_action
        if payload == "camera-default":
            modes = responses.get("/api/modes")
            payload = modes.get("default") if isinstance(modes, dict) else None
            if not isinstance(payload, dict):
                fail(f"{key} /api/modes did not provide a saved default camera config: {modes!r}")
        code, started = request_json(lab_base + start_route, payload, timeout=45)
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


def run(timeout: int, log_dir: Path):
    # This workflow shares a persistent desktop runner with developer sessions.
    # Never take over a pre-existing standalone server; detect conflicts before
    # starting any lab so the test cannot leave a partially launched sequence.
    occupied = [
        (key, BY_KEY[key].port)
        for key in LAB_CHECKS
        if port_is_open(BY_KEY[key].port)
    ]
    if occupied:
        details = ", ".join(f"{key}=:{port}" for key, port in occupied)
        fail(
            "Live lab smoke requires all lab ports to be free. "
            "Existing servers were left untouched: " + details
        )

    env = os.environ.copy()
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["GZ_IP"] = "127.0.0.1"
    env["QT_QPA_PLATFORM"] = "offscreen"
    os.environ.update(env)

    hub_port = free_port()
    base = f"http://127.0.0.1:{hub_port}"
    hub, stream = start_hub(log_dir / "hub.log", hub_port)
    results = {}
    try:
        wait_hub(base, 30)
        missing = set(LAB_CHECKS) - set(BY_KEY)
        if missing:
            fail(f"Hub catalog is missing labs: {sorted(missing)}")

        for key in LAB_CHECKS:
            print(f"=== START {key} ===", flush=True)
            code, started = request_json(base + "/api/lab/start", {"lab": key}, timeout=15)
            if code != 200:
                fail(f"Hub could not start {key} (HTTP {code}): {started!r}")
            wait_session(base, key, timeout)
            results[key] = check_app(base, key, timeout)
            print(f"PASS {key}: {json.dumps(results[key], sort_keys=True)}", flush=True)

            stop_code, stopped = request_json(base + "/api/lab/stop", {}, timeout=25)
            if stop_code != 200:
                fail(f"Hub could not stop {key} (HTTP {stop_code}): {stopped!r}")
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                _, status = request_json(base + "/api/status", timeout=5)
                if status.get("state") == "stopped":
                    break
                time.sleep(0.5)
            else:
                fail(f"Hub did not release {key} session: {status!r}")
            print(f"STOPPED {key}", flush=True)

        print("ALL LAB STARTUP CHECKS PASSED", flush=True)
        print(json.dumps(results, indent=2, sort_keys=True), flush=True)
    except Exception:
        print(hub_log(base), file=sys.stderr, flush=True)
        raise
    finally:
        try:
            request_json(base + "/api/lab/stop", {}, timeout=10)
        except Exception:
            pass
        stop_hub(hub, stream)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=int, default=180)
    parser.add_argument("--log-dir", type=Path, required=True)
    args = parser.parse_args()
    run(args.timeout, args.log_dir)
