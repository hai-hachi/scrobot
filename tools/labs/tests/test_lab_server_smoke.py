#!/usr/bin/env python3
"""Offline server-entrypoint and HTTP dashboard boot smoke tests.

These tests exercise the same Python entrypoints used by the Lab Hub, but
serve the real HTTP handlers without constructing a ROS/Gazebo runtime. Live
simulation startup is intentionally left to a sourced Jazzy workstation.
"""
from __future__ import annotations

import os
from pathlib import Path
import runpy
import socket
import subprocess
import sys
import time
import unittest
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError, URLError
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parents[3]
TOOLS_LABS = ROOT / "tools" / "labs"
sys.path.insert(0, str(ROOT))
from tools.labs.shared.python_env import lab_python_environment
LABS = {
    "lighting": {
        "entry": "tools/labs/lighting_lab/server.py",
        "paths": ("/",),
    },
    "mesh": {
        "entry": "tools/labs/mesh_lab/server.py",
        "paths": ("/",),
    },
    "performance": {
        "entry": "tools/labs/performance_lab/server.py",
        "paths": ("/", "/app.js", "/style.css"),
    },
    "mobility": {
        "entry": "tools/labs/mobility_lab/server.py",
        "paths": ("/",),
    },
    "odometry": {
        "entry": "tools/labs/odometry_lab/server.py",
        "paths": ("/",),
    },
    "camera": {
        "entry": "tools/labs/camera_lab/server.py",
        "paths": ("/",),
    },
    "yolo": {
        "entry": "tools/labs/yolo_lab/server.py",
        "paths": ("/",),
    },
    "nav2": {
        "entry": "tools/labs/nav2_lab/server.py",
        "paths": ("/", "/tracker", "/integration"),
    },
    "mission": {
        "entry": "tools/labs/mission_lab/server.py",
        "paths": ("/", "/style.css", "/mission-style.css", "/app.js"),
    },
    "hub": {
        "entry": "tools/labs/lab_hub/server.py",
        "paths": ("/", "/app.js", "/style.css"),
    },
}


def _python_env() -> dict[str, str]:
    return lab_python_environment(ROOT)


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as stream:
        stream.bind(("127.0.0.1", 0))
        return int(stream.getsockname()[1])


def _serve_dashboard(key: str, port: int) -> None:
    """Child-process worker: import the real entrypoint and serve its handler."""
    spec = LABS[key]
    entry = ROOT / spec["entry"]
    # Match direct invocation: the script directory is sys.path[0]. Add the
    # repository and tools/labs paths for package-qualified compatibility
    # imports used by the migrated entrypoints.
    sys.path[:0] = [str(entry.parent), str(TOOLS_LABS), str(ROOT)]
    namespace = runpy.run_path(str(entry), run_name="scrobot_lab_http_smoke")
    handler = namespace.get("Handler")
    if key == "nav2":
        from planning.web_server import Handler as handler
    if handler is None:
        raise RuntimeError(f"{spec['entry']} did not expose its HTTP Handler")
    server = ThreadingHTTPServer(("127.0.0.1", port), handler)
    server.daemon_threads = True
    try:
        server.serve_forever(poll_interval=0.1)
    finally:
        server.server_close()


def _fetch(url: str, timeout: float = 1.5):
    try:
        return urlopen(url, timeout=timeout)
    except HTTPError as exc:
        return exc


class LabServerBootSmokeTests(unittest.TestCase):
    def test_every_lab_server_entrypoint_imports_and_parses_help(self):
        for key, spec in LABS.items():
            with self.subTest(lab=key):
                entry = ROOT / spec["entry"]
                self.assertTrue(entry.is_file(), f"Missing server entrypoint: {entry}")
                result = subprocess.run(
                    [sys.executable, str(entry), "--help"],
                    cwd=ROOT,
                    env=_python_env(),
                    capture_output=True,
                    text=True,
                    timeout=20,
                    check=False,
                )
                self.assertEqual(
                    result.returncode, 0,
                    f"{key} server --help failed.\nSTDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}",
                )
                self.assertIn("usage:", result.stdout.lower(), result.stdout)

    def test_package_style_server_entrypoints_boot_without_launcher_pythonpath(self):
        # These scripts must bootstrap their own package parent so that they
        # also work when invoked directly, outside the Hub/standalone launcher.
        for key in ("lighting", "mobility", "odometry", "camera"):
            with self.subTest(lab=key):
                entry = ROOT / LABS[key]["entry"]
                env = os.environ.copy()
                env["PYTHONPATH"] = str(ROOT)
                result = subprocess.run(
                    [sys.executable, str(entry), "--help"],
                    cwd=ROOT,
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=20,
                    check=False,
                )
                self.assertEqual(
                    result.returncode, 0,
                    f"{key} direct entrypoint import failed.\\n"
                    f"STDOUT:\\n{result.stdout}\\nSTDERR:\\n{result.stderr}",
                )
                self.assertIn("usage:", result.stdout.lower(), result.stdout)

    def test_every_lab_http_server_serves_its_dashboard_and_assets(self):
        for key, spec in LABS.items():
            with self.subTest(lab=key):
                port = _free_port()
                worker = subprocess.Popen(
                    [
                        sys.executable,
                        str(Path(__file__).resolve()),
                        "--serve",
                        key,
                        str(port),
                    ],
                    cwd=ROOT,
                    env=_python_env(),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                )
                base = f"http://127.0.0.1:{port}"
                try:
                    for route in spec["paths"]:
                        response = None
                        last_error = None
                        deadline = time.monotonic() + 10.0
                        while time.monotonic() < deadline:
                            if worker.poll() is not None:
                                output = worker.stdout.read() if worker.stdout else ""
                                self.fail(
                                    f"{key} server exited before serving {route} "
                                    f"(exit={worker.returncode}).\n{output}"
                                )
                            try:
                                response = _fetch(base + route)
                                break
                            except (OSError, URLError) as exc:
                                last_error = exc
                                time.sleep(0.1)
                        self.assertIsNotNone(
                            response,
                            f"{key} did not bind/respond at {route}: {last_error}",
                        )
                        with response:
                            payload = response.read()
                            self.assertEqual(
                                response.status,
                                200,
                                f"{key} {route}: {payload[:1000]!r}",
                            )
                            if route in ("/", "/tracker", "/integration", "/index.html"):
                                self.assertIn(b"<html", payload.lower(), (key, route))
                                self.assertGreater(len(payload), 500, (key, route))
                            elif route.endswith(".js"):
                                self.assertTrue(payload, (key, route, "empty JavaScript asset"))
                            elif route.endswith(".css"):
                                self.assertTrue(payload, (key, route, "empty CSS asset"))
                finally:
                    worker.terminate()
                    try:
                        worker.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        worker.kill()
                        worker.wait(timeout=3)
                    if worker.stdout:
                        worker.stdout.close()


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "--serve":
        _serve_dashboard(sys.argv[2], int(sys.argv[3]))
    else:
        unittest.main()
