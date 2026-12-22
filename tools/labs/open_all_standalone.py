#!/usr/bin/env python3
"""Launch every SCROBOT lab dashboard in its own browser tab.

This is a UI-review launcher, not a multi-simulation launcher. Labs that
normally start Gazebo as soon as their server starts use --attach here, so
opening all dashboards does not start several competing Gazebo worlds.
Start a lab's simulator from its own page when you are ready to test it.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import urlopen
import webbrowser

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.labs.lab_hub.catalog import LABS
from tools.labs.shared.python_env import lab_python_environment

# These entrypoints launch a Gazebo world during server initialization unless
# they are explicitly told to attach to an existing world.
ATTACH_MODE_LABS = frozenset({"lighting", "mesh", "mobility", "odometry"})


def port_is_open(port: int) -> bool:
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.2):
            return True
    except OSError:
        return False


def http_responds(url: str) -> bool:
    try:
        with urlopen(url, timeout=0.6) as response:
            response.read(1)
        return True
    except HTTPError:
        # An HTTP error still proves that the expected local port has a web server.
        return True
    except (URLError, TimeoutError, OSError):
        return False


def port_listener_details(port: int) -> str:
    """Return best-effort owner details for a listener without signaling it."""
    commands = (
        ["ss", "-ltnp", f"sport = :{port}"],
        ["lsof", "-nP", f"-iTCP:{port}", "-sTCP:LISTEN"],
    )
    for command in commands:
        try:
            result = subprocess.run(
                command, capture_output=True, text=True,
                timeout=1.5, check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            continue
        rows = [
            line.strip() for line in result.stdout.splitlines()
            if line.strip() and not line.lstrip().startswith(("State ", "COMMAND "))
        ]
        if result.returncode == 0 and rows:
            return " | ".join(rows)
    return "owner unavailable to this user; inspect with sudo ss/lsof"


def find_available_port(start_port: int, reserved_ports: set[int], attempts: int = 128) -> int | None:
    """Find a free localhost port without taking another lab's configured port."""
    stop_port = min(65536, start_port + attempts)
    for candidate in range(max(1024, start_port), stop_port):
        if candidate in reserved_ports:
            continue
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            try:
                probe.bind(("127.0.0.1", candidate))
            except OSError:
                continue
            return candidate
    return None


def wait_until_ready(process: subprocess.Popen, url: str, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if http_responds(url):
            return True
        if process.poll() is not None:
            return False
        time.sleep(0.2)
    return http_responds(url)


def page_urls(lab, port: int | None = None) -> list[tuple[str, str]]:
    """Return the unique standalone routes listed by the canonical lab catalog."""
    base = f"http://127.0.0.1:{lab.port if port is None else port}"
    paths = []
    seen = set()
    for title, path in lab.pages:
        if path not in seen:
            paths.append((title, f"{base}{path}"))
            seen.add(path)
    return paths or [(lab.label, base)]


def stop_owned(processes: list[tuple[object, subprocess.Popen]]) -> None:
    """Stop only server process groups created by this launcher."""
    for lab, process in reversed(processes):
        if process.poll() is not None:
            continue
        print(f"Stopping {lab.label} server...", flush=True)
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            continue
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                continue
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=2)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--no-browser", action="store_true",
        help="start the dashboards but print their URLs instead of opening tabs",
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="print the server commands and URLs without starting anything",
    )
    parser.add_argument(
        "--startup-timeout", type=float, default=20.0,
        help="maximum seconds to wait for each dashboard (default: 20)",
    )
    args = parser.parse_args()
    if args.startup_timeout <= 0:
        parser.error("--startup-timeout must be greater than zero")

    if args.dry_run:
        for lab in LABS:
            command = [sys.executable, str(ROOT / lab.entrypoint), "--no-browser"]
            if lab.key in ATTACH_MODE_LABS:
                command.append("--attach")
            print(f"{lab.label}: {shlex.join(command)}")
            for title, url in page_urls(lab):
                print(f"  {title}: {url}")
        return 0

    owned: list[tuple[object, subprocess.Popen]] = []
    urls: list[tuple[str, str]] = []
    try:
        reserved_ports = {item.port for item in LABS}
        for lab in LABS:
            port = lab.port
            base_url = f"http://127.0.0.1:{port}"
            if port_is_open(port):
                if http_responds(base_url):
                    print(
                        f"{lab.label}: reusing existing server at {base_url}",
                        flush=True,
                    )
                    urls.extend(page_urls(lab, port))
                    continue

                owner = port_listener_details(port)
                if lab.key in {"lighting", "mesh"}:
                    alternate_port = find_available_port(
                        lab.port + 1, reserved_ports
                    )
                    if alternate_port is None:
                        print(
                            f"{lab.label}: default port {lab.port} is occupied by a "
                            f"non-HTTP service and no fallback port is available. "
                            f"Listener: {owner}",
                            file=sys.stderr,
                            flush=True,
                        )
                        continue
                    port = alternate_port
                    base_url = f"http://127.0.0.1:{port}"
                    print(
                        f"{lab.label}: default port {lab.port} is occupied by a "
                        f"non-HTTP service; starting on {base_url}. "
                        f"Existing listener left untouched: {owner}",
                        flush=True,
                    )
                else:
                    print(
                        f"{lab.label}: port {lab.port} is occupied by a non-HTTP "
                        f"service; skipping it without stopping that process. "
                        f"Listener: {owner}",
                        flush=True,
                    )
                    print(
                        f"  Diagnose with: sudo ss -ltnp 'sport = :{lab.port}'",
                        flush=True,
                    )
                    continue

            command = [sys.executable, str(ROOT / lab.entrypoint), "--no-browser"]
            if port != lab.port:
                command.extend(["--port", str(port)])
            if lab.key in ATTACH_MODE_LABS:
                command.append("--attach")
            print(f"Starting {lab.label}: {shlex.join(command)}", flush=True)
            try:
                process = subprocess.Popen(
                    command,
                    cwd=ROOT,
                    env=lab_python_environment(ROOT),
                    start_new_session=True,
                )
            except OSError as exc:
                print(f"{lab.label}: could not start server: {exc}", file=sys.stderr)
                continue

            owned.append((lab, process))
            if wait_until_ready(process, base_url, args.startup_timeout):
                print(f"{lab.label}: ready at {base_url}", flush=True)
                urls.extend(page_urls(lab, port))
            elif process.poll() is None:
                print(
                    f"{lab.label}: still starting; opening its URL anyway: {base_url}",
                    file=sys.stderr,
                    flush=True,
                )
                urls.extend(page_urls(lab, port))
            else:
                print(
                    f"{lab.label}: server exited with status {process.returncode}; "
                    "check the error above.",
                    file=sys.stderr,
                    flush=True,
                )

        if not urls:
            print("No lab dashboards are available.", file=sys.stderr)
            return 1

        if args.no_browser:
            print("\nOpen these standalone pages:", flush=True)
            for title, url in urls:
                print(f"  {title}: {url}", flush=True)
        else:
            for title, url in urls:
                if not webbrowser.open_new_tab(url):
                    print(f"Open manually ({title}): {url}", flush=True)
            print(f"Opened {len(urls)} standalone lab pages.", flush=True)

        if owned:
            print(
                "This launcher owns the servers it started. Press Ctrl+C to stop "
                "those servers; pre-existing servers will be left untouched.",
                flush=True,
            )
            while any(process.poll() is None for _, process in owned):
                time.sleep(0.5)
        return 0
    except KeyboardInterrupt:
        print("\nStopping lab servers started by this launcher...", flush=True)
        return 130
    finally:
        stop_owned(owned)


if __name__ == "__main__":
    raise SystemExit(main())
