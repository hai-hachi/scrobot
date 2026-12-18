#!/usr/bin/env python3
"""Run a bounded headless Gazebo/ROS 2 sensor and clock smoke test."""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path


TOPICS = (
    "/clock",
    "/camera/camera/imu",
    "/imu/mag",
    "/evaluation/ground_truth_odom",
)


def tail(path: Path, limit: int = 80) -> str:
    try:
        return "\n".join(path.read_text(encoding="utf-8", errors="replace").splitlines()[-limit:])
    except OSError:
        return "(Gazebo launch log is not available.)"


def wait_for_topic(
    process: subprocess.Popen[bytes],
    topic: str,
    timeout_seconds: float,
    log_dir: Path,
) -> dict[str, str]:
    """Wait for one ROS message using a best-effort CLI subscription."""
    safe_name = topic.strip("/").replace("/", "_") or "root"
    evidence_path = log_dir / f"topic_{safe_name}.txt"
    deadline = time.monotonic() + timeout_seconds
    last_error = "No message received yet."

    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(
                f"Gazebo launch exited early with status {process.returncode} "
                f"while waiting for {topic}."
            )
        try:
            result = subprocess.run(
                [
                    "ros2", "topic", "echo", topic, "--once",
                    "--qos-reliability", "best_effort",
                ],
                check=False,
                capture_output=True,
                text=True,
                timeout=5,
            )
        except subprocess.TimeoutExpired:
            last_error = "ROS topic echo timed out waiting for a message."
        else:
            if result.returncode == 0 and result.stdout.strip():
                evidence_path.write_text(result.stdout, encoding="utf-8")
                return {
                    "topic": topic,
                    "result": "message_received",
                    "evidence": str(evidence_path),
                }
            last_error = (result.stderr or result.stdout or "ros2 topic echo returned no data").strip()
        time.sleep(2)

    raise TimeoutError(f"Timed out waiting for {topic}: {last_error}")


def stop_process_group(process: subprocess.Popen[bytes]) -> None:
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=8)
    except ProcessLookupError:
        pass


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=Path("artifacts/gazebo-runtime-smoke"),
        help="Directory for Gazebo logs and received-message evidence.",
    )
    parser.add_argument("--topic-timeout", type=float, default=120.0)
    args = parser.parse_args()
    if args.topic_timeout < 10:
        parser.error("--topic-timeout must be at least 10 seconds")

    args.log_dir.mkdir(parents=True, exist_ok=True)
    launch_log = args.log_dir / "gazebo_launch.log"
    manifest_path = args.log_dir / "runtime_smoke_manifest.json"
    launch_command = [
        "ros2", "launch", "scrobot_simulation", "simulation.launch.py",
        "headless:=true",
        "enable_depth_camera:=false",
        "enable_magnetometer:=true",
    ]

    if not Path("/opt/ros/jazzy/setup.bash").is_file():
        parser.error("ROS 2 Jazzy is not installed under /opt/ros/jazzy")
    if not shutil_which("ros2"):
        parser.error("ros2 command not found; source the ROS 2 Jazzy environment")

    environment = os.environ.copy()
    environment["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    environment["GZ_IP"] = "127.0.0.1"

    print("Starting headless Gazebo robot simulation:", " ".join(launch_command), flush=True)
    results: list[dict[str, str]] = []
    process = None
    status = "FAILED"
    started = time.monotonic()
    try:
        with launch_log.open("w", encoding="utf-8", buffering=1) as stream:
            process = subprocess.Popen(
                launch_command,
                stdout=stream,
                stderr=subprocess.STDOUT,
                env=environment,
                start_new_session=True,
            )
            for topic in TOPICS:
                print(f"Waiting for a live message on {topic}", flush=True)
                results.append(wait_for_topic(process, topic, args.topic_timeout, args.log_dir))
            if process.poll() is not None:
                raise RuntimeError(f"Gazebo launch exited with status {process.returncode} after topic checks.")
            status = "PASSED"
    except Exception as error:  # Preserve logs and a machine-readable failure record.
        print(f"Gazebo runtime smoke failed: {error}", file=sys.stderr, flush=True)
        (args.log_dir / "failure.txt").write_text(str(error) + "\n", encoding="utf-8")
    finally:
        if process is not None:
            stop_process_group(process)

    manifest = {
        "status": status,
        "launch_command": launch_command,
        "topics": results,
        "elapsed_wall_seconds": round(time.monotonic() - started, 2),
        "gazebo_launch_log": str(launch_log),
    }
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, indent=2), flush=True)
    if status != "PASSED":
        print("---- last Gazebo launch log lines ----", file=sys.stderr)
        print(tail(launch_log), file=sys.stderr)
        return 1
    return 0


def shutil_which(command: str) -> str | None:
    """Avoid importing an extra helper: resolve an executable from PATH."""
    from shutil import which

    return which(command)


if __name__ == "__main__":
    raise SystemExit(main())
