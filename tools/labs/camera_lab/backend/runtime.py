#!/usr/bin/env python3
"""Standalone Camera Lab: Gazebo + RGB/depth ROS image bridge + CPU meters.

Nothing from the previous Perception Labs is imported or launched.
"""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from collections import deque
import copy
import select
from pathlib import Path
from urllib.parse import urlparse
from datetime import datetime, timezone
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import webbrowser

from modes import COLOR, DEPTH, DEFAULT, validate, expected_mb_s, world
from tag_math import (TAG_DEFAULT, VENUE, validate as validate_tag, mount_radius,
                      head_on_pose, sweep_values, tag_pose)
from tags_scene import (generate_tags, tag_world, detector_yaml,
                        camera_info_bridge_yaml, LANDMARKS as TAG_LANDMARKS)
from tag_publish import (publish as publish_tag_geometry,
                         status as tag_publish_status, DETECTOR as TAG_DETECTOR)

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from shared.lab_configs import (path_for as lab_yaml_path, read as read_lab_yaml,
                         save as save_lab_yaml, matches as matches_lab_yaml)
from lighting_source import calibration as lighting_calibration
from shared.experiment_results import run_metadata, write_result
from shared.sim_speed import get as read_speed, save as save_speed, cap_world, response as speed_response
from shared.web_assets import read_web_asset
from shared.log_text import tail as clean_tail
from shared.processes import (
    stop_process as stop_owned_process,
    stop_process_group,
)
from shared.python_env import lab_python_environment
from shared.runtime_status import runtime_status

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[2]
RESULTS = ROOT / "evaluation_results/camera_lab"
PUBLISHED = ROOT / "src/scrobot_simulation/config/camera_calibration.yaml"

# Camera frames are multi-megabyte messages. Gazebo Transport's ZeroMQ
# defaults allow 1000 queued messages; keep only a short sensor-data backlog.
CAMERA_GZ_TRANSPORT_HWM = "8"


def _is_camera_lab_process(args, world_path):
    """Recognize only long-lived processes owned by the Camera Lab pipeline."""
    if not args:
        return False
    names = {Path(arg).name for arg in args}
    is_gazebo = (
        "gz" in names and "sim" in args
        and (world_path in args or "-g" in args)
    )
    if is_gazebo:
        return True
    if names.intersection({"image_bridge", "parameter_bridge", "apriltag_node"}):
        return True
    scripts = {
        str((HERE / "monitor.py").resolve()),
        str((HERE / "tag_monitor.py").resolve()),
    }
    return any(arg in scripts for arg in args)


def find_camera_process_groups(proc_root="/proc"):
    """Find stale Camera Lab process groups by exact partition and command.

    Each launched component has its own session. Matching both the reserved
    Camera Lab GZ partition / ROS domain and a known pipeline command prevents
    this recovery from touching other labs or unrelated ROS processes.
    """
    expected = {
        "GZ_PARTITION": f"scrobot_camera_lab_{os.getuid()}_82",
        "ROS_DOMAIN_ID": "82",
    }
    world_path = str((RESULTS / "world.sdf").resolve())
    groups = {}
    root = Path(proc_root)
    try:
        entries = list(root.iterdir())
    except OSError as exc:
        raise RuntimeError(f"Cannot inspect process table at {root}: {exc}") from exc

    for entry in entries:
        if not entry.name.isdigit():
            continue
        try:
            if entry.stat().st_uid != os.getuid():
                continue
            stat_fields = (entry / "stat").read_text().rsplit(")", 1)[1].split()
            state = stat_fields[0]
            if state in ("Z", "X"):
                continue
            pgid = int(stat_fields[2])
            args = [
                part.decode("utf-8", errors="replace")
                for part in (entry / "cmdline").read_bytes().split(b"\0")
                if part
            ]
            if not _is_camera_lab_process(args, world_path):
                continue
            environment = {}
            for item in (entry / "environ").read_bytes().split(b"\0"):
                if b"=" in item:
                    key, value = item.split(b"=", 1)
                    environment[key.decode(errors="replace")] = value.decode(
                        errors="replace")
            if any(environment.get(key) != value
                   for key, value in expected.items()):
                continue
            groups.setdefault(pgid, []).append(int(entry.name))
        except (FileNotFoundError, ProcessLookupError, PermissionError,
                OSError, ValueError, IndexError):
            # Processes can exit or exec while /proc is being scanned.
            continue
    return {pgid: sorted(pids) for pgid, pids in groups.items()}


def validate_camera_settings(data):
    """Camera Lab policy: always run the RGB and depth sensors together."""
    if not isinstance(data, dict):
        raise ValueError("Invalid camera configuration")
    normalized = dict(data)
    normalized["depth_enabled"] = True
    return validate(normalized)


def proc_tree(pid):
    pending, seen = [int(pid)], set()
    while pending:
        p = pending.pop()
        if p in seen:
            continue
        seen.add(p)
        try:
            pending += [int(x) for x in Path(
                f"/proc/{p}/task/{p}/children").read_text().split()]
        except (OSError, ValueError):
            continue
    return seen


def usage(pid):
    cpu, mem = 0.0, 0
    for child in proc_tree(pid):
        try:
            raw = Path(f"/proc/{child}/stat").read_text().rsplit(")", 1)[1].split()
            cpu += (int(raw[11]) + int(raw[12])) / os.sysconf("SC_CLK_TCK")
            mem += int(raw[21]) * os.sysconf("SC_PAGE_SIZE")
        except (OSError, ValueError, IndexError):
            continue
    return cpu, round(mem / 1e6, 1)


def stop_process(proc):
    return stop_owned_process(proc, timeouts=(2, 2, 1))


# A single Gazebo Transport Node is retained for the full lab-server lifetime.
# This avoids launching a fresh `gz service` client for every sweep waypoint.
_GZ_NODE_ENV_LOCK = threading.Lock()


class GazeboPoseClient:
    """Supervise a separate process that owns the native Gazebo Transport Node.

    Gazebo's Python bindings are native extensions. Keeping them out of the
    HTTP process prevents a transport crash from taking down the dashboard.
    Requests are serialized over a JSON-lines pipe; stderr goes to a lab log.
    """

    STARTUP_TIMEOUT_S = 10.0
    REQUEST_TIMEOUT_S = 24.0

    def __init__(self, environment_factory, log_path):
        self._environment_factory = environment_factory
        self._log_path = Path(log_path)
        self._process = None
        self._log = None
        self._lock = threading.RLock()

    def _read_message(self, timeout_s):
        process = self._process
        if process is None or process.stdout is None:
            raise RuntimeError("Gazebo pose helper is not running")
        ready, _, _ = select.select([process.stdout], [], [], max(0.0, timeout_s))
        if not ready:
            raise TimeoutError("Timed out waiting for Gazebo pose helper response")
        line = process.stdout.readline()
        if not line:
            code = process.poll()
            raise RuntimeError(
                "Gazebo pose helper exited unexpectedly"
                + (f" (exit code {code})" if code is not None else "")
                + f"; inspect {self._log_path}"
            )
        try:
            message = json.loads(line)
        except ValueError as exc:
            raise RuntimeError("Gazebo pose helper returned invalid JSON") from exc
        if not isinstance(message, dict):
            raise RuntimeError("Gazebo pose helper returned a non-object response")
        return message

    def _discard(self):
        process, self._process = self._process, None
        if process is not None:
            try:
                stop_owned_process(process, timeouts=(1, 1, 1))
            except Exception:
                pass
            for stream in (process.stdin, process.stdout):
                if stream is not None:
                    try:
                        stream.close()
                    except OSError:
                        pass
        if self._log is not None:
            try:
                self._log.close()
            except OSError:
                pass
            self._log = None

    def _start(self):
        if self._process is not None and self._process.poll() is None:
            return
        self._discard()
        self._log_path.parent.mkdir(parents=True, exist_ok=True)
        self._log = self._log_path.open("ab")
        try:
            self._process = subprocess.Popen(
                [sys.executable, str(HERE / "gazebo_pose_worker.py")],
                cwd=ROOT,
                env=self._environment_factory(),
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=self._log,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
            ready = self._read_message(self.STARTUP_TIMEOUT_S)
            if ready.get("ready") is not True:
                raise RuntimeError(
                    "Gazebo pose helper could not initialize: "
                    + str(ready.get("error", "unknown startup error"))
                )
        except Exception:
            self._discard()
            raise

    def _request(self, payload, timeout_s=None):
        self._start()
        process = self._process
        try:
            process.stdin.write(json.dumps(payload, allow_nan=False) + "\n")
            process.stdin.flush()
            response = self._read_message(
                self.REQUEST_TIMEOUT_S if timeout_s is None else timeout_s
            )
        except Exception:
            self._discard()
            raise
        if response.get("ok") is not True:
            raise RuntimeError(str(response.get("error", "Gazebo pose helper failed")))
        return response

    def set_pose(self, x, y, yaw):
        with self._lock:
            started = time.monotonic()
            response = self._request({
                "action": "set_pose",
                "x": float(x), "y": float(y), "yaw": float(yaw),
            })
            result = dict(response.get("result") or {})
            result["elapsed_s"] = round(time.monotonic() - started, 4)
            return result

    def invalidate(self):
        with self._lock:
            if self._process is None or self._process.poll() is not None:
                return
            try:
                self._request({"action": "invalidate"}, timeout_s=2.0)
            except Exception:
                self._discard()

    def close(self):
        with self._lock:
            if self._process is not None and self._process.poll() is None:
                try:
                    self._request({"action": "shutdown"}, timeout_s=2.0)
                except Exception:
                    pass
            self._discard()


class Lab:
    def __init__(self):
        RESULTS.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.lifecycle_lock = threading.RLock()
        self.config_errors = {}
        try:
            saved_camera = read_lab_yaml("camera")
        except Exception as exc:
            saved_camera = None
            self.config_errors["camera"] = f"{type(exc).__name__}: {exc}"
        self.settings = validate_camera_settings(saved_camera or dict(DEFAULT))
        self.procs = {}
        self.logs = {}
        self.started_at = None
        self.started_monotonic = None
        self.previous_cpu = {}
        self.previous_time = None
        self.phase = "idle"
        self.error = None
        self.mode = "camera"
        try:
            saved_tags = read_lab_yaml("apriltags")
        except Exception as exc:
            saved_tags = None
            self.config_errors["apriltags"] = f"{type(exc).__name__}: {exc}"
        self.tag = validate_tag(saved_tags or dict(TAG_DEFAULT))
        self.lighting_used = None
        self.tag_epoch = 0
        self.tag_reset_wall = 0.0
        self.sweep_id = 0
        self.sweep_cancel = threading.Event()
        self.sweep = {"state": "idle", "kind": None, "rows": []}
        self._gz_pose_client = None
        self._gz_pose_client_lock = threading.Lock()
        self._pose_command_samples = deque(maxlen=20)
        self._config_status_lock = threading.Lock()
        self._config_status_signature = None
        self._config_status_cache = None
        self._cleanup_thread = None
        # Prime once; normal status polls never reparse unchanged YAML.
        self._configuration_snapshot(force=True)

    def environment(self):
        # Generated plate textures resolve as model://court_apriltags/... in
        # the Camera Lab only. Preserve the sourced ROS/workspace environment.
        env = lab_python_environment(ROOT, overrides={
            "ROS_DOMAIN_ID": "82",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "GZ_PARTITION": f"scrobot_camera_lab_{os.getuid()}_82",
            "GZ_IP": "127.0.0.1",
            "GZ_TRANSPORT_RCVHWM": CAMERA_GZ_TRANSPORT_HWM,
            "GZ_TRANSPORT_SNDHWM": CAMERA_GZ_TRANSPORT_HWM,
            "ROS_LOCALHOST_ONLY": None,
        })
        extra = str(RESULTS / "tag_models")
        env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
            item for item in (extra, env.get("GZ_SIM_RESOURCE_PATH", "")) if item
        )
        return env

    def launch(self, name, args):
        handle = (RESULTS / (name + ".log")).open("wb")
        try:
            p = subprocess.Popen(args, cwd=ROOT, env=self.environment(),
                                 stdout=handle, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        except Exception:
            handle.close()
            raise
        self.procs[name] = p
        self.logs[name] = handle
        if name == "gazebo":
            self.started_at = time.time()
            self.started_monotonic = time.monotonic()

    def open_gazebo_gui(self):
        """Attach a GUI-only Gazebo client to the existing headless server.

        Use the exact environment (notably GZ_PARTITION and model paths)
        of the lab's server. This does not restart or reload the world.
        """
        with self.lock:
            server = self.procs.get("gazebo")
            if server is None or server.poll() is not None:
                raise ValueError(
                    "Start the Camera or AprilTags simulation before opening Gazebo UI"
                )
            client = self.procs.get("gazebo_gui")
            if client is not None and client.poll() is None:
                return {"open": True, "already_open": True}
            env = self.environment()
            if not env.get("DISPLAY") and not env.get("WAYLAND_DISPLAY"):
                raise ValueError(
                    "No graphical desktop display found. Launch the lab from "
                    "the local desktop session, or configure X11/Wayland forwarding."
                )
            if client is not None:
                if not stop_process(client):
                    raise RuntimeError(
                        "Previous Gazebo GUI process group is still running; "
                        "refusing to launch another GUI client"
                    )
                self.procs.pop("gazebo_gui", None)
                log = self.logs.pop("gazebo_gui", None)
                if log is not None:
                    log.close()
            # -g means GUI only. In particular do not pass the world SDF,
            # as that could launch a second Gazebo server.
            self.launch("gazebo_gui", ["gz", "sim", "-g", "-v", "3"])
            return {"open": True, "already_open": False}

    def close_gazebo_gui(self):
        """Close only the GUI client; camera, Gazebo server and ROS nodes stay up."""
        with self.lock:
            client = self.procs.get("gazebo_gui")
            if client is not None and not stop_process(client):
                raise RuntimeError(
                    "Gazebo GUI process group did not terminate; "
                    "the client is still tracked for another cleanup attempt"
                )
            self.procs.pop("gazebo_gui", None)
            log = self.logs.pop("gazebo_gui", None)
            if log is not None:
                log.close()
            self.previous_cpu.pop("gazebo_gui", None)
            return {"open": False, "already_closed": client is None}

    def _cleanup_runtime_fault(self, reason):
        """Latch a runtime fault and clean up without holding the state lock."""
        with self.lock:
            self.phase = "failed"
            self.error = str(reason)
        try:
            self.stop()
        except Exception as exc:
            final_error = f"{reason} Automatic cleanup is incomplete: {exc}"
        else:
            final_error = str(reason)
        with self.lock:
            self.error = final_error
            self.phase = "failed"

    def stop(self):
        with self.lifecycle_lock:
            with self.lock:
                                        self.sweep_cancel.set()
                                        self.sweep_id += 1
                                        failures = []
                                        for name in reversed(list(self.procs)):
                                                proc = self.procs.get(name)
                                                if not stop_process(proc):
                                                        failures.append(f"{name} (PID {getattr(proc, 'pid', 'unknown')})")
                                                        # Keep the Popen handle and log registered. A later Stop
                                                        # can retry cleanup; Start must not overwrite this owner.
                                                        continue
                                                self.procs.pop(name, None)
                                                log = self.logs.pop(name, None)
                                                if log is not None:
                                                        log.close()
                                        if failures:
                                                self.phase = "failed"
                                                self.error = (
                                                        "Could not terminate owned process group(s): "
                                                        + ", ".join(failures)
                                                        + ". A new simulation will not be started."
                                                )
                                                raise RuntimeError(self.error)

                                        # A previous backend instance may have exited before its Popen
                                        # registry was available to this Lab object. Recover only processes
                                        # carrying this Camera Lab's reserved partition and known commands.
                                        stale_groups = find_camera_process_groups()
                                        stale_failures = []
                                        for pgid, members in sorted(stale_groups.items(), reverse=True):
                                                if pgid == os.getpgrp():
                                                        stale_failures.append(
                                                                f"refusing to signal backend group {pgid}")
                                                        continue
                                                if not stop_process_group(pgid, timeouts=(2, 2, 1)):
                                                        stale_failures.append(
                                                                f"PGID {pgid} (PIDs {','.join(map(str, members))})")
                                        if stale_failures:
                                                self.phase = "failed"
                                                self.error = (
                                                        "Could not recover previous Camera Lab process group(s): "
                                                        + ", ".join(stale_failures)
                                                        + ". A new simulation will not be started."
                                                )
                                                raise RuntimeError(self.error)

                                        # Reuse the Transport Node after restart, but discard samples
                                        # from the world that has just stopped.
                                        if self._gz_pose_client is not None:
                                                self._gz_pose_client.invalidate()
                                        (RESULTS / "meter.json").unlink(missing_ok=True)
                                        (RESULTS / "tag_status.json").unlink(missing_ok=True)
                                        (RESULTS / "tag_preview.jpg").unlink(missing_ok=True)
                                        self.previous_cpu.clear()
                                        self.previous_time = None
                                        self.phase = "stopped"
                                        self.sweep = {"state": "idle", "kind": None, "rows": []}
                                        return {"stopped": True}

    def start(self, data):
        cfg = validate_camera_settings(data)
        with self.lifecycle_lock:
            self.stop()
            with self.lock:
                                                self.settings = cfg
                                                self.mode = "camera"
                                                self.error = None
                                                try:
                                                        light_settings = lighting_calibration()
                                                        path = world(cfg, RESULTS / "world.sdf", lighting=light_settings)
                                                        cap_world(path, path, read_speed("camera"))
                                                        self.lighting_used = light_settings
                                                        # Gazebo is headless; no GUI, controllers, tags or YOLO.
                                                        self.launch("gazebo", ["gz", "sim", "-r", "-s", "-v", "3", path])
                                                        topics = ["/camera_lab/color"]
                                                        if cfg["depth_enabled"]:
                                                                topics.append("/camera_lab/depth")
                                                        self.launch("image_bridge", [
                                                                "ros2", "run", "ros_gz_image", "image_bridge", *topics,
                                                                "--ros-args", "-p", "qos:=sensor_data"
                                                        ])
                                                        self.launch("monitor", [
                                                                sys.executable, str(HERE / "monitor.py"),
                                                                str(RESULTS / "meter.json"),
                                                                "true" if cfg["depth_enabled"] else "false"
                                                        ])
                                                        self.phase = "starting"
                                                except (OSError, ValueError) as exc:
                                                        self.error = str(exc)
                                                        self.stop()
                                                        self.phase = "failed"
                                                        raise
                                                return {"started": True, "settings": dict(cfg)}

    def _write_tag_control_snapshot(self):
        """Persist the current pose without opening a new accuracy epoch."""
        file = RESULTS / "tag_control.json"
        temp = file.with_suffix(".tmp")
        temp.write_text(json.dumps({
            "epoch": self.tag_epoch, "tag": self.tag, "camera": self.settings,
            "changed_wall": self.tag_reset_wall,
        }))
        temp.replace(file)

    def write_tag_control(self):
        """Start a new accuracy window after a manual pose/configuration change."""
        self.tag_epoch += 1
        self.tag_reset_wall = time.time()
        self._write_tag_control_snapshot()
        (RESULTS / "tag_status.json").unlink(missing_ok=True)
        (RESULTS / "tag_preview.jpg").unlink(missing_ok=True)
        (RESULTS / "tag_trajectory.json").unlink(missing_ok=True)
        (RESULTS / "tag_trajectory.tmp").unlink(missing_ok=True)

    def _write_sweep_trajectory(self, trajectory):
        path = RESULTS / "tag_trajectory.json"
        temp = path.with_suffix(".tmp")
        temp.write_text(json.dumps(trajectory, allow_nan=False))
        temp.replace(path)

    def start_tags(self, data):
        if not isinstance(data, dict) or set(data) != {"camera", "tag"}:
            raise ValueError("Specify camera and tag configurations")
        cfg = validate_camera_settings(data["camera"])
        tag = validate_tag(data["tag"])
        with self.lifecycle_lock:
            self.stop()
            with self.lock:
                                                self.settings = cfg
                                                self.tag = tag
                                                self.mode = "apriltags"
                                                self.error = None
                                                try:
                                                        # Generate current genuine 16h5 tag textures and meshes. Never
                                                        # change production model files or court_landmarks.yaml.
                                                        light_settings = lighting_calibration()
                                                        model, params = generate_tags(tag, RESULTS)
                                                        path = tag_world(cfg, tag, RESULTS / "world.sdf", model,
                                                                                          lighting=light_settings)
                                                        cap_world(path, path, read_speed("camera"))
                                                        self.lighting_used = light_settings
                                                        detector = detector_yaml(
                                                                tag, RESULTS / "tag_detector.yaml")
                                                        bridge_cfg = camera_info_bridge_yaml(
                                                                RESULTS / "camera_info_bridge.yaml")
                                                        self.write_tag_control()
                                                        self.launch("gazebo", [
                                                                "gz", "sim", "-r", "-s", "-v", "3", path])
                                                        topics = ["/camera_lab/color"]
                                                        if cfg["depth_enabled"]:
                                                                topics.append("/camera_lab/depth")
                                                        self.launch("image_bridge", [
                                                                "ros2", "run", "ros_gz_image", "image_bridge", *topics,
                                                                "--ros-args", "-p", "qos:=sensor_data"])
                                                        self.launch("info_bridge", [
                                                                "ros2", "run", "ros_gz_bridge", "parameter_bridge",
                                                                "--ros-args", "-p", f"config_file:={bridge_cfg}"])
                                                        self.launch("monitor", [
                                                                sys.executable, str(HERE / "monitor.py"),
                                                                str(RESULTS / "meter.json"),
                                                                "true" if cfg["depth_enabled"] else "false"])
                                                        self.launch("tag_monitor", [
                                                                sys.executable, str(HERE / "tag_monitor.py"), str(RESULTS)])
                                                        self.launch("detector", [
                                                                "ros2", "run", "apriltag_ros", "apriltag_node",
                                                                "--ros-args", "--params-file", str(detector),
                                                                "-r", "__node:=apriltag",
                                                                "-r", "image_rect:=/camera_lab/tag/image_rect",
                                                                "-r", "camera_info:=/camera_lab/tag/camera_info",
                                                                "-r", "detections:=/camera_lab/detections"])
                                                        self.phase = "starting"
                                                except (OSError, ValueError, subprocess.CalledProcessError,
                                                                subprocess.TimeoutExpired) as exc:
                                                        self.error = str(exc)
                                                        self.stop()
                                                        self.phase = "failed"
                                                        raise
                                                return {"started": True, "mode": "apriltags",
                                                                "tag": self.tag, "camera": dict(cfg),
                                                                "camera_source": "selected camera controls",
                                                                "lighting_source": str(lab_yaml_path("lighting")),
                                                                "tag_mount_radius": mount_radius(tag["size"]),
                                                                "world": path}

    def update_all_tag_geometry(self, data):
        """Apply common size/height to IDs 0-3 in one scene restart."""
        if not isinstance(data, dict) or set(data) != {"size", "height"}:
            raise ValueError("Specify the shared tag size and height")
        with self.lifecycle_lock:
            with self.lock:
                if self.mode != "apriltags":
                    raise ValueError("Start AprilTags Lab before applying geometry")
                if self.sweep.get("state") == "running":
                    raise ValueError(
                        "Finish or cancel the active sweep before applying tag geometry"
                    )
                tag = validate_tag({**self.tag, **data})
                camera = dict(self.settings)
            result = self.start_tags({"camera": camera, "tag": tag})
            return {
                "updated_tag_ids": [0, 1, 2, 3],
                "size": tag["size"], "height": tag["height"],
                "mount_radius": mount_radius(tag["size"]),
                "restarted": True, "epoch": self.tag_epoch,
                "world": result["world"],
            }

    def save_lab_camera_yaml(self, data):
        """Save the selected camera settings; never publish production here."""
        with self.lock:
            cfg = validate_camera_settings(data)
            path = save_lab_yaml("camera", cfg, validator=validate)
            return {"saved": str(path), "settings": cfg}

    def save_lab_apriltags_yaml(self, data):
        """Save shared tag geometry, test pose/noise and production range policy."""
        with self.lock:
            tag = validate_tag(data)
            path = save_lab_yaml("apriltags", tag, validator=validate_tag)
            return {"saved": str(path), "tag": tag,
                    "shared_tag_ids": [0, 1, 2, 3]}

    def publish_tag_configuration(self):
        """Publish only saved AprilTags YAML: geometry and localization/approach policy."""
        with self.lock:
            config = read_lab_yaml("apriltags")
            if config is None:
                raise ValueError("Save AprilTags Lab YAML before publishing to main simulation")
            tag = validate_tag(config)
            result = publish_tag_geometry(tag)
            return {**result, "source_yaml": str(lab_yaml_path("apriltags"))}

    @staticmethod
    def parse_gazebo_model_pose(output):
        """Parse the world XYZ / RPY pair printed by the Gazebo model CLI."""
        lines = str(output).splitlines()
        header = next((i for i, line in enumerate(lines)
                       if "Pose" in line and "XYZ" in line and "RPY" in line), None)
        if header is None:
            raise RuntimeError("Gazebo model read-back did not include a pose")
        rows = []
        for line in lines[header + 1:]:
            line = line.strip()
            if not line:
                continue
            if not line.startswith("[") or "]" not in line:
                if rows:
                    break
                continue
            values = [part.strip() for part in line.strip("[]").split("|")]
            if len(values) < 3:
                values = re.findall(
                    r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?",
                    line,
                )
            try:
                numbers = [float(value) for value in values[:3]]
            except ValueError:
                continue
            if len(numbers) == 3 and all(math.isfinite(value) for value in numbers):
                rows.append(numbers)
            if len(rows) == 2:
                break
        if len(rows) != 2:
            raise RuntimeError("Gazebo model read-back did not include XYZ and RPY rows")
        xyz, rpy = rows
        return {
            "robot_x": xyz[0], "robot_y": xyz[1], "robot_z": xyz[2],
            "robot_yaw": math.degrees(rpy[2]),
        }

    def read_gazebo_robot_pose(self):
        result = subprocess.run(
            ["gz", "model", "-m", "camera_rig", "--pose"],
            env=self.environment(), text=True, capture_output=True, timeout=5,
        )
        if result.returncode:
            raise RuntimeError("Unable to read back Gazebo camera rig pose: " +
                               (result.stdout + result.stderr)[-400:])
        return self.parse_gazebo_model_pose(result.stdout)

    def _get_gazebo_pose_client(self):
        with self._gz_pose_client_lock:
            if self._gz_pose_client is None:
                self._gz_pose_client = GazeboPoseClient(
                    self.environment, RESULTS / "gazebo_pose_worker.log"
                )
            return self._gz_pose_client

    def _pose_command_estimate(self):
        """Median verified pose-command latency, or a conservative cold-start estimate."""
        values = sorted(self._pose_command_samples)
        if not values:
            return 1.0
        middle = len(values) // 2
        if len(values) % 2:
            return float(values[middle])
        return (float(values[middle - 1]) + float(values[middle])) / 2.0

    def close(self):
        """Terminate the native Transport helper when the HTTP server exits."""
        with self.lifecycle_lock:
            if self._gz_pose_client is not None:
                self._gz_pose_client.close()
                self._gz_pose_client = None

    def gz_set_robot_pose(self, tag):
        """Set and verify the camera-rig pose through one persistent client."""
        p = self.procs.get("gazebo")
        if self.mode != "apriltags" or p is None or p.poll() is not None:
            raise ValueError("Start the AprilTags court simulation first")
        yaw = math.radians(tag["robot_yaw"])
        verification = self._get_gazebo_pose_client().set_pose(
            tag["robot_x"], tag["robot_y"], yaw
        )
        self._pose_command_samples.append(float(verification.get("elapsed_s", 0.0)))
        return {
            **verification,
            "robot_x": float(tag["robot_x"]),
            "robot_y": float(tag["robot_y"]),
            "robot_z": 0.0,
            "robot_yaw": float(tag["robot_yaw"]),
        }

    def place_robot(self, data):
        if not isinstance(data, dict) or set(data) != {
            "robot_x", "robot_y", "robot_yaw", "tag_id"
        }:
            raise ValueError("Pose requires robot_x, robot_y, robot_yaw, tag_id")
        with self.lifecycle_lock:
            with self.lock:
                if self.sweep.get("state") == "running":
                    raise ValueError(
                        "Cancel the active waypoint sweep before moving the robot manually"
                    )
                new = validate_tag({**self.tag, **data})
                if self.mode != "apriltags":
                    raise ValueError("Start the AprilTags court simulation first")
            # Keep status polls responsive while Gazebo applies and verifies the pose.
            gazebo_pose = self.gz_set_robot_pose(new)
            with self.lock:
                self.tag = new
                self.write_tag_control()
                return {"tag": dict(self.tag), "epoch": self.tag_epoch,
                        "accuracy_reset": True, "gazebo_pose": gazebo_pose}

    def set_noise(self, data):
        if not isinstance(data, dict) or set(data) != {"noise_sigma"}:
            raise ValueError("Use noise_sigma in pixel levels")
        with self.lock:
            if self.mode != "apriltags":
                raise ValueError("Start AprilTags Lab before adjusting noise")
            if self.sweep.get("state") == "running":
                raise ValueError("Do not change RGB noise during an accuracy sweep")
            self.tag = validate_tag({**self.tag, **data})
            self.write_tag_control()
            return {"tag": dict(self.tag), "epoch": self.tag_epoch,
                    "accuracy_reset": True}

    def begin_sweep(self, data):
        if not isinstance(data, dict) or set(data) != {
            "kind", "tag_id", "distance_min", "distance_max",
            "distance_step", "fixed_distance", "angle_min",
            "angle_max", "angle_step", "settling_time_s",
        }:
            raise ValueError("Incomplete distance or heading sweep settings")
        kind = data["kind"]
        if kind not in ("distance", "heading"):
            raise ValueError("Sweep kind must be distance or heading")
        tag_id = data["tag_id"]
        if type(tag_id) is not int or tag_id not in (0, 1, 2, 3):
            raise ValueError("Select tag ID 0, 1, 2 or 3")
        if kind == "distance":
            xs = sweep_values(
                data["distance_min"], data["distance_max"], data["distance_step"]
            )
            if not .4 <= xs[0] < xs[-1] <= 12:
                raise ValueError("Distance sweep must stay within 0.4..12.0 m")
        else:
            xs = sweep_values(
                data["angle_min"], data["angle_max"], data["angle_step"]
            )
            if not -90 <= xs[0] < xs[-1] <= 90:
                raise ValueError("Angle offset sweep must stay within ±90°")
        fixed = data["fixed_distance"]
        settling_time = data["settling_time_s"]
        if (isinstance(fixed, bool) or not isinstance(fixed, (int, float))
                or not math.isfinite(float(fixed)) or not .4 <= fixed <= 12):
            raise ValueError("Fixed heading-sweep distance must be 0.4..12 m")
        if (isinstance(settling_time, bool)
                or not isinstance(settling_time, (int, float))
                or not math.isfinite(float(settling_time))
                or not 0.2 <= settling_time <= 10.0):
            raise ValueError("Settling time per step must be 0.2..10 seconds")

        with self.lifecycle_lock:
            with self.lock:
                if self.mode != "apriltags" or self.phase != "streaming":
                    raise ValueError("Wait for live AprilTag camera streaming first")
                if self.sweep.get("state") == "running":
                    raise ValueError("A sweep is already running")
                observed = self.tag_status()
                if not observed.get("camera_info_valid"):
                    raise ValueError(
                        "CameraInfo is not ready; check AprilTags Lab pipeline status"
                    )
                if observed.get("detector_frames", 0) < 3:
                    raise ValueError(
                        "AprilTag detector has not processed at least 3 frames. "
                        "Fix detector messages first; a distance sweep would "
                        "otherwise contain only missing data."
                    )
                for value in xs:
                    head_on_pose(
                        tag_id, value if kind == "distance" else float(fixed),
                        self.tag, 0 if kind == "distance" else value,
                    )
                initial = head_on_pose(
                    tag_id,
                    xs[0] if kind == "distance" else float(fixed),
                    self.tag,
                    0 if kind == "distance" else xs[0],
                )
                initial_tag = validate_tag(
                    {**self.tag, **initial, "tag_id": tag_id}
                )

            # The lifecycle lock prevents a stop/restart, while the state lock
            # remains free for /api/status during the native request.
            self.gz_set_robot_pose(initial_tag)

            with self.lock:
                self.tag = initial_tag
                self.write_tag_control()
                self.sweep_cancel = threading.Event()
                self.sweep_id += 1
                session = self.sweep_id
                started = time.monotonic()
                pose_command_estimate = self._pose_command_estimate()
                estimated_total = round(
                    len(xs) * float(settling_time) + 0.6
                    + max(0, len(xs) - 1) * pose_command_estimate, 3
                )
                initial_pose = {
                    "t": started, "x": initial["robot_x"],
                    "y": initial["robot_y"], "yaw": initial["robot_yaw"],
                }
                first_hold_end = {
                    **initial_pose, "t": started + float(settling_time),
                }
                trajectory = {
                    "session": session, "kind": kind,
                    "start_monotonic": started, "active": True,
                    "poses": [initial_pose, first_hold_end],
                }
                self._write_sweep_trajectory(trajectory)
                self.sweep = {
                    "state": "running", "kind": kind, "tag_id": tag_id,
                    "rows": [], "samples": [],
                    "settling_time_s": float(settling_time),
                    "estimated_pose_command_s_per_move": round(
                        pose_command_estimate, 3
                    ),
                    "estimated_total_s": estimated_total,
                    "total_steps": len(xs), "current_step": 0,
                    "current_value": xs[0],
                    "elapsed_s": 0.0, "step_elapsed_s": 0.0,
                    "progress_pct": 0.0,
                    "current": 0.0, "total": estimated_total,
                    "sample_count": 0, "error": None, "file": None,
                    "unit": "m" if kind == "distance" else "deg",
                }
                worker = threading.Thread(
                    target=self._run_sweep,
                    args=(session, self.sweep_cancel, kind, tag_id, xs,
                          float(fixed), float(settling_time), started),
                    daemon=True,
                )
                worker.start()
                return {
                    "started": True, "points": len(xs), "kind": kind,
                    "settling_time_s": float(settling_time),
                    "estimated_pose_command_s_per_move": round(
                        pose_command_estimate, 3
                    ),
                    "estimated_total_s": estimated_total,
                    "unit": "m" if kind == "distance" else "deg",
                    "continuous": False,
                }

    def cancel_sweep(self):
        with self.lock:
            self.sweep_cancel.set()
            if self.sweep.get("state") == "running":
                self.sweep["state"] = "cancelled"
                path = RESULTS / "tag_trajectory.json"
                try:
                    trajectory = json.loads(path.read_text())
                    trajectory["active"] = False
                    self._write_sweep_trajectory(trajectory)
                except (OSError, ValueError, TypeError):
                    pass
                self._write_tag_control_snapshot()
            return {"cancelled": True}

    def _set_sweep_pose_if_current(self, session, cancelled, pose):
        """Serialize a waypoint command against Stop/Restart without blocking status."""
        with self.lifecycle_lock:
            with self.lock:
                if (cancelled.is_set() or session != self.sweep_id
                        or self.mode != "apriltags"
                        or self.phase not in ("starting", "streaming")):
                    return False
                gazebo = self.procs.get("gazebo")
                if gazebo is None or gazebo.poll() is not None:
                    return False
            self.gz_set_robot_pose(pose)
            return True

    def _run_sweep(self, session, cancelled, kind, tag_id, values, fixed,
                   settling_time, started):
        """Visit each interpolation waypoint, hold, and collect its pose samples."""
        trajectory = {
            "session": session, "kind": kind, "start_monotonic": started,
            "active": True, "poses": [],
        }
        try:
            config = dict(self.tag)
            first_pose = head_on_pose(
                tag_id,
                values[0] if kind == "distance" else fixed,
                config,
                0 if kind == "distance" else values[0],
            )
            trajectory["poses"] = [
                {"t": started, "x": first_pose["robot_x"],
                 "y": first_pose["robot_y"], "yaw": first_pose["robot_yaw"]},
                {"t": started + settling_time, "x": first_pose["robot_x"],
                 "y": first_pose["robot_y"], "yaw": first_pose["robot_yaw"]},
            ]
            last_sequence = 0
            period = 0.10
            unit = "m" if kind == "distance" else "deg"

            def collect_samples(step_index, parameter, step_start):
                nonlocal last_sequence
                measured = self.tag_status()
                step_elapsed = max(0.0, step_start - started)
                for sample in measured.get("robot_pose_samples", []):
                    sequence = sample.get("seq", 0)
                    try:
                        sample_elapsed = float(sample.get("elapsed_s", -1))
                    except (TypeError, ValueError):
                        continue
                    if (isinstance(sequence, int) and sequence > last_sequence
                            and sample_elapsed >= step_elapsed - 0.02):
                        saved = dict(sample)
                        saved["step"] = step_index + 1
                        saved["sweep_value"] = float(parameter)
                        saved["sweep_unit"] = unit
                        self.sweep["samples"].append(saved)
                        last_sequence = sequence
                self.sweep["sample_count"] = len(self.sweep["samples"])

            for step_index, parameter in enumerate(values):
                if cancelled.is_set():
                    return
                pose = head_on_pose(
                    tag_id,
                    parameter if kind == "distance" else fixed,
                    config,
                    0 if kind == "distance" else parameter,
                )
                if step_index == 0:
                    step_started = started
                else:
                    try:
                        if not self._set_sweep_pose_if_current(
                                session, cancelled, {**pose, "tag_id": tag_id}):
                            return
                    except Exception as exc:
                        raise RuntimeError(
                            f"Cannot set robot pose at {parameter:.3f} {unit}: {exc}"
                        ) from exc
                    step_started = time.monotonic()

                with self.lock:
                    if session != self.sweep_id or cancelled.is_set():
                        return
                    self.tag = validate_tag({**self.tag, **pose, "tag_id": tag_id})
                    if step_index > 0:
                        hold_end = step_started + settling_time
                        trajectory["poses"].extend([
                            {"t": step_started, "x": pose["robot_x"],
                             "y": pose["robot_y"], "yaw": pose["robot_yaw"]},
                            {"t": hold_end, "x": pose["robot_x"],
                             "y": pose["robot_y"], "yaw": pose["robot_yaw"]},
                        ])
                        self._write_sweep_trajectory(trajectory)
                    self.sweep["current_step"] = step_index + 1
                    self.sweep["current_value"] = float(parameter)
                    self.sweep["step_elapsed_s"] = 0.0

                step_end = step_started + settling_time
                while True:
                    if cancelled.is_set():
                        return
                    now = time.monotonic()
                    with self.lock:
                        if session != self.sweep_id:
                            return
                        collect_samples(step_index, parameter, step_started)
                        elapsed = max(0.0, now - started)
                        step_elapsed = min(
                            settling_time, max(0.0, now - step_started)
                        )
                        completed_before = step_index * settling_time
                        completed_time = completed_before + step_elapsed
                        estimate = self.sweep["estimated_total_s"]
                        self.sweep["elapsed_s"] = elapsed
                        self.sweep["step_elapsed_s"] = step_elapsed
                        self.sweep["current"] = step_elapsed
                        self.sweep["progress_pct"] = min(
                            99.5, 100.0 * completed_time / estimate
                        )
                    remaining = step_end - time.monotonic()
                    if remaining <= 0:
                        break
                    if cancelled.wait(min(period, remaining)):
                        return

                with self.lock:
                    if session != self.sweep_id or cancelled.is_set():
                        return
                    collect_samples(step_index, parameter, step_started)

            # Keep the last waypoint stationary while the final in-flight
            # image/TF messages arrive; this drain is included in the estimate.
            final_pose = head_on_pose(
                tag_id,
                values[-1] if kind == "distance" else fixed,
                config,
                0 if kind == "distance" else values[-1],
            )
            grace_started = time.monotonic()
            grace_end = grace_started + 0.6
            with self.lock:
                if session != self.sweep_id or cancelled.is_set():
                    return
                trajectory["poses"].append({
                    "t": grace_started, "x": final_pose["robot_x"],
                    "y": final_pose["robot_y"], "yaw": final_pose["robot_yaw"],
                })
                self._write_sweep_trajectory(trajectory)
                self.sweep["current_step"] = len(values)
            while time.monotonic() < grace_end and not cancelled.is_set():
                with self.lock:
                    if session != self.sweep_id:
                        return
                    collect_samples(len(values) - 1, values[-1], grace_started)
                    self.sweep["elapsed_s"] = max(
                        0.0, time.monotonic() - started
                    )
                if cancelled.wait(0.10):
                    return

            with self.lock:
                if session != self.sweep_id or cancelled.is_set():
                    return
                self.sweep["elapsed_s"] = max(0.0, time.monotonic() - started)
                self.sweep["current"] = settling_time
                self.sweep["step_elapsed_s"] = settling_time
                self.sweep["progress_pct"] = 100.0
                trajectory["active"] = False
                self._write_sweep_trajectory(trajectory)
                self._write_tag_control_snapshot()
                report = {
                    "created_utc": datetime.now(timezone.utc).isoformat(),
                    "kind": kind, "tag_id": tag_id,
                    "camera": dict(self.settings), "tag": dict(self.tag),
                    "settling_time_s": settling_time,
                    "estimated_pose_command_s_per_move": self.sweep[
                        "estimated_pose_command_s_per_move"
                    ],
                    "estimated_total_s": self.sweep["estimated_total_s"],
                    "total_steps": len(values),
                    "trajectory": trajectory["poses"],
                    "samples": self.sweep["samples"],
                    "localization_tag_ids": [0, 1, 2, 3],
                    "accuracy_definition": (
                        "Each generated sweep waypoint is commanded as a stationary "
                        "pose. The camera and detector are held at that pose for the "
                        "configured per-step settling interval while valid TF "
                        "candidates from the same image are fused into robot-pose samples. Those "
                        "samples are compared against the time-interpolated stationary "
                        "waypoint trajectory. Missing detections are gaps, never "
                        "zero-error."
                    ),
                }
                folder = RESULTS / "tag_sweeps"
                folder.mkdir(parents=True, exist_ok=True)
                filename = folder / (
                    f'apriltag_{kind}_' + datetime.now(timezone.utc).strftime(
                        "%Y%m%dT%H%M%S%fZ") + '.json')
                report["run_metadata"] = run_metadata(
                    "camera", "apriltag_sweep", filename.stem,
                    outcome="completed", created_at_utc=report["created_utc"])
                write_result(filename, report)
                self.sweep["file"] = str(filename)
                self.sweep["state"] = "complete"
        except Exception as exc:
            with self.lock:
                if session == self.sweep_id:
                    trajectory["active"] = False
                    try:
                        self._write_sweep_trajectory(trajectory)
                        self._write_tag_control_snapshot()
                    except OSError:
                        pass
                    self.sweep["state"] = "failed"
                    self.sweep["error"] = str(exc)

    def tag_status(self):
        path = RESULTS / "tag_status.json"
        try:
            data = json.loads(path.read_text())
            if time.time()-data.get("updated_wall",0)>3:
                return {}
            # A previously sampled pose may still be in the latest file
            # for a timer tick after Gazebo has already moved the robot.
            if data.get("epoch") != self.tag_epoch:
                return {}
            return data
        except (OSError, ValueError, TypeError):
            return {}

    def monitor(self):
        path = RESULTS / "meter.json"
        try:
            data = json.loads(path.read_text())
            if time.time() - data["updated_wall"] > 3:
                return {}
            return data
        except (OSError, ValueError, KeyError):
            return {}

    def resources(self):
        now = time.monotonic()
        dt = now - self.previous_time if self.previous_time else 0
        current, out = {}, {}
        for name, proc in self.procs.items():
            if proc.poll() is not None:
                continue
            total, mb = usage(proc.pid)
            current[name] = total
            prior = self.previous_cpu.get(name)
            cpu = max(0, (total - prior) / dt * 100) if prior is not None and dt > .2 else None
            out[name] = {
                "cpu_pct": round(cpu, 1) if cpu is not None else None,
                "memory_mb": mb, "pid": proc.pid
            }
        self.previous_cpu = current
        self.previous_time = now
        return out

    def _configuration_snapshot(self, force=False):
        """Return cached YAML/publication state; reparse only after file changes."""
        paths = {
            "camera": lab_yaml_path("camera"),
            "apriltags": lab_yaml_path("apriltags"),
            "lighting": lab_yaml_path("lighting"),
            "lighting_legacy": ROOT / "src/scrobot_simulation/config/lighting_lab.yaml",
            "landmarks": TAG_LANDMARKS,
            "detector": TAG_DETECTOR,
        }
        signature = []
        for name, path in paths.items():
            try:
                stat = path.stat()
                signature.append((name, stat.st_mtime_ns, stat.st_size))
            except OSError:
                signature.append((name, None, None))
        signature = tuple(signature)

        with self._config_status_lock:
            if (not force and self._config_status_cache is not None
                    and signature == self._config_status_signature):
                return copy.deepcopy(self._config_status_cache)

            errors = {}
            camera = None
            tags = None
            lighting = None
            try:
                camera = read_lab_yaml("camera")
                if camera is not None:
                    camera = validate_camera_settings(camera)
            except Exception as exc:
                errors["camera"] = f"{type(exc).__name__}: {exc}"
            try:
                tags = read_lab_yaml("apriltags")
                if tags is not None:
                    tags = validate_tag(tags)
            except Exception as exc:
                errors["apriltags"] = f"{type(exc).__name__}: {exc}"
            try:
                lighting = lighting_calibration()
            except Exception as exc:
                errors["lighting"] = f"{type(exc).__name__}: {exc}"

            if tags is not None:
                try:
                    publication = tag_publish_status(tags)
                except Exception as exc:
                    publication = {
                        "matches_lab": False,
                        "paths": [str(TAG_LANDMARKS), str(TAG_DETECTOR)],
                        "error": f"{type(exc).__name__}: {exc}",
                    }
            else:
                publication = {
                    "matches_lab": False, "error": None, "paths": [],
                    "message": "Save AprilTags Lab YAML first",
                }

            snapshot = {
                "camera": camera,
                "apriltags": tags,
                "lighting": lighting,
                "tag_publication": publication,
                "errors": errors,
            }
            self._config_status_signature = signature
            self._config_status_cache = snapshot
            self.config_errors = dict(errors)
            return copy.deepcopy(snapshot)

    def status(self):
        with self.lock:
            obs = self.monitor()
            running = {
                name: proc.poll() is None
                for name, proc in self.procs.items()
            }
            required = ["gazebo", "image_bridge", "monitor"]
            if self.mode == "apriltags":
                required.extend(["info_bridge", "tag_monitor", "detector"])

            fault_reason = None
            if self.phase in ("starting", "streaming") and self.procs:
                dead = [
                    name for name in required
                    if name not in running or not running[name]
                ]
                if dead:
                    if "gazebo" in dead:
                        fault_reason = "Gazebo process exited. Check gazebo.log."
                    else:
                        fault_reason = (
                            "Camera/AprilTag pipeline process exited: "
                            + ", ".join(dead) + ". Inspect the component logs."
                        )
            elif self.phase == "failed" and self.procs:
                # Retry cleanup if a previous termination attempt could not
                # stop every owned process group.
                fault_reason = self.error or "Camera Lab runtime is failed."

            if fault_reason:
                self._cleanup_runtime_fault(fault_reason)
                running = {
                    name: proc.poll() is None
                    for name, proc in self.procs.items()
                }
                obs = self.monitor() if self.procs else {}

            if self.phase in ("starting", "streaming") and obs:
                rgb = obs.get("streams", {}).get("color") or {}
                if rgb.get("last_age_s") is not None and rgb["last_age_s"] < 2:
                    self.phase = "streaming"

            tag_obs = self.tag_status() if self.mode == "apriltags" else {}
            gui = self.procs.get("gazebo_gui")
            gui_state = {
                "running": gui is not None and gui.poll() is None,
                "exit_code": gui.poll() if gui is not None else None,
                "display_available": bool(os.environ.get("DISPLAY")
                                          or os.environ.get("WAYLAND_DISPLAY")),
            }
            pipeline_hint = None
            if self.mode == "apriltags" and self.phase == "streaming":
                received = tag_obs.get("rgb_frames") or 0
                paired = tag_obs.get("paired_frames") or 0
                messages = tag_obs.get("detector_frames") or 0
                if received > 10 and paired == 0:
                    pipeline_hint = (
                        "RGB frames are received, but no paired CameraInfo "
                        "is being published. Check CameraInfo dimensions and bridge."
                    )
                elif paired > 10 and not tag_obs.get("image_subscribers"):
                    pipeline_hint = (
                        "No AprilTag subscriber on /camera_lab/tag/image_rect. "
                        "Check detector remappings and detector.log."
                    )
                elif paired > 10 and not tag_obs.get("info_subscribers"):
                    pipeline_hint = (
                        "No AprilTag subscriber on /camera_lab/tag/camera_info. "
                        "Check detector remappings and detector.log."
                    )
                elif paired > 10 and messages == 0:
                    pipeline_hint = (
                        "RGB and CameraInfo are being published as stamped pairs "
                        "but the detector has returned no messages. Inspect "
                        "detector.log and check ROS QoS/topic connectivity."
                    )
                elif messages > 0 and (tag_obs.get("detected_frames") or 0) > 0 and not (tag_obs.get("pose_frames") or 0):
                    if (tag_obs.get("tf_tag_messages") or 0) == 0:
                        pipeline_hint = (
                            "AprilTag IDs are detected, but no observed_tag_* TF "
                            "poses arrived. Check detector pose estimation and "
                            "CameraInfo P/intrinsics; RMSE needs measured 3D poses."
                        )
                    elif (tag_obs.get("tf_parent_rejected") or 0) > 0:
                        pipeline_hint = (
                            "AprilTag TF poses arrived, but their parent frame "
                            "does not match the actual RGB optical image frame. Image frame: "
                            + str(tag_obs.get("last_image_frame")) + "; TF parent: "
                            + str(tag_obs.get("tf_last_parent"))
                            + ". RMSE is withheld to avoid comparing unlike frames."
                        )
                    else:
                        pipeline_hint = (
                            "AprilTag IDs were detected, but no valid same-image "
                            "TF candidates were accepted for robot-pose reconstruction. "
                            "Check detected-tag child frames, image timestamps and "
                            "the camera optical frame."
                        )
                elif messages > 10 and not (tag_obs.get("detected_frames") or 0):
                    pipeline_hint = (
                        "Detector is processing synchronized frames but no configured "
                        "AprilTag IDs (0–3) have been detected. Robot-pose RMSE needs "
                        "at least one detected tag with a valid matching TF. Check "
                        "camera POV, tag visibility/orientation, size, lighting and noise."
                    )
                elif messages > 0:
                    pipeline_hint = "AprilTag detector is processing synchronized frames."
            logs = {}
            for name in ("gazebo", "gazebo_gui", "image_bridge", "info_bridge",
                         "monitor", "tag_monitor", "detector"):
                path = RESULTS / (name + ".log")
                if path.is_file():
                    logs[name] = clean_tail(path, 1800)
            saved_camera = read_lab_yaml("camera")
            saved_tags_raw = read_lab_yaml("apriltags")
            # Normalize older saved YAML that predates the production
            # localization/approach fields before comparing or publishing.
            saved_tags = (
                validate_tag(saved_tags_raw)
                if saved_tags_raw is not None else None
            )
            gazebo_process = self.procs.get("gazebo")
            rgb = (obs.get("streams") or {}).get("color") or {}
            runtime_contract = runtime_status(
                gazebo_process,
                started_at=self.started_at,
                started_monotonic=self.started_monotonic,
                checks={
                    "rgb_camera_stream": {
                        "ready": rgb.get("last_age_s") is not None and rgb["last_age_s"] < 2.0,
                        "message": "Waiting for fresh Camera Lab RGB frames.",
                    },
                    "apriltag_pipeline": {
                        "ready": self.mode != "apriltags" or (
                            self.phase == "streaming" and not any(
                                name in running and not running[name]
                                for name in ("image_bridge", "info_bridge", "tag_monitor", "detector")
                            )
                        ),
                        "required": self.mode == "apriltags",
                        "message": "Waiting for the AprilTag detector pipeline.",
                    },
                },
                error=self.error,
                log_ref=RESULTS / "gazebo.log",
                startup_timeout_s=45.0,
            )
            return {
                "runtime_contract": runtime_contract,
                "lab_yaml": {
                    "camera": {"path": str(lab_yaml_path("camera")),
                               "saved": saved_camera is not None,
                               "matches_running": saved_camera == self.settings},
                    "apriltags": {"path": str(lab_yaml_path("apriltags")),
                                  "saved": saved_tags is not None,
                                  "matches_running": saved_tags == self.tag},
                    "lighting": {"path": str(lab_yaml_path("lighting")),
                                 "source": "Lighting Lab saved YAML",
                                 "lights": (
                                     self.lighting_used["lights"]["rows"] *
                                     self.lighting_used["lights"]["cols"]
                                 ) if self.lighting_used else None,
                                 "loaded": self.lighting_used is not None,
                                 "saved_changed_since_start": (
                                     self.lighting_used is not None and
                                     self.lighting_used != lighting_calibration()
                                 )},
                },
                "phase": self.phase,
                "error": self.error,
                "mode": self.mode,
                "tag": dict(self.tag),
                "tag_mount_radius": mount_radius(self.tag["size"]),
                "venue": dict(VENUE),
                "tags": {str(i): tag_pose(i, self.tag) for i in range(4)},
                "tag_observation": tag_obs,
                "tag_epoch": self.tag_epoch,
                "tag_pipeline_hint": pipeline_hint,
                "tag_publication": (
                    tag_publish_status(validate_tag(saved_tags))
                    if saved_tags is not None else {
                        "matches_lab": False, "error": None,
                        "paths": [], "message": "Save AprilTags Lab YAML first",
                    }
                ),
                "sweep": dict(self.sweep),
                "settings": self.settings,
                "expected": expected_mb_s(self.settings),
                "monitor": obs,
                "resources": self.resources(),
                "processes": running,
                "gazebo_gui": gui_state,
                "logs": logs,
            }

    def check_measurement(self):
        if self.phase != "streaming":
            raise ValueError("Start Camera Lab and receive image messages first")
        streams = self.monitor().get("streams") or {}
        for name, res, fps in (
            ("color", self.settings["color"], self.settings["color_fps"]),
            ("depth", self.settings["depth"], self.settings["depth_fps"]),
        ):
            if name == "depth" and not self.settings["depth_enabled"]:
                continue
            obs = streams.get(name) or {}
            if obs.get("frames", 0) < 30:
                raise ValueError("Receive at least 30 " + name + " frames before saving")
            if obs.get("resolution") != [int(x) for x in res.split("x")]:
                raise ValueError(name + " measured resolution does not match settings")
        return streams

    def save(self):
        with self.lock:
            self.check_measurement()
            report = self.status()
            path = RESULTS / ("benchmark_" +
                datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ") + ".json")
            report["run_metadata"] = run_metadata("camera", "benchmark", path.stem, outcome="completed")
            write_result(path, report)
            return {"file": str(path)}

    def publish(self):
        """Transfer only the saved Camera Lab YAML to simulation calibration."""
        with self.lock:
            cfg = read_lab_yaml("camera")
            if cfg is None:
                raise ValueError("Save Camera Lab YAML before publishing to main simulation")
            cfg = validate_camera_settings(cfg)
            if not PUBLISHED.is_file():
                raise FileNotFoundError("Missing main simulation camera YAML")
            color_width, color_height = map(int, cfg["color"].split("x"))
            depth_width, depth_height = map(int, cfg["depth"].split("x"))
            new = (
                "# Camera Lab calibrated Gazebo camera; not the physical D435i.\n"
                "schema_version: 1\n"
                f"color:\n  width: {color_width}\n  height: {color_height}\n  fps: {cfg['color_fps']}\n"
                f"depth:\n  width: {depth_width}\n  height: {depth_height}\n"
                f"  fps: {cfg['depth_fps']}\n"
                f"  enabled: {str(cfg['depth_enabled']).lower()}\n"
            )
            old = PUBLISHED.read_text()
            if old == new:
                return {"changed": False, "path": str(PUBLISHED),
                        "source_yaml": str(lab_yaml_path("camera"))}
            backup = RESULTS / "backups"
            backup.mkdir(parents=True, exist_ok=True)
            saved = backup / (
                datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ") + ".yaml")
            saved.write_text(old)
            temp = PUBLISHED.with_suffix(".tmp")
            temp.write_text(new)
            os.replace(temp, PUBLISHED)
            return {"changed": True, "path": str(PUBLISHED),
                    "backup": str(saved),
                    "source_yaml": str(lab_yaml_path("camera"))}


