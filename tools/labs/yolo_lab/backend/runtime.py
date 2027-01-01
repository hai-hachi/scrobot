#!/usr/bin/env python3
"""Independent SCROBOT YOLO Lab: shared camera settings, calibrated court, shuttles.

Initial stage implements actual Gazebo inspection, raw RGB/depth monitoring,
camera/Yolo YAML persistence and GUI. Dataset capture, automated labels,
training and evaluation are deliberately NOT wired until their workflow is
reviewed; the dashboard identifies this boundary.
"""
from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from urllib.parse import urlsplit, parse_qs

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools/labs"))
sys.path.insert(0, str(ROOT / "tools/labs/camera_lab"))
from shared.lab_configs import read as read_lab, save as save_lab, path_for
from modes import DEFAULT as CAMERA_DEFAULT, validate as validate_camera, expected_mb_s
from lighting_source import calibration as lighting_calibration
from shared.sim_speed import get as read_speed, save as save_speed, cap_world, response as speed_response
from shared.web_assets import read_web_asset
from yolo_settings import DEFAULT as YOLO_DEFAULT, validate as validate_yolo
from world import build
from settle import snapshot
from distribution import SOURCE as SPAWN_CONFIG, geometry as spawn_geometry
from workflow import Workflow
from shared.log_text import tail as clean_tail
from shared.processes import stop_process
from shared.python_env import lab_python_environment
from shared.runtime_status import runtime_status

OUTPUT = ROOT / "evaluation_results/yolo_lab"
CAMERA_METER = ROOT / "tools/labs/camera_lab/monitor.py"


def terminate(proc):
    stop_process(proc, timeouts=(2, 1, 1))


def tail(path, max_bytes=3500):
    if not Path(path).is_file():
        return ""
    with Path(path).open("rb") as stream:
        stream.seek(0, 2)
        stream.seek(max(0, stream.tell() - max_bytes))
        return stream.read().decode("utf-8", errors="replace")


class Lab:
    def __init__(self):
        OUTPUT.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.camera = validate_camera(read_lab("camera") or CAMERA_DEFAULT)
        self.yolo = validate_yolo(read_lab("yolo") or YOLO_DEFAULT)
        self.phase = "idle"
        self.runtime_mode = None  # "inspection" or "dataset"; selects the required process contract.
        self.error = None
        self.processes = {}
        self.handles = {}
        self.started_at = None
        self.started_monotonic = None
        self.manifest = None
        self.started_with = None
        self._spawn_geometry_signature = None
        self._spawn_geometry_data = None
        self._refresh_spawn_geometry()
        self.workflow = Workflow(self)
        self.scene_generation = 0
        self.settle_error = None
        self.runtime_robot_pose = None

    @staticmethod
    def _spawn_geometry_source_signature():
        """Return cheap file metadata used to detect source YAML changes."""
        stat = SPAWN_CONFIG.stat()
        return (
            stat.st_dev, stat.st_ino, stat.st_size,
            stat.st_mtime_ns, stat.st_ctime_ns,
        )

    def _refresh_spawn_geometry(self):
        """Reuse validated geometry until the authoritative YAML changes."""
        for _ in range(3):
            before = self._spawn_geometry_source_signature()
            if (self._spawn_geometry_data is not None
                    and before == self._spawn_geometry_signature):
                return self._spawn_geometry_data

            geometry = spawn_geometry()
            after = self._spawn_geometry_source_signature()
            if before == after:
                self._spawn_geometry_data = geometry
                self._spawn_geometry_signature = after
                return geometry

        raise RuntimeError(
            "shuttle_spawn.yaml changed repeatedly while loading its geometry"
        )

    def environment(self):
        env = lab_python_environment(ROOT, overrides={
            "ROS_DOMAIN_ID": "83",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "GZ_PARTITION": f"scrobot_yolo_lab_{os.getuid()}_83",
            "GZ_IP": "127.0.0.1",
            "ROS_LOCALHOST_ONLY": None,
        })
        additional = [
            str(ROOT / "src/scrobot_simulation/models"),
            str(HERE / "models"),
            str(ROOT / "src/scrobot_debug/models"),
            str(ROOT / "install/scrobot_simulation/share/scrobot_simulation/models"),
        ]
        existing = env.get("GZ_SIM_RESOURCE_PATH")
        if existing:
            additional.append(existing)
        env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(additional)
        return env

    def launch(self, name, cmd):
        if name in self.processes:
            raise RuntimeError("Process already launched: " + name)
        # Keep only the latest process run. Otherwise intentional restarts
        # repeatedly append stale SIGINT diagnostics to the dashboard.
        handle = (OUTPUT / f"{name}.log").open("wb")
        try:
            proc = subprocess.Popen(
                cmd, stdout=handle, stderr=subprocess.STDOUT,
                cwd=str(ROOT), env=self.environment(), start_new_session=True)
        except Exception:
            handle.close()
            raise
        self.processes[name] = proc
        self.handles[name] = handle
        if name == "gazebo":
            self.started_at = time.time()
            self.started_monotonic = time.monotonic()
        return proc

    def _launch_camera_scene(self, path, camera):
        """Start the identical camera/bridge pipeline for dynamic or frozen worlds."""
        self.launch("gazebo", [
            "gz", "sim", "-r", "-s", "-v", "3", str(path)])
        topics = ["/camera_lab/color"]
        if camera["depth_enabled"]:
            topics.append("/camera_lab/depth")
        self.launch("image_bridge", [
            "ros2", "run", "ros_gz_image", "image_bridge", *topics,
            "--ros-args", "-p", "qos:=sensor_data"])
        self.launch("meter", [
            sys.executable, str(CAMERA_METER),
            str(OUTPUT / "meter.json"),
            "true" if camera["depth_enabled"] else "false"])
        self.launch("preview", [
            sys.executable, str(HERE / "preview.py"),
            str(OUTPUT / "preview.jpg")])

    def _terminate(self, name):
        proc = self.processes.pop(name, None)
        terminate(proc)
        handle = self.handles.pop(name, None)
        if handle:
            handle.close()

    def stop(self):
        with self.lock:
            self.scene_generation += 1
            for name in reversed(list(self.processes)):
                self._terminate(name)
            for name in ("meter.json", "preview.jpg", "preview.json"):
                (OUTPUT / name).unlink(missing_ok=True)
            self.phase = "stopped"
            self.runtime_mode = None
            self.error = None
            return {"stopped": True}

    def save_yolo(self, body):
        with self.lock:
            config = validate_yolo(body)
            path = save_lab("yolo", config, validator=validate_yolo)
            self.yolo = config
            return {"saved": str(path), "yolo": config}

    def start(self):
        """Use two SAVED YAMLs, never transient UI controls."""
        with self.lock:
            selected_camera = read_lab("camera")
            selected_yolo = read_lab("yolo")
            if selected_camera is None:
                raise ValueError(
                    "Save Camera Lab YAML in CAMERA Lab before starting the YOLO Lab.")
            if selected_yolo is None:
                raise ValueError(
                    "First click Save YOLO Lab YAML to select shuttle positions/settings")
            camera = validate_camera(selected_camera)
            yolo = validate_yolo(selected_yolo)
            self.stop()
            self.runtime_mode = "inspection"
            self.camera = camera
            self.yolo = yolo
            self.runtime_robot_pose = None
            self.phase = "generating"
            try:
                lighting = lighting_calibration()
                path, manifest = build(
                    camera, yolo, OUTPUT / "world.sdf", lighting=lighting)
                cap_world(path, path, read_speed("yolo"))
                self.manifest = manifest
                self.started_with = {
                    "camera": camera, "yolo": yolo,
                    "lighting": lighting, "spawn_geometry": self._refresh_spawn_geometry(),
                }
                self._launch_camera_scene(path, camera)
                self.phase = "settling"
                self.settle_error = None
                generation = self.scene_generation
                threading.Thread(
                    target=self._settle_scene,
                    args=(generation, camera, yolo, lighting),
                    daemon=True, name="YoloShuttleSettler").start()
            except Exception as exc:
                self.stop()
                self.phase = "failed"
                self.error = str(exc)
                raise
            return {
                "started": True, "world": path,
                "camera": camera, "yolo": yolo,
                "source_files": {
                    "camera": str(path_for("camera")),
                    "yolo": str(path_for("yolo")),
                    "lighting": str(path_for("lighting")),
                },
                "shuttles": len(manifest["shuttles"]),
            }

    def apply_rtf_world(self, path):
        cap_world(path, path, read_speed("yolo"))
        return str(path)

    def _wait_simulated_seconds(self, seconds, generation):
        """Wait for source image time, not wall time, at any RTF cap."""
        start = None
        deadline = time.monotonic() + max(40.0, float(seconds) * 25.0)
        while time.monotonic() < deadline:
            with self.lock:
                if generation != self.scene_generation:
                    return False
            sample = self.recent_json(OUTPUT / "meter.json")
            stamp = sample.get("streams", {}).get("color", {}).get("last_stamp_sim_s")
            if stamp is not None:
                if start is None or stamp < start:
                    start = stamp
                if stamp - start >= seconds:
                    return True
            time.sleep(.05)  # Cooperative polling only; not simulated elapsed time.
        raise RuntimeError("Timed out waiting for Gazebo camera simulation time")

    def _settle_scene(self, generation, camera, yolo, lighting):
        # Never freeze to guessed positions; use actual simulated poses.
        try:
            if not self._wait_simulated_seconds(yolo["settle_seconds"], generation):
                return
            with self.lock:
                if generation != self.scene_generation:
                    return
                names = [entry["name"] for entry in self.manifest["shuttles"]]
                env = self.environment()
            import math
            poses = snapshot(names, env)
            stable = False
            for _ in range(12):
                if not self._wait_simulated_seconds(0.8, generation):
                    return
                with self.lock:
                    if generation != self.scene_generation:
                        return
                next_poses = snapshot(names, env)
                def not_moving(a, b):
                    translation = math.dist(a[:3], b[:3])
                    qa, qb = a[3:], b[3:]
                    dot = abs(sum(x*y for x, y in zip(qa, qb)))
                    angular_change = 2 * math.acos(max(-1, min(1, dot)))
                    return translation < 0.006 and angular_change < 0.08
                stable = all(not_moving(poses[name], next_poses[name])
                             for name in names)
                poses = next_poses
                if stable:
                    break
            if not stable:
                raise RuntimeError("Shuttles still moving; increase settling time")
            with self.lock:
                if generation != self.scene_generation:
                    return
                # Keep the dynamic scene and report an error if any step fails.
                static_path = OUTPUT / "world_static.sdf"
                final_yolo = {**yolo, **(self.runtime_robot_pose or {})}
                frozen_path, frozen = build(
                    camera, final_yolo, static_path, lighting=lighting,
                    settled_poses=poses)
                self.apply_rtf_world(frozen_path)
                gui_was_open = (self.processes.get("gui") is not None and
                                self.processes["gui"].poll() is None)
                for name in reversed(list(self.processes)):
                    self._terminate(name)
                self._launch_camera_scene(frozen_path, camera)
                if gui_was_open:
                    self.launch("gui", ["gz", "sim", "-g", "-v", "3"])
                self.manifest = frozen
                self.phase = "starting"
        except Exception as exc:
            with self.lock:
                if generation == self.scene_generation:
                    self.settle_error = str(exc)
                    self.error = "Shuttle freeze not completed: " + str(exc)

    def set_robot_pose(self, body):
        if set(body) != {"x", "y", "yaw"}:
            raise ValueError("Expected robot X, Y and yaw")
        import math
        x, y, yaw = (float(body[key]) for key in ("x", "y", "yaw"))
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)
                and -15 <= x <= 15 and -12 <= y <= 12 and -180 <= yaw <= 180):
            raise ValueError("Robot pose outside venue bounds")
        with self.lock:
            gaz = self.processes.get("gazebo")
            if gaz is None or gaz.poll() is not None:
                raise ValueError("Start the YOLO scene first")
            request = (f'name: "camera_rig" position: {{x: {x} y: {y} z: 0}} '
                       f'orientation: {{z: {math.sin(math.radians(yaw)/2):.10f} '
                       f'w: {math.cos(math.radians(yaw)/2):.10f}}}')
            result = subprocess.run(
                ["gz","service","-s","/world/yolo_lab/set_pose",
                 "--reqtype","gz.msgs.Pose","--reptype","gz.msgs.Boolean",
                 "--timeout","5000","--req",request],
                capture_output=True,text=True,timeout=8,env=self.environment())
            if result.returncode or "data: true" not in result.stdout.lower():
                raise RuntimeError("Gazebo rejected robot pose: " +
                                   (result.stderr or result.stdout)[-350:])
            self.runtime_robot_pose = {"robot_x":x,"robot_y":y,"robot_yaw":yaw}
            return {"x":x,"y":y,"yaw":yaw,"applied":True}

    def open_gui(self):
        with self.lock:
            gazebo = self.processes.get("gazebo")
            if not gazebo or gazebo.poll() is not None:
                raise ValueError("Start YOLO Lab scene before opening Gazebo UI")
            client = self.processes.get("gui")
            if client is not None and client.poll() is None:
                return {"open": True, "already_open": True}
            if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
                raise ValueError("No graphical desktop: DISPLAY/WAYLAND_DISPLAY unavailable")
            self._terminate("gui")
            self.launch("gui", ["gz", "sim", "-g", "-v", "3"])
            return {"open": True, "already_open": False}

    def close_gui(self):
        with self.lock:
            self._terminate("gui")
            return {"open": False}

    @staticmethod
    def recent_json(path):
        try:
            doc = json.loads(Path(path).read_text())
            if time.time() - doc.get("updated_wall", 0) < 4:
                return doc
        except (OSError, ValueError, TypeError):
            pass
        return {}

    def status(self):
        with self.lock:
            camera_saved = read_lab("camera")
            yolo_saved = read_lab("yolo")
            lighting = lighting_calibration()
            spawn_dimensions = self._refresh_spawn_geometry()
            # Refresh the read-only source configurations so the dashboard always
            # reflects the most recently saved CAMERA and YOLO YAML files. An active
            # scene remains a snapshot and is compared against these saved values.
            if camera_saved:
                self.camera = validate_camera(camera_saved)
            if yolo_saved:
                self.yolo = validate_yolo(yolo_saved)

            raw = self.recent_json(OUTPUT / "meter.json")
            preview = self.recent_json(OUTPUT / "preview.json")
            gazebo = self.processes.get("gazebo")
            color = (raw.get("streams") or {}).get("color") or {}
            color_frames = color.get("frames", 0)
            color_age = color.get("last_age_s")
            color_fresh = (
                isinstance(color_age, (int, float))
                and not isinstance(color_age, bool)
                and 0.0 <= color_age < 2.0
            )

            if gazebo is not None and gazebo.poll() is not None:
                self.phase = "failed"
                self.error = self.error or "Gazebo server exited; see gazebo.log"
            elif self.phase in ("starting", "streaming") and color_fresh:
                # Sensor readiness is independent of scene settling. The lab can
                # be receiving valid RGB frames while shuttles are still settling.
                self.phase = "streaming"
            elif self.phase == "streaming" and not color_fresh:
                self.phase = "starting"

            procs = {name: {
                "pid": proc.pid, "alive": proc.poll() is None,
                "exit_code": proc.poll(),
            } for name, proc in self.processes.items()}
            gazebo_process = self.processes.get("gazebo")
            bridge_process = self.processes.get("image_bridge")
            meter_process = self.processes.get("meter")
            info_bridge_process = self.processes.get("info_bridge")
            pose_service_bridge_process = self.processes.get("pose_service_bridge")
            capture_process = self.processes.get("capture")
            bridge_alive = bridge_process is not None and bridge_process.poll() is None
            meter_alive = meter_process is not None and meter_process.poll() is None
            info_bridge_alive = (
                info_bridge_process is not None and info_bridge_process.poll() is None
            )
            pose_service_bridge_alive = (
                pose_service_bridge_process is not None
                and pose_service_bridge_process.poll() is None
            )
            capture_exit_code = (
                capture_process.poll() if capture_process is not None else None
            )
            capture_ready = (
                capture_process is not None and capture_exit_code in (None, 0)
            )
            dataset_mode = self.runtime_mode == "dataset"

            if dataset_mode:
                camera_message = (
                    "Continuous /camera_lab/color metering is not used by "
                    "triggered dataset capture."
                )
                capture_message = (
                    "Dataset capture process was not launched. Inspect capture.log."
                    if capture_process is None else
                    f"Dataset capture exited with code {capture_exit_code}. "
                    "Inspect capture.log."
                    if capture_exit_code not in (None, 0) else
                    "Dataset capture process is running or completed successfully."
                )
            elif color_frames <= 0:
                camera_message = (
                    "No RGB frames have reached /camera_lab/color. Check the "
                    "Gazebo camera sensor and the image bridge log."
                )
                capture_message = "Dataset capture is not active."
            elif not color_fresh:
                camera_message = (
                    "The RGB stream is stale; last frame was "
                    + (f"{float(color_age):.1f} s ago."
                       if isinstance(color_age, (int, float)) and not isinstance(color_age, bool)
                       else "age unknown.")
                    + " Check Gazebo sensor publishing and the image bridge."
                )
                capture_message = "Dataset capture is not active."
            else:
                camera_message = "Waiting for fresh RGB frames on /camera_lab/color."
                capture_message = "Dataset capture is not active."

            checks = {
                "image_bridge": {
                    "ready": bridge_alive,
                    "message": (
                        "Dataset RGB image bridge is not running. Inspect image_bridge.log."
                        if dataset_mode else
                        "ROS image bridge is not running. Inspect image_bridge.log."
                    ),
                },
                "camera_meter": {
                    "ready": meter_alive,
                    "required": not dataset_mode,
                    "message": "Raw camera stream meter is not running. Inspect meter.log.",
                },
                "camera_stream": {
                    "ready": color_fresh,
                    "required": not dataset_mode,
                    "message": camera_message,
                },
                "info_bridge": {
                    "ready": info_bridge_alive,
                    "required": dataset_mode,
                    "message": "Dataset CameraInfo bridge is not running. Inspect info_bridge.log.",
                },
                "pose_service_bridge": {
                    "ready": pose_service_bridge_alive,
                    "required": dataset_mode,
                    "message": "Dataset set_pose service bridge is not running. Inspect pose_service_bridge.log.",
                },
                "dataset_capture": {
                    "ready": capture_ready,
                    "required": dataset_mode,
                    "message": capture_message,
                },
                "scene_settle": {
                    "ready": self.phase != "settling",
                    "required": False,
                    "message": "Waiting for the shuttle scene to settle.",
                },
            }
            runtime_contract = runtime_status(
                gazebo_process,
                started_at=self.started_at,
                started_monotonic=self.started_monotonic,
                checks=checks,
                error=self.error or self.settle_error,
                log_ref=OUTPUT / "gazebo.log",
                startup_timeout_s=60.0,
            )
            return {
                "runtime_contract": runtime_contract,
                "phase": self.phase, "runtime_mode": self.runtime_mode,
                "error": self.error,
                "settle_error": self.settle_error,
                "camera": self.camera, "yolo": self.yolo,
                "saved_camera": camera_saved or None,
                "saved_yolo": yolo_saved or None,
                "saved_paths": {
                    "camera": str(path_for("camera")),
                    "yolo": str(path_for("yolo")),
                    "lighting": str(path_for("lighting")),
                },
                "lighting": {
                    "lights": lighting["lights"]["rows"] * lighting["lights"]["cols"],
                    "shadow_count": lighting["lights"]["shadow_count"],
                    "venue": lighting["venue"],
                },
                "scene_matches_saved": self.started_with is not None and
                    self.started_with == {
                        "camera": validate_camera(camera_saved) if camera_saved else None,
                        "yolo": validate_yolo(yolo_saved) if yolo_saved else None,
                        "lighting": lighting,
                        "spawn_geometry": spawn_dimensions,
                    },
                "spawn_geometry": spawn_dimensions,
                "manifest": self.manifest,
                "meter": raw, "preview": preview,
                "expected_mb_s": expected_mb_s(self.camera),
                "processes": procs,
                "logs": {n: clean_tail(OUTPUT / f"{n}.log") for n in
                         ("gazebo", "image_bridge", "info_bridge",
                          "pose_service_bridge", "meter", "preview", "gui")},
                "display_available": bool(os.environ.get("DISPLAY")
                                          or os.environ.get("WAYLAND_DISPLAY")),
                "workflow": self.workflow.progress(),
            }


