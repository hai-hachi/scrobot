"""Owned ROS 2/Gazebo runtime and sequential Case A batch runner."""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import sys
import threading
import time
import uuid

try:
    import psutil
except ImportError:
    psutil = None

from tools.labs.shared.processes import stop_process
from tools.labs.shared.python_env import lab_python_environment
from tools.labs.shared.runtime_status import runtime_status
from tools.labs.shared.process_metrics import ProcessSampler
from tools.labs.shared.gpu_metrics import GPUSampler
from tools.labs.shared.lab_ui import GazeboGUI
from tools.labs.shared.sim_speed import cap_world, get as get_speed
from tools.labs.mission_lab.backend.config import validate
from tools.labs.mission_lab.backend.production_config import snapshot as production_snapshot

ROOT = Path(__file__).resolve().parents[4]
WORLD = ROOT / "src/scrobot_simulation/worlds/badminton_court.sdf"
RESULTS = ROOT / "evaluation_results/mission_lab"
ACTIVE = RESULTS / "_active"
BATCHES = RESULTS / "batches"
RVIZ = ROOT / "tools/labs/mission_lab/config/mission.rviz"
ROS_DOMAIN_ID = 81
BATCH_ID = re.compile(r"^[0-9]{8}_[0-9]{6}_[a-f0-9]{4}$")
POSE_ID = re.compile(r"^[A-Z]$")


def _atomic_json(path, document):
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(".tmp")
    temporary.write_text(json.dumps(document, indent=2, allow_nan=False), encoding="utf-8")
    os.replace(temporary, target)


def _atomic_read_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _tail_text(path, limit=10000):
    if path is None:
        return ""
    try:
        target = Path(path)
        with target.open("rb") as stream:
            stream.seek(max(0, target.stat().st_size - limit))
            return stream.read().decode("utf-8", errors="replace")
    except OSError:
        return ""


class MissionRuntime:
    def __init__(self):
        self.lock = threading.RLock()
        self.process = self.log_handle = None
        self.telemetry_process = None
        self.gui = None
        self.rviz_process = None
        self.rviz_log_path = ACTIVE / "rviz.log"
        self.last_trial_log_path = None
        self.production_configuration = None
        self.telemetry_path = ACTIVE / "clock_telemetry.json"
        self.process_sampler = ProcessSampler(psutil, interval_s=1.5)
        self.gpu_sampler = GPUSampler(interval_s=2.0)
        self.log_path = self.started_at = self.world_path = None
        self.started_monotonic = None
        self.error = ""
        self.batch_running = False
        self.batch_worker = None
        self.batch_process = None
        self.abort_event = threading.Event()
        self.batch = {
            "state": "idle", "batch_id": None, "total": 0, "completed": 0,
            "current_pose": None, "current_trial": None, "message": "No batch run",
            "trial_results": [], "last_result": None,
            "started_at": None, "finished_at": None, "summary": None,
        }

    def _wall_factor(self):
        # ApproachTag deadlines follow simulation time. Convert them to a
        # conservative wall watchdog using the configured Gazebo RTF cap.
        try:
            cap = float(get_speed("mission"))
        except (TypeError, ValueError):
            cap = 0.25
        return max(10.0, min(20.0, 1.0 / max(cap, 0.05)))

    def _environment(self):
        return lab_python_environment(ROOT, overrides={
            "ROS_DOMAIN_ID": str(ROS_DOMAIN_ID),
            "GZ_PARTITION": f"scrobot_mission_lab_{os.getuid()}_{ROS_DOMAIN_ID}",
            "GZ_IP": "127.0.0.1",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "SCROBOT_MISSION_RTF_WALL_FACTOR": str(self._wall_factor()),
        })

    def _preflight(self):
        if shutil.which("ros2") is None:
            raise RuntimeError("ros2 was not found. Source ROS 2 Jazzy and the SCROBOT workspace first.")
        if not os.environ.get("AMENT_PREFIX_PATH"):
            raise RuntimeError("ROS 2 workspace is not sourced. Source install/setup.bash first.")
        try:
            from ament_index_python.packages import (
                get_package_share_directory,
                PackageNotFoundError,
            )
        except ImportError as exc:
            raise RuntimeError(
                "ament_index_python is unavailable. Source /opt/ros/jazzy/setup.bash "
                "and the SCROBOT workspace overlay."
            ) from exc

        required_packages = (
            "scrobot_bringup",
            "scrobot_simulation",
            "scrobot_description",
            "scrobot_control",
            "scrobot_localization",
            "scrobot_perception",
            "scrobot_navigation",
            "scrobot_mission",
            "scrobot_collection",
            "scrobot_interfaces",
        )
        missing = []
        for package in required_packages:
            try:
                share = Path(get_package_share_directory(package))
            except PackageNotFoundError:
                missing.append(package)
                continue
            if not share.is_dir():
                missing.append(package)
        if missing:
            raise RuntimeError(
                "SCROBOT workspace overlay is incomplete; package shares are missing: "
                + ", ".join(missing)
                + ". Build the workspace packages and source the matching install/setup.bash."
            )
        if not WORLD.is_file():
            raise RuntimeError(f"Production simulation world is missing: {WORLD}")

    def start(self, settings):
        checked = validate(settings)
        with self.lock:
            if self.batch_running:
                raise RuntimeError("Cannot start a manual simulation while a batch is running")
            return self._start_owned_stack(checked)

    def _start_owned_stack(self, settings, *, require_fresh=False):
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                if require_fresh:
                    raise RuntimeError(
                        "Previous Mission Lab simulation is still running; "
                        "refusing to reuse it for a fresh batch trial"
                    )
                return self.status()
            if self.process is not None:
                self._close_viewers()
                self._stop_clock_monitor()
                self.process = None
            if self.log_handle is not None:
                self.log_handle.close()
                self.log_handle = None
            self._preflight()
            ACTIVE.mkdir(parents=True, exist_ok=True)
            self.world_path = cap_world(WORLD, ACTIVE / "mission_lab_world.sdf", get_speed("mission"))
            RESULTS.mkdir(parents=True, exist_ok=True)
            self.log_path = RESULTS / "mission_lab_runtime.log"
            self.production_configuration = production_snapshot()
            self.gui = GazeboGUI(ACTIVE / "gazebo_gui.log", env=self._environment(), cwd=ROOT)
            self.rviz_log_path = ACTIVE / "rviz.log"
            pose = settings["spawn"]
            command = [
                "ros2", "launch", "scrobot_bringup", "sim.launch.py",
                "headless:=true", "mission_enabled:=true", "mission_autostart:=false",
                "global_localization_enabled:=true",
                f"tag_search_angular_velocity:={settings['localization']['search_angular_speed']}",
                "tag_search_hold_after_lock:=true",
                "enable_yolo:=false", "shuttle_count:=0", f"world:={self.world_path}",
                f"robot_x:={pose['x']}", f"robot_y:={pose['y']}", f"robot_yaw:={pose['yaw']}",
            ]
            handle = self.log_path.open("ab", buffering=0)
            try:
                self.process = subprocess.Popen(
                    command, cwd=str(ROOT), env=self._environment(),
                    stdout=handle, stderr=subprocess.STDOUT, start_new_session=True,
                )
            except Exception:
                handle.close()
                raise
            self.log_handle = handle
            self.started_at = time.time()
            self.started_monotonic = time.monotonic()
            self.error = ""
            self.telemetry_path = ACTIVE / "clock_telemetry.json"
            self.telemetry_path.unlink(missing_ok=True)
            self.process_sampler.reset()
            try:
                self.telemetry_process = subprocess.Popen(
                    [
                        sys.executable,
                        str(ROOT / "tools/labs/mission_lab/backend/clock_telemetry.py"),
                        "--output", str(self.telemetry_path),
                    ],
                    cwd=str(ROOT), env=self._environment(),
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    start_new_session=True,
                )
            except OSError:
                # Runtime operation is still valid when optional telemetry is
                # unavailable; the UI reports unsupported values as em dashes.
                self.telemetry_process = None
            return self.status()

    def _stop_clock_monitor(self):
        if self.telemetry_process is not None:
            stop_process(self.telemetry_process, timeouts=(2, 1, 1))
            self.telemetry_process = None

    def _close_viewers(self):
        if self.rviz_process is not None:
            stop_process(self.rviz_process, timeouts=(3, 2, 1))
            if self.rviz_process.poll() is not None:
                self.rviz_process = None
        if self.gui is not None:
            self.gui.close()

    def open_gui(self):
        with self.lock:
            if self.process is None or self.process.poll() is not None:
                raise RuntimeError("Start the Mission Lab simulation before opening Gazebo")
            if self.gui is None:
                self.gui = GazeboGUI(ACTIVE / "gazebo_gui.log", env=self._environment(), cwd=ROOT)
            self.gui.open()
            return self.status()

    def close_gui(self):
        with self.lock:
            if self.gui is not None:
                self.gui.close()
            return self.status()

    def open_rviz(self):
        with self.lock:
            if self.process is None or self.process.poll() is not None:
                raise RuntimeError("Start the Mission Lab simulation before opening RViz")
            if self.rviz_process is not None and self.rviz_process.poll() is None:
                return self.status()
            if not RVIZ.is_file():
                raise RuntimeError(f"Mission Lab RViz configuration is missing: {RVIZ}")
            self.rviz_log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.rviz_log_path.open("w", encoding="utf-8") as log:
                self.rviz_process = subprocess.Popen(
                    ["rviz2", "-d", str(RVIZ), "--ros-args", "-p", "use_sim_time:=true"],
                    env=self._environment(), cwd=str(ROOT),
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
            return self.status()

    def close_rviz(self):
        with self.lock:
            if self.rviz_process is not None:
                stop_process(self.rviz_process, timeouts=(3, 2, 1))
                if self.rviz_process.poll() is not None:
                    self.rviz_process = None
            return self.status()

    def _stop_owned_stack(self):
        with self.lock:
            self._close_viewers()
            self._stop_clock_monitor()
            if self.process is not None:
                stop_process(self.process, timeouts=(12, 5, 3))
                if self.process.poll() is not None:
                    self.process = None
            if self.log_handle is not None:
                self.log_handle.close()
                self.log_handle = None
            return self.status()

    def stop(self):
        with self.lock:
            if self.batch_running:
                self.abort_event.set()
                if self.batch_process is not None:
                    stop_process(self.batch_process, timeouts=(3, 2, 1))
                    self.batch_process = None
            self._stop_owned_stack()
            return self.status()

    def start_batch(self, settings, pose_names=None):
        checked = validate(settings)
        if pose_names is None:
            pose_names = list(checked["pose_presets"]) or ["Current"]
        if not isinstance(pose_names, list) or not pose_names:
            raise ValueError("Select at least one saved starting pose")
        if any(not isinstance(name, str) for name in pose_names):
            raise ValueError("Starting pose names must be strings")
        if len(set(pose_names)) != len(pose_names):
            raise ValueError("Duplicate starting poses are not allowed")

        poses = []
        for name in pose_names:
            if name == "Current":
                poses.append({
                    "name": "Current",
                    "pose": {
                        "x": float(checked["spawn"]["x"]),
                        "y": float(checked["spawn"]["y"]),
                        "yaw_deg": math.degrees(float(checked["spawn"]["yaw"])),
                    },
                })
            elif isinstance(name, str) and POSE_ID.fullmatch(name) and name in checked["pose_presets"]:
                poses.append({"name": name, "pose": dict(checked["pose_presets"][name])})
            else:
                raise ValueError(f"Unknown saved starting pose: {name}")

        total = len(poses)
        if total > 100:
            raise ValueError("A batch is limited to 100 selected starting poses.")

        self._preflight()
        with self.lock:
            if self.batch_running:
                raise RuntimeError("A Mission Lab batch is already running")
            if self.process is not None and self.process.poll() is None:
                raise RuntimeError(
                    "Stop the manual Mission Lab simulation before starting a batch. "
                    "Batch trials always launch a fresh production stack."
                )
            batch_id = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:4]
            batch_dir = BATCHES / batch_id
            batch_dir.mkdir(parents=True, exist_ok=False)
            try:
                production = production_snapshot()
            except Exception as exc:
                raise RuntimeError(f"Could not read the published full-simulation configuration: {exc}") from exc
            git_sha = "unknown"
            try:
                git_sha = subprocess.check_output(
                    ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True,
                    stderr=subprocess.DEVNULL, timeout=3,
                ).strip()
            except Exception:
                pass
            frozen = {
                "batch_id": batch_id,
                "created_at_utc": datetime.now(timezone.utc).isoformat(),
                "git_sha": git_sha,
                "settings": checked,
                "production_configuration": production,
                "poses": poses,
                "total_trials": total,
            }
            _atomic_json(batch_dir / "manifest.json", frozen)
            self.abort_event.clear()
            self.batch_running = True
            self.batch_process = None
            self.batch = {
                "state": "starting", "batch_id": batch_id, "total": total,
                "completed": 0, "current_pose": None, "current_trial": None,
                "message": "Preparing isolated simulation trials",
                "trial_results": [], "last_result": None,
                "started_at": time.time(), "finished_at": None, "summary": None,
            }
            self.batch_worker = threading.Thread(
                target=self._batch_worker,
                args=(checked, poses, frozen, batch_dir),
                name="mission-lab-batch",
                daemon=True,
            )
            self.batch_worker.start()
            return self.batch_status()

    def _batch_worker(self, settings, poses, frozen, batch_dir):
        trials = []
        index = 0
        try:
            for pose_item in poses:
                if self.abort_event.is_set():
                    break
                index += 1
                pose_name = pose_item["name"]
                pose = pose_item["pose"]
                trial_name = f"trial_{index:03d}_{pose_name}"
                trial_dir = batch_dir / trial_name
                trial_dir.mkdir(parents=True, exist_ok=False)
                trial_settings = deepcopy(settings)
                trial_settings["spawn"] = {
                    "x": float(pose["x"]),
                    "y": float(pose["y"]),
                    "yaw": math.radians(float(pose["yaw_deg"])),
                }
                trial_config = {
                    "batch_id": frozen["batch_id"],
                    "trial": index,
                    "pose_name": pose_name,
                    "spawn": dict(trial_settings["spawn"]),
                    "settings": trial_settings,
                    "git_sha": frozen["git_sha"],
                    "configuration": frozen["production_configuration"],
                }
                _atomic_json(trial_dir / "config_snapshot.json", trial_config)
                with self.lock:
                    self.batch.update({
                        "state": "running", "current_pose": pose_name,
                        "current_trial": index,
                        "message": f"Pose {index}/{frozen['total_trials']} · {pose_name} · clean simulation restart",
                    })
                self._stop_owned_stack()
                if self.abort_event.is_set():
                    break
                self._start_owned_stack(trial_settings, require_fresh=True)
                output = trial_dir / "summary.json"
                config_path = trial_dir / "trial_config.json"
                _atomic_json(config_path, {
                    "spawn": trial_settings["spawn"],
                    "localization": trial_settings["localization"],
                    "production_configuration": frozen["production_configuration"],
                })
                runner_log_path = trial_dir / "runner.log"
                self.last_trial_log_path = runner_log_path
                with runner_log_path.open("wb") as log:
                    child = subprocess.Popen(
                        [
                            sys.executable,
                            str(ROOT / "tools/labs/mission_lab/backend/trial_runner.py"),
                            "--config", str(config_path),
                            "--output", str(output),
                        ],
                        cwd=str(ROOT), env=self._environment(),
                        stdout=log, stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
                    with self.lock:
                        self.batch_process = child
                    wall_limit = (
                        3.0 * float(settings["localization"]["timeout_s"]) *
                        self._wall_factor() + 300.0
                    )
                    deadline = time.monotonic() + wall_limit
                    while child.poll() is None:
                        if self.abort_event.is_set():
                            stop_process(child, timeouts=(3, 2, 1))
                            break
                        if time.monotonic() >= deadline:
                            stop_process(child, timeouts=(3, 2, 1))
                            break
                        time.sleep(0.2)
                    try:
                        child.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        stop_process(child, timeouts=(2, 1, 1))
                    with self.lock:
                        if self.batch_process is child:
                            self.batch_process = None

                if output.is_file():
                    try:
                        summary = json.loads(output.read_text(encoding="utf-8"))
                    except (ValueError, OSError):
                        summary = {"status": "error", "error": "Trial result JSON is invalid"}
                else:
                    summary = {
                        "status": "cancelled" if self.abort_event.is_set() else "error",
                        "error": (
                            "Batch aborted by user" if self.abort_event.is_set()
                            else "Trial runner exited without a result; inspect runner.log"
                        ),
                    }
                trajectory = summary.pop("trajectory", None)
                if trajectory is not None:
                    trajectory_path = trial_dir / "trajectory.json"
                    _atomic_json(trajectory_path, {"samples": trajectory})
                    summary["trajectory_file"] = "trajectory.json"
                    summary["trajectory_samples"] = len(trajectory)
                for source_key, filename, prefix in (
                    ("navigation_trajectory", "navigation_trajectory.json", "navigation_trajectory"),
                    ("tag_estimation_trajectory", "tag_estimation_trajectory.json", "tag_estimation_trajectory"),
                ):
                    samples = summary.pop(source_key, None)
                    if samples is not None:
                        _atomic_json(trial_dir / filename, {"samples": samples})
                        summary[prefix + "_file"] = filename
                        summary[prefix + "_samples"] = len(samples)
                summary.update({
                    "batch_id": frozen["batch_id"],
                    "trial": index,
                    "trial_name": trial_name,
                    "pose_name": pose_name,
                    "spawn": trial_settings["spawn"],
                    "git_sha": frozen["git_sha"],
                    "config_snapshot": "config_snapshot.json",
                })
                _atomic_json(output, summary)
                trials.append(summary)
                compact_trial = {
                    key: summary.get(key)
                    for key in (
                        "status", "trial", "trial_name", "pose_name",
                        "spawn", "metrics", "error",
                        "trajectory_file", "trajectory_samples",
                    )
                }
                with self.lock:
                    self.batch["completed"] = len(trials)
                    self.batch["last_result"] = compact_trial
                    self.batch.setdefault("trial_results", []).append(compact_trial)
                    self.batch["message"] = (
                        f"Pose {index}/{frozen['total_trials']} · {summary['status'].upper()}"
                    )
                self._stop_owned_stack()
                if self.abort_event.is_set():
                    break
        except Exception as exc:
            error_trial = {
                "status": "error", "error": str(exc),
                "trial": index + 1,
                "pose_name": self.batch.get("current_pose"),
            }
            if len(trials) <= self.batch.get("completed", 0):
                trials.append(error_trial)
                with self.lock:
                    self.batch["completed"] = len(trials)
                    self.batch["last_result"] = error_trial
                    self.batch.setdefault("trial_results", []).append(error_trial)
                    self.batch["message"] = f"Trial {index + 1}/{frozen['total_trials']} · ERROR"
        finally:
            self._stop_owned_stack()
            summary = self._aggregate(trials, frozen, aborted=self.abort_event.is_set())
            _atomic_json(batch_dir / "summary.json", summary)
            with self.lock:
                self.batch_running = False
                self.batch_process = None
                self.batch["state"] = summary["status"]
                self.batch["completed"] = len(trials)
                self.batch["message"] = summary["message"]
                self.batch["finished_at"] = time.time()
                self.batch["summary"] = summary

    @staticmethod
    def _aggregate(trials, frozen, aborted=False):
        successful = [row for row in trials if row.get("status") == "success"]
        failed = [row for row in trials if row.get("status") in ("failed", "error")]
        def values(key):
            return [
                float(row["metrics"][key]) for row in successful
                if isinstance(row.get("metrics", {}).get(key), (int, float))
                and math.isfinite(row["metrics"][key])
            ]
        positions = values("position_rmse_m")
        headings = values("heading_rmse_deg")
        final_positions = values("position_error_m")
        final_headings = values("heading_error_deg")
        navigation_position = values("navigation_position_rmse_m")
        navigation_position_ise = values("navigation_position_ise_m2_s")
        navigation_heading = values("navigation_heading_rmse_deg")
        navigation_heading_ise = values("navigation_heading_ise_deg2_s")
        navigation_cross_track = values("navigation_path_cross_track_rmse_m")
        navigation_cross_track_ise = values("navigation_path_cross_track_ise_m2_s")
        navigation_finish = values("navigation_finishing_time_sim_s")
        tag_position = values("tag_estimation_position_rmse_m")
        tag_heading = values("tag_estimation_heading_rmse_deg")
        planned = int(frozen["total_trials"])
        status = "cancelled" if aborted else "complete"
        return {
            "batch_id": frozen["batch_id"],
            "status": status,
            "message": (
                f"Batch cancelled · {len(trials)}/{frozen['total_trials']} trials recorded"
                if aborted else
                f"Batch complete · {len(successful)}/{frozen['total_trials']} accepted"
            ),
            "git_sha": frozen["git_sha"],
            "created_at_utc": frozen["created_at_utc"],
            "total_planned": frozen["total_trials"],
            "total_recorded": len(trials),
            "successes": len(successful),
            "failures": len(failed),
            "cancelled_trials": sum(row.get("status") == "cancelled" for row in trials),
            "success_rate": len(successful) / planned if planned else 0.0,
            "execution_rate": len(trials) / planned if planned else 0.0,
            "position_rmse_mean_m": statistics.fmean(positions) if positions else None,
            "position_rmse_median_m": statistics.median(positions) if positions else None,
            "position_rmse_max_m": max(positions) if positions else None,
            "heading_rmse_mean_deg": statistics.fmean(headings) if headings else None,
            "heading_rmse_median_deg": statistics.median(headings) if headings else None,
            "heading_rmse_max_deg": max(headings) if headings else None,
            "final_position_error_mean_m": statistics.fmean(final_positions) if final_positions else None,
            "final_heading_error_mean_deg": statistics.fmean(final_headings) if final_headings else None,
            "navigation_position_rmse_mean_m": statistics.fmean(navigation_position) if navigation_position else None,
            "navigation_position_ise_mean_m2_s": statistics.fmean(navigation_position_ise) if navigation_position_ise else None,
            "navigation_heading_rmse_mean_deg": statistics.fmean(navigation_heading) if navigation_heading else None,
            "navigation_heading_ise_mean_deg2_s": statistics.fmean(navigation_heading_ise) if navigation_heading_ise else None,
            "navigation_path_cross_track_rmse_mean_m": statistics.fmean(navigation_cross_track) if navigation_cross_track else None,
            "navigation_path_cross_track_ise_mean_m2_s": statistics.fmean(navigation_cross_track_ise) if navigation_cross_track_ise else None,
            "navigation_finishing_time_mean_sim_s": statistics.fmean(navigation_finish) if navigation_finish else None,
            "tag_estimation_position_rmse_mean_m": statistics.fmean(tag_position) if tag_position else None,
            "tag_estimation_heading_rmse_mean_deg": statistics.fmean(tag_heading) if tag_heading else None,
            "trials": trials,
            "configuration_snapshot": "manifest.json",
        }

    def abort_batch(self):
        with self.lock:
            if not self.batch_running:
                return self.batch_status()
            self.abort_event.set()
            child = self.batch_process
        if child is not None:
            stop_process(child, timeouts=(3, 2, 1))
        self._stop_owned_stack()
        with self.lock:
            self.batch["message"] = "Abort requested · stopping active trial"
            return self.batch_status()

    def batch_status(self):
        # The 2-second /api/status poll must stay lightweight. Detailed trial
        # records and trajectories are loaded on demand from the batch folder.
        with self.lock:
            payload = deepcopy(self.batch)
        summary = payload.get("summary")
        if isinstance(summary, dict):
            payload["summary"] = {
                key: value for key, value in summary.items() if key != "trials"
            }
        return payload

    def batch_results(self, batch_id=None):
        if batch_id is not None and (not isinstance(batch_id, str) or not BATCH_ID.fullmatch(batch_id)):
            raise ValueError("Invalid batch ID")
        if batch_id is None:
            current = self.batch.get("batch_id")
            if current and (BATCHES / current / "summary.json").is_file():
                batch_id = current
            elif BATCHES.is_dir():
                found = sorted(
                    path.name for path in BATCHES.iterdir()
                    if path.is_dir() and BATCH_ID.fullmatch(path.name)
                    and (path / "summary.json").is_file()
                )
                batch_id = found[-1] if found else None
        if batch_id is None:
            return {"batch": None, "batches": []}
        folder = BATCHES / batch_id
        if not folder.is_dir() or folder.is_symlink():
            raise FileNotFoundError("Saved batch not found")
        summary_path = folder / "summary.json"
        if not summary_path.is_file():
            return {"batch": self.batch_status(), "batches": [batch_id]}
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
        return {"batch": summary, "manifest": manifest, "batches": [batch_id]}

    def delete_batch(self, batch_id):
        if not isinstance(batch_id, str) or not BATCH_ID.fullmatch(batch_id):
            raise ValueError("Invalid batch ID")
        with self.lock:
            if self.batch_running and batch_id == self.batch.get("batch_id"):
                raise RuntimeError("Cannot delete the active batch")
            folder = BATCHES / batch_id
            if not folder.is_dir() or folder.is_symlink():
                raise FileNotFoundError("Saved batch not found")
            shutil.rmtree(folder)
        return {"deleted": True, "batch_id": batch_id}

    def status(self):
        with self.lock:
            if self.production_configuration is None:
                try:
                    self.production_configuration = production_snapshot()
                except Exception:
                    pass
            proc = self.process
            code = proc.poll() if proc is not None else None
            state = "stopped" if proc is None else "running" if code is None else "failed"
            if state == "failed":
                self.error = f"ROS launch exited with status {code}; inspect the runtime log."
            if state != "running":
                self._stop_clock_monitor()
            env = self._environment()
            resources = self.process_sampler.sample(
                proc.pid if proc is not None and code is None else None,
                self.rviz_process.pid if self.rviz_process is not None
                and self.rviz_process.poll() is None else None,
            )
            gpu = self.gpu_sampler.sample()
            clock = _atomic_read_json(self.telemetry_path)
            clock_fresh = False
            try:
                clock_fresh = state == "running" and (
                    self.telemetry_path.is_file() and
                    time.time() - self.telemetry_path.stat().st_mtime <= 2.0
                )
            except OSError:
                pass
            totals = resources.get("totals") or {}
            runtime = runtime_status(
                proc,
                started_at=self.started_at,
                started_monotonic=self.started_monotonic,
                checks={
                    "clock_telemetry": {
                        "ready": clock_fresh,
                        "required": False,
                        "message": "Optional simulation-clock telemetry is not fresh yet.",
                    },
                },
                error=self.error or None,
                log_ref=(str(self.log_path.relative_to(ROOT)) if self.log_path else None),
                startup_timeout_s=60.0,
            )
            return {
                "runtime_contract": runtime,
                "state": state,
                "pid": proc.pid if proc is not None and code is None else None,
                "exit_code": code,
                "started_at": self.started_at,
                "ros_domain_id": ROS_DOMAIN_ID,
                "gazebo_partition": env["GZ_PARTITION"],
                "gazebo_gui": self.gui.status() if self.gui else {"running": False, "display_available": bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))},
                "rviz_running": bool(self.rviz_process is not None and self.rviz_process.poll() is None),
                "log": str(self.log_path.relative_to(ROOT)) if self.log_path else None,
                "error": self.error,
                "batch": self.batch_status(),
                "diagnostics": {
                    "map_status": clock.get("diagnostics") if clock_fresh else None,
                    "process_resources": resources,
                    "gpu_resources": gpu,
                    "configuration_sources": (
                        self.production_configuration.get("sources", {})
                        if isinstance(self.production_configuration, dict) else {}
                    ),
                    "configuration_warnings": (
                        self.production_configuration.get("warnings", [])
                        if isinstance(self.production_configuration, dict) else []
                    ),
                    "logs": {
                        "stack": self.log(),
                        "trial": _tail_text(self.last_trial_log_path),
                        "gazebo": _tail_text(self.gui.log_path) if self.gui else "",
                        "rviz": _tail_text(self.rviz_log_path),
                    },
                },
                "performance": {
                    "real_time_factor": clock.get("real_time_factor") if clock_fresh else None,
                    "sim_time_s": clock.get("sim_time_s") if clock_fresh else None,
                    "cpu_percent_one_core": totals.get("cpu_percent_one_core"),
                    "rss_mb": totals.get("rss_mb"),
                    "resources_available": bool(resources.get("available")),
                    "applied_rtf_cap": get_speed("mission"),
                },
            }

    def log(self, limit=12000):
        if self.log_path is None or not self.log_path.is_file():
            return ""
        with self.log_path.open("rb") as stream:
            stream.seek(max(0, self.log_path.stat().st_size - limit))
            return stream.read().decode("utf-8", errors="replace")

    def close(self):
        self.abort_batch()
        self.stop()
