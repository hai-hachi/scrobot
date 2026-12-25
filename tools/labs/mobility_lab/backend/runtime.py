#!/usr/bin/env python3
"""SCROBOT Mobility Lab: isolated floor-loaded Gazebo + web calibration GUI.

Usage, from a sourced ROS 2 Jazzy / SCROBOT workspace:
    python3 ~/scrobot_ws/tools/labs/mobility_lab/server.py

This is localhost only, makes no production URDF edits, and saves data under
~/scrobot_ws/evaluation_results/mobility_lab/.
"""
from __future__ import annotations

import sys
import argparse
import csv
from datetime import datetime, timezone
import io
import json
import os
from pathlib import Path
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
import webbrowser

from core import DEFAULTS, reference_csv, validate_settings
from reference import (
    bundled_validation, compare_validation, phase_aligned_reference, status_label,
)
from publish import publish_saved_calibration, published_status

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from shared.lab_configs import path_for as lab_yaml_path, read as read_lab_yaml, save as save_lab_yaml
from shared.experiment_results import run_metadata, write_result
from shared.lab_ui import GazeboGUI, log_tail as lab_log_tail
from shared.web_assets import read_web_asset
from shared.processes import stop_process
from shared.python_env import lab_python_environment
from shared.runtime_status import runtime_status
from shared.sim_speed import get as read_speed, save as save_speed, cap_world, response as speed_response

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[2]
OUTPUT = Path.home() / "scrobot_ws/evaluation_results/mobility_lab"
SETTINGS_PATH = OUTPUT / "settings.json"
PHYSICS = ("drive_contact_mu", "caster_contact_mu",
           "wheel_joint_damping", "wheel_collision_width",
           "drive_slip1", "drive_slip2")
CSV_FIELDS = (
    "t", "input_left_rpm", "input_right_rpm",
    "sent_left_rpm", "sent_right_rpm",
    "actual_left_rpm", "actual_right_rpm",
    "encoder_v_m_s", "encoder_yaw_rad_s",
    "truth_v_m_s", "truth_yaw_rad_s",
    "truth_x_m", "truth_y_m", "truth_yaw_rad",
)


def time_label():
    return datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def read_settings():
    saved_yaml = read_lab_yaml("mobility")
    if saved_yaml is not None:
        return validate_settings(saved_yaml)
    if not SETTINGS_PATH.exists():
        return dict(DEFAULTS)
    try:
        return validate_settings(json.loads(SETTINGS_PATH.read_text()))
    except (ValueError, OSError, json.JSONDecodeError) as exc:
        raise RuntimeError(f"Invalid {SETTINGS_PATH}: {exc}") from exc


def write_settings(settings):
    OUTPUT.mkdir(parents=True, exist_ok=True)
    tmp = SETTINGS_PATH.with_suffix(".tmp")
    tmp.write_text(json.dumps(settings, indent=2, sort_keys=True) + "\n")
    tmp.replace(SETTINGS_PATH)


def make_csv(rows):
    dest = io.StringIO()
    w = csv.DictWriter(dest, fieldnames=CSV_FIELDS, extrasaction="ignore")
    w.writeheader()
    w.writerows(rows)
    return dest.getvalue()


class Lab:
    csv_result = staticmethod(make_csv)

    def __init__(self, attach=False):
        self.lock = threading.RLock()
        OUTPUT.mkdir(parents=True, exist_ok=True)
        self.settings = read_settings()
        # Opening the workspace must not create a ROS node or launch Gazebo.
        # The bridge is created only when the operator starts/attaches a session.
        self.bridge = None
        self.attach = bool(attach)
        self.proc = None
        self.started_at = None
        self.started_monotonic = None
        self.log = None
        self.gui = GazeboGUI(OUTPUT / "gazebo_gui.log", env=lab_python_environment(ROOT))
        self.reference_step = []
        self.reference_stop = []
        self.reference_source = None
        self.reference_manifest = {}
        self.applied_physics = None
        self.restarting = False
        self.error = None
        self.load_reference()
        if attach:
            self._ensure_bridge()
            self.applied_physics = {k: self.settings[k] for k in PHYSICS}

    def _ensure_bridge(self):
        if self.bridge is None:
            from ros_adapter import RosBridge  # Import only after ROS env is sourced.
            self.bridge = RosBridge(self.settings)
        return self.bridge

    def start_simulation(self):
        if self.attach:
            raise RuntimeError("Cannot start a simulation in attach mode")
        if self.proc is not None and self.proc.poll() is None:
            return {"started": True, "already_running": True}
        self._ensure_bridge()
        self.restart()
        return {"started": True}

    def load_reference(self):
        # Bundled files are two separate 90 RPM floor-loaded validations.
        # Uploading a custom CSV overrides the built-in reference, never
        # modifies either original source log in the repository.
        self.reference_step, self.reference_stop, self.reference_manifest = (
            bundled_validation()
        )
        self.reference_source = "builtin"
        p = OUTPUT / "real_reference/matlab_reference.csv"
        if p.is_file():
            try:
                self.reference_step = reference_csv(p.read_text())
                self.reference_stop = []
                self.reference_source = "uploaded"
            except (ValueError, OSError) as exc:
                self.error = f"Ignoring malformed reference CSV: {exc}"

    def stop_sim(self, *, close_bridge=True):
        self.gui.close()
        if self.bridge is not None and close_bridge:
            try:
                self.bridge.node.abort()
            finally:
                self.bridge.close()
                self.bridge = None
        p = self.proc
        self.proc = None
        if p is not None:
            stop_process(p, timeouts=(5, 2, 1))
        if self.log:
            self.log.close()
            self.log = None
        if close_bridge:
            self.applied_physics = None

    def restart(self):
        if self.attach:
            raise RuntimeError("Cannot restart externally managed Gazebo")
        with self.lock:
            if self.restarting:
                raise RuntimeError("Already restarting")
            self.restarting = True
            cfg = dict(self.settings)
        try:
            self._ensure_bridge().node.reset_for_restart()
            self.stop_sim(close_bridge=False)
            if not shutil_which("ros2"):
                raise RuntimeError("Cannot find 'ros2'; source ROS 2 Jazzy and the SCROBOT install.")
            self.log = (OUTPUT / "gazebo.log").open("ab")
            source = Path(__file__).resolve().parents[4] / "src/scrobot_simulation/worlds/badminton_court.sdf"
            capped = cap_world(source, OUTPUT / "rtf_world.sdf", read_speed("mobility"))
            cmd = ["ros2", "launch", "scrobot_simulation", "mobility_lab.launch.py",
                   "world:=" + capped]
            cmd += [f"{key}:={cfg[key]}" for key in PHYSICS]
            self.proc = subprocess.Popen(
                cmd, stdout=self.log, stderr=subprocess.STDOUT,
                start_new_session=True, env=lab_python_environment(ROOT),
            )
            self.started_at = time.time()
            self.started_monotonic = time.monotonic()
            time.sleep(0.1)
            if self.proc.poll() is not None:
                raise RuntimeError("Gazebo process exited at startup; see evaluation_results/mobility_lab/gazebo.log")
            self.applied_physics = {k: cfg[k] for k in PHYSICS}
            self.error = None
        except Exception as exc:
            self.error = str(exc)
            self.stop_sim(close_bridge=True)
            raise
        finally:
            with self.lock:
                self.restarting = False

    def physics_dirty(self):
        return (
            self.applied_physics is None
            or any(self.applied_physics[k] != self.settings[k] for k in PHYSICS)
        )

    def change_settings(self, change):
        with self.lock:
            if self.bridge is not None and self.bridge.node.stage in ("pre", "hold", "post"):
                raise RuntimeError("Cancel the experiment before changing settings")
            self.settings = validate_settings({**self.settings, **change})
            write_settings(self.settings)
            return self.settings

    def load_lab_yaml(self):
        """Restore the last explicitly saved shared YAML into active lab settings."""
        with self.lock:
            if self.bridge is not None and self.bridge.node.stage in ("pre", "hold", "post"):
                raise RuntimeError("Cancel the experiment before loading settings")
            saved = read_lab_yaml("mobility")
            if saved is None:
                raise RuntimeError("No saved Mobility Lab YAML. Save the current settings first.")
            self.settings = validate_settings(saved)
            write_settings(self.settings)
            return {
                "loaded": str(lab_yaml_path("mobility")),
                "settings": self.settings,
            }

    def save_lab_yaml(self):
        """One deliberate save action; interactive settings remain JSON drafts."""
        with self.lock:
            return {"saved": str(save_lab_yaml(
                "mobility", self.settings, validator=validate_settings))}

    def publish(self):
        # Publish only explicitly saved YAML, not the JSON working draft.
        # No Gazebo/ROS state is modified until the normal sim restarts.
        with self.lock:
            if self.bridge is not None and self.bridge.node.stage in ("pre", "hold", "post"):
                raise RuntimeError("Cancel the experiment before publishing")
            current_saved = read_lab_yaml("mobility")
            if current_saved is None:
                raise RuntimeError("Click Save Mobility Lab YAML before publishing")
            clean = validate_settings(current_saved)
            return publish_saved_calibration(lab_yaml_path("mobility"))

    def run(self):
        with self.lock:
            if self.restarting:
                raise RuntimeError("Simulation is restarting")
            if self.bridge is None:
                raise RuntimeError("Start Simulation before running an experiment")
            if self.physics_dirty():
                raise RuntimeError("Physics changed. Click Restart Simulation before testing.")
            if not self.attach and (self.proc is None or self.proc.poll() is not None):
                raise RuntimeError("Simulation is not running. Click Start Simulation.")
            return self.bridge.node.start(self.settings)

    def status(self):
        with self.lock:
            data = self.bridge.node.status(rows=800) if self.bridge is not None else {
                "stage": "idle", "sim_time": 0.0, "joint_age_wall_s": None,
                "truth_age_wall_s": None, "joints_rpm": None, "truth_velocity": None,
                "pose": None, "requested_rpm": [0.0, 0.0], "sent_rpm": [0.0, 0.0],
                "limited_twist": None, "settings": self.settings, "metrics": None,
                "samples": [], "error": None, "controller_ready": False,
            }
            result = self.bridge.node.result() if self.bridge is not None else None
            settings = result["settings"] if result else self.settings
            if result:
                rmse, reference = compare_validation(
                    result["samples"], settings,
                    self.reference_step, self.reference_stop
                )
            else:
                rmse = None
                reference = phase_aligned_reference(
                    settings, self.reference_step, self.reference_stop
                )
            gazebo_alive = self.attach or (self.proc is not None and self.proc.poll() is None)
            runtime_contract = runtime_status(
                self.proc,
                started_at=self.started_at,
                started_monotonic=self.started_monotonic,
                managed=not self.attach,
                checks={
                    "gazebo_server": {
                        "ready": gazebo_alive,
                        "message": "Waiting for the Mobility Lab Gazebo server.",
                    },
                    "mobility_experiment": {
                        "ready": self.bridge is not None and data.get("stage") not in (None, "starting"),
                        "required": False,
                        "message": "Mobility experiment bridge has not reported a stage yet.",
                    },
                },
                error=self.error,
                log_ref=OUTPUT / "gazebo.log",
                startup_timeout_s=45.0,
            )
            data.update({
                "runtime_contract": runtime_contract,
                "physics_dirty": self.physics_dirty(),
                "gazebo_alive": gazebo_alive,
                "gazebo_managed": not self.attach,
                "gazebo_gui": self.gui.status(),
                "logs": {"gazebo": lab_log_tail(OUTPUT / "gazebo.log"),
                         "gazebo_gui": lab_log_tail(self.gui.log_path)},
                "restarting": self.restarting,
                "settings": self.settings,
                "result_settings": settings,
                "reference": reference[::max(1, len(reference)//450)],
                "reference_count": len(self.reference_step),
                "reference_source": self.reference_source,
                "reference_label": status_label(settings, self.reference_source),
                "real_source_count": 903 if self.reference_source == "builtin" else None,
                "reference_rmse": rmse,
                "publication": published_status(
                    read_lab_yaml("mobility") or self.settings),
                "lab_yaml": {
                    "path": str(lab_yaml_path("mobility")),
                    "saved": read_lab_yaml("mobility") is not None,
                    "matches_live": read_lab_yaml("mobility") == self.settings,
                },
                "server_error": self.error,
            })
            return data

    def upload_reference(self, csv_text):
        rows = reference_csv(csv_text)
        with self.lock:
            root = OUTPUT / "real_reference"
            root.mkdir(parents=True, exist_ok=True)
            (root / "matlab_reference.csv").write_text(csv_text)
            self.reference_step = rows
            self.reference_stop = []
            self.reference_source = "uploaded"
        return {"rows": len(rows), "path": str(root / "matlab_reference.csv")}

    def reset_reference(self):
        with self.lock:
            p = OUTPUT / "real_reference/matlab_reference.csv"
            if p.exists():
                p.unlink()
            self.reference_step, self.reference_stop, self.reference_manifest = (
                bundled_validation()
            )
            self.reference_source = "builtin"
        return {"reference": "WL/WR floor-loaded September 22 90 RPM",
                "step_samples": len(self.reference_step),
                "stop_samples": len(self.reference_stop)}

    def save_result(self):
        result = self.bridge.node.result() if self.bridge is not None else None
        if not result:
            raise RuntimeError("No completed experiment to save")
        folder = OUTPUT / "recordings" / (
            time_label() + "_" + result["settings"]["profile"]
        )
        suffix = 1
        original = folder
        while folder.exists():
            folder = Path(str(original) + "_" + str(suffix))
            suffix += 1
        folder.mkdir(parents=True)
        (folder / "samples.csv").write_text(make_csv(result["samples"]))
        result["reference_rmse"], _ = compare_validation(
            result["samples"], result["settings"],
            self.reference_step, self.reference_stop
        )
        result["reference_source"] = self.reference_source
        if self.reference_source == "builtin":
            result["reference_manifest"] = self.reference_manifest
        result["run_metadata"] = run_metadata("mobility", "recording", folder.name, outcome="completed")
        write_result(folder / "result.json", result)
        return {"saved": str(folder), "sample_count": len(result["samples"])}

    def close(self):
        self.stop_sim(close_bridge=True)


def shutil_which(command):
    import shutil
    return shutil.which(command)


