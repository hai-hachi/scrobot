#!/usr/bin/env python3
"""Isolated SCROBOT Odometry Lab web control and CSV export."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime,timezone
from copy import deepcopy
import io
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlsplit
import webbrowser

import yaml

from core import (
    DEFAULTS, PROFILE_NAMES, RATE_NAMES,
    duration as experiment_duration, interpolate_pose, pose_alignment,
    reference_path, relative_xy_path, validate
)

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from shared.lab_configs import path_for as lab_yaml_path, read as read_lab_yaml, save as save_lab_yaml
from shared.experiment_results import run_metadata, write_result
from shared.lab_ui import GazeboGUI, log_tail as lab_log_tail
from shared.web_assets import read_web_asset
from shared.processes import stop_process
from shared.python_env import lab_python_environment
from shared.runtime_status import runtime_status
from shared.sim_speed import get as read_speed, save as save_speed, cap_world, response as speed_response

HERE=Path(__file__).resolve().parents[1]
REPO=HERE.parents[2]
OUT=Path.home()/"scrobot_ws/evaluation_results/odometry_lab"
SETTINGS=OUT/"settings.json"
PUBLISHED=REPO/"src/scrobot_simulation/config/odometry_calibration.yaml"
BACKUPS=OUT/"published_backups"

sys.path.insert(0,str(REPO/"src/scrobot_simulation/launch"))
from odometry_rate_config import (
    DEFAULT_PIPELINE, ODOMETRY_INITIAL_POSE, load_pipeline, load_rates,
    prepare_configurations, validate_pipeline, validated_rates,
)



def experiment_streams_ready(status):
    """Require controller, EKF and independent Gazebo truth to be fresh."""
    if (not isinstance(status,dict) or not status.get("ready") or
            not status.get("controller_active",False) or
            not status.get("clock_ready",False)):
        return False
    streams=status.get("streams")
    if not isinstance(streams,dict):
        return False
    for name in ("ekf","ground_truth"):
        stream=streams.get(name)
        if not isinstance(stream,dict):
            return False
        age=stream.get("last_age_wall_s")
        try:
            count=int(stream.get("count",0))
            age=float(age)
        except (TypeError,ValueError):
            return False
        if count<5 or not math.isfinite(age) or age>1.5:
            return False
    return True


def _settings_without_batch(raw):
    """Strip ODOMETRY document metadata before validating motion settings."""
    if not isinstance(raw, dict):
        return raw
    return {
        key: value for key, value in raw.items()
        if key not in {"pipeline", "pipeline_batch"}
    }


def _compact_relative_path(rows,limit=240,origin=None,start_time=0.0):
    """Compact a path in its supplied or source-local initial-pose frame."""
    points=relative_xy_path(rows,origin=origin,start_time=start_time)
    if len(points)<=limit:
        return points
    indices=sorted({
        round(index*(len(points)-1)/(limit-1))
        for index in range(limit)
    })
    return [points[index] for index in indices]


def _clean_relative_path(raw,limit=240):
    """Sanitize and uniformly downsample a path without truncating its end."""
    if not isinstance(raw,list):
        return []
    clean=[]
    for point in raw[:5000]:
        if not isinstance(point,(list,tuple)) or len(point)!=2:
            continue
        try:
            x,y=float(point[0]),float(point[1])
        except (TypeError,ValueError):
            continue
        if math.isfinite(x) and math.isfinite(y):
            clean.append([round(x,4),round(y,4)])
    if len(clean)>limit:
        indices=sorted({
            round(index*(len(clean)-1)/(limit-1))
            for index in range(limit)
        })
        clean=[clean[index] for index in indices]
    return clean if len(clean)>=2 else []


def _clean_error_series(raw, limit=120):
    """Keep bounded, finite per-sample errors for every batch configuration."""
    if not isinstance(raw, list):
        return []
    by_time = {}
    for row in raw[:2000]:
        if not isinstance(row, dict):
            continue
        try:
            stamp = float(row.get("t"))
            error = float(row.get("error"))
        except (TypeError, ValueError):
            continue
        if math.isfinite(stamp) and math.isfinite(error):
            by_time[stamp] = {"t": round(stamp, 4), "error": round(error, 6)}
    clean = [by_time[stamp] for stamp in sorted(by_time)]
    if len(clean) > limit:
        indices = sorted({
            round(index * (len(clean) - 1) / (limit - 1))
            for index in range(limit)
        })
        clean = [clean[index] for index in indices]
    return clean if len(clean) >= 2 else []


def validate_pipeline_batch(raw=None):
    """Validate the compact, YAML-persisted list of pipeline presets/results."""
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError("Pipeline batch must be a mapping")
    configs = raw.get("configs", [])
    if not isinstance(configs, list) or len(configs) > 40:
        raise ValueError("Pipeline batch must contain at most 40 configurations")
    clean_configs = []
    seen = set()
    for index, item in enumerate(configs):
        if not isinstance(item, dict):
            raise ValueError(f"Pipeline configuration {index + 1} must be a mapping")
        raw_id=item.get("id")
        if not isinstance(raw_id,str):
            raise ValueError("Pipeline configuration IDs must be strings")
        config_id=raw_id.strip()
        if not config_id or len(config_id)>80 or config_id in seen:
            raise ValueError("Pipeline configuration IDs must be unique non-empty strings")
        seen.add(config_id)
        raw_name=item.get("name")
        if raw_name is not None and not isinstance(raw_name,str):
            raise ValueError(f"Pipeline configuration {index + 1} name must be a string")
        name=(raw_name or f"Configuration {index + 1}").strip()[:80]
        if not name:
            name=f"Configuration {index + 1}"
        selected = item.get("selected", False)
        if type(selected) is not bool:
            raise ValueError(f"{name}: selected must be boolean")
        state = validate_pipeline(item.get("state"))
        clean_configs.append({
            "id": config_id,
            "name": name,
            "selected": selected,
            "state": state,
        })
    results = raw.get("results", [])
    if not isinstance(results, list) or len(results) > 100:
        raise ValueError("Pipeline batch results must be a list of at most 100 entries")
    clean_results = []
    metric_keys = (
        "position_rmse_m", "position_ise_m2_s", "yaw_rmse_deg",
        "yaw_ise_deg2_s", "linear_velocity_rmse_m_s",
        "linear_velocity_ise_m2_s", "angular_velocity_rmse_rad_s",
        "angular_velocity_ise_rad2_s", "alignment_time_s",
        "physical_position_rmse_m", "physical_position_ise_m2_s",
        "physical_yaw_rmse_deg", "physical_yaw_ise_deg2_s",
        "physical_linear_velocity_rmse_m_s", "physical_linear_velocity_ise_m2_s",
        "physical_angular_velocity_rmse_rad_s", "physical_angular_velocity_ise_rad2_s",
    )
    for result in results:
        if not isinstance(result, dict):
            continue
        clean = {}
        for key, maximum in (
            ("config_id",80),("config_name",80),("saved",1000),("completed_at",48),
            ("comparison_model",48),
        ):
            value=result.get(key)
            if isinstance(value,str) and value.strip():
                clean[key]=value.strip()[:maximum]
        profile=result.get("profile")
        if isinstance(profile,str) and profile in PROFILE_NAMES:
            clean["profile"]=profile
        for key in metric_keys:
            value=result.get(key)
            if value is None and key=="position_rmse_m":
                value=result.get("ekf_position_rmse_m")
            elif value is None and key=="yaw_rmse_deg":
                value=result.get("ekf_yaw_rmse_deg")
            if isinstance(value,bool):
                continue
            try:
                number=float(value)
            except (TypeError,ValueError):
                continue
            if math.isfinite(number) and number>=0:
                clean[key]=number
        samples=result.get("samples")
        if isinstance(samples,int) and not isinstance(samples,bool) and 0<=samples<=1_000_000:
            clean["samples"]=samples
        raw_path = result.get("trajectory")
        if isinstance(raw_path, dict):
            trajectory={
                "reference":_clean_relative_path(raw_path.get("reference")),
                "ground_truth":_clean_relative_path(raw_path.get("ground_truth")),
                "filtered":_clean_relative_path(raw_path.get("filtered")),
            }
            trajectory={key:points for key,points in trajectory.items() if points}
            if trajectory:
                clean["trajectory"]=trajectory
        raw_motion = result.get("motion_settings")
        if isinstance(raw_motion, dict):
            motion_settings = {}
            profile = raw_motion.get("profile")
            if isinstance(profile, str) and profile in PROFILE_NAMES:
                motion_settings["profile"] = profile
            for key in ("linear_m_s", "angular_rad_s", "pre_s"):
                value=raw_motion.get(key)
                if isinstance(value,bool):
                    continue
                try:
                    value=float(value)
                except (TypeError,ValueError):
                    continue
                if math.isfinite(value):
                    motion_settings[key]=value
            if motion_settings:
                clean["motion_settings"] = motion_settings
        raw_errors = result.get("error_series")
        if isinstance(raw_errors, dict):
            error_series = {
                key: _clean_error_series(raw_errors.get(key))
                for key in ("position", "yaw", "linear_velocity", "angular_velocity")
            }
            error_series = {
                key: rows for key, rows in error_series.items() if rows
            }
            if error_series:
                clean["error_series"] = error_series

        raw_physical_errors = result.get("physical_error_series")
        if isinstance(raw_physical_errors, dict):
            physical_error_series = {
                key: _clean_error_series(raw_physical_errors.get(key))
                for key in ("position", "yaw", "linear_velocity", "angular_velocity")
            }
            physical_error_series = {
                key: rows for key, rows in physical_error_series.items() if rows
            }
            if physical_error_series:
                clean["physical_error_series"] = physical_error_series
        if clean:
            clean_results.append(clean)
    return {"configs": clean_configs, "results": clean_results}


def _file_signature(path):
    """Return a cheap file-change token without reading or parsing the file."""
    try:
        stat=Path(path).stat()
    except FileNotFoundError:
        return None
    return (stat.st_mtime_ns,stat.st_size)


def _validated_lab_yaml(raw):
    """Validate a saved ODOMETRY document once and keep its reusable snapshot."""
    if raw is None:
        return None
    return {
        "settings":validate(_settings_without_batch(raw)),
        "pipeline":validate_pipeline(raw.get("pipeline",DEFAULT_PIPELINE)),
        "pipeline_batch":validate_pipeline_batch(raw.get("pipeline_batch")),
    }


def saved_settings(saved_yaml=None, *, read_yaml=True):
    if read_yaml:
        saved_yaml = read_lab_yaml("odometry")
    if saved_yaml is not None:
        return validate(_settings_without_batch(saved_yaml))
    if not SETTINGS.is_file():
        return dict(DEFAULTS)
    return validate(json.loads(SETTINGS.read_text(encoding="utf-8")))


def persist(settings):
    OUT.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(
        mode="w",encoding="utf-8",dir=OUT,prefix=".odometry_settings_",delete=False
    ) as fd:
        path=Path(fd.name)
        json.dump(settings,fd,indent=2)
        fd.write("\n")
    try:
        os.replace(path,SETTINGS)
    finally:
        path.unlink(missing_ok=True)


def rates_of(settings):
    return validated_rates({key:settings[key] for key in RATE_NAMES})


def publish_settings(settings, pipeline=None):
    """Back up and replace only the SIMULATION YAML, never hardware configs."""
    before_doc=yaml.safe_load(PUBLISHED.read_text(encoding="utf-8"))
    before=validated_rates(before_doc.get("rates"))
    after=rates_of(settings)
    pipeline_was_published="pipeline" in before_doc
    before_pipeline=load_pipeline(PUBLISHED)
    after_pipeline=validate_pipeline(pipeline, publishable=True) if pipeline is not None else before_pipeline
    include_pipeline=pipeline is not None or pipeline_was_published
    if (before==after and before_pipeline==after_pipeline and
            (pipeline is None or pipeline_was_published)):
        return {"changed":False,"path":str(PUBLISHED),"backup":None,
                "pipeline":after_pipeline}
    BACKUPS.mkdir(parents=True,exist_ok=True)
    stamp=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    backup=BACKUPS/(stamp+".yaml")
    old=PUBLISHED.read_text(encoding="utf-8")
    doc={
        "schema_version":1,
        "rates":after,
    }
    # A rates-only Publish must preserve the original EKF source masks when
    # no pipeline has ever been published. Explicit pipeline Publish adds
    # this field; subsequent rates-only Publish operations retain it.
    if include_pipeline:
        doc["pipeline"]=after_pipeline
    new="# Simulation-only Odometry Lab published calibration.\n"+yaml.safe_dump(doc,sort_keys=False)
    with tempfile.NamedTemporaryFile(
        mode="w",encoding="utf-8",dir=PUBLISHED.parent,
        prefix=".odometry_calibration_",delete=False
    ) as fd:
        tmp=Path(fd.name)
        fd.write(new)
        fd.flush()
        os.fsync(fd.fileno())
    try:
        staged=yaml.safe_load(tmp.read_text(encoding="utf-8"))
        if (not isinstance(staged,dict) or
                staged.get("schema_version")!=1 or
                validated_rates(staged.get("rates"))!=after or
                validate_pipeline(staged.get("pipeline"),publishable=True)!=after_pipeline):
            raise RuntimeError("Staged publication failed validation")
        # Do not overwrite a calibration that changed after our initial read.
        if PUBLISHED.read_text(encoding="utf-8")!=old:
            raise RuntimeError("Published calibration changed during this update; retry Publish")
        with backup.open("x",encoding="utf-8") as backup_file:
            backup_file.write(old)
            backup_file.flush()
            os.fsync(backup_file.fileno())
        os.replace(tmp,PUBLISHED)
    finally:
        tmp.unlink(missing_ok=True)
    return {"changed":True,"path":str(PUBLISHED),"backup":str(backup),
            "pipeline":after_pipeline}


def csv_text(rows):
    if not rows:
        return ""
    keys=sorted(set().union(*(r.keys() for r in rows)))
    buf=io.StringIO()
    writer=csv.DictWriter(buf,fieldnames=keys)
    writer.writeheader()
    writer.writerows(rows)
    return buf.getvalue()


class Lab:
    def __init__(self,attach=False):
        from ament_index_python.packages import get_package_share_directory
        self.share=get_package_share_directory
        self.lock=threading.RLock()
        yaml_settings=read_lab_yaml("odometry")
        self._saved_yaml_cache=_validated_lab_yaml(yaml_settings)
        self._saved_yaml_signature=_file_signature(lab_yaml_path("odometry"))
        self._published_yaml_cache=None
        self._published_yaml_signature=None
        self.batch_revision=1
        self.pipeline_batch=deepcopy(
            self._saved_yaml_cache["pipeline_batch"]
            if self._saved_yaml_cache else validate_pipeline_batch()
        )
        self.settings=(
            deepcopy(self._saved_yaml_cache["settings"])
            if self._saved_yaml_cache else saved_settings(yaml_settings,read_yaml=False)
        )
        self.current_pipeline=deepcopy(
            self._saved_yaml_cache["pipeline"]
            if self._saved_yaml_cache else DEFAULT_PIPELINE
        )
        self._refresh_saved_yaml_match_state()
        self.active_pipeline=deepcopy(self.current_pipeline)
        self.active_pipeline_config=None
        self.batch_status={
            "state":"idle","current":None,"completed":0,"total":0,
            "results":list(self.pipeline_batch["results"]),"error":None,
        }
        self.batch_thread=None
        OUT.mkdir(parents=True,exist_ok=True)
        sim_share=Path(self.share("scrobot_simulation"))
        mobility=yaml.safe_load(
            (sim_share/"config/mobility_calibration.yaml").read_text(encoding="utf-8")
        )
        # This is a static source-domain fact; never reread its YAML on /status.
        self.mobility_yaml_saved=read_lab_yaml("mobility") is not None
        self.motor_model=mobility["motor"]["model"]
        if self.motor_model not in ("baseline","first_order"):
            raise RuntimeError("Invalid published Mobility Lab motor model")
        self.command_topic=(
            "/cmd_vel_motor_target" if self.motor_model=="first_order"
            else "/diff_drive_controller/cmd_vel"
        )
        # Do not initialize rclpy or any simulator process when the workspace opens.
        self.bridge=None
        self.attach=attach
        self.proc=None
        self.started_at=None
        self.started_monotonic=None
        self.log=None
        self.gui=GazeboGUI(OUT/"gazebo_gui.log",env=lab_python_environment(REPO))
        self.restarting=False
        self.closing=False
        self.error=None
        self.active_rates=None
        if self.attach:
            self._ensure_bridge()
            self.active_rates=rates_of(self.settings)

    def _ensure_bridge(self):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.bridge is None:
                from ros_adapter import RosBridge
                self.bridge=RosBridge(self.settings,self.command_topic)
            return self.bridge

    def start_simulation(self):
        if self.attach:
            raise RuntimeError("Cannot start a simulation in attach mode")
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.restarting:
                raise RuntimeError("Simulation restart is already in progress")
            if self.proc is not None and self.proc.poll() is None:
                return {"started":True,"already_running":True}
            self._ensure_bridge()
        return self.restart()

    def stop_sim(self, *, close_bridge=False):
        # Retain ownership until every process and bridge close has succeeded.
        errors=[]
        with self.lock:
            try:
                self.gui.close()
            except Exception as exc:
                errors.append("Gazebo GUI: "+str(exc))
            if self.bridge is not None and close_bridge:
                bridge=self.bridge
                try:
                    bridge.node.abort()
                except Exception as exc:
                    errors.append("ROS abort: "+str(exc))
                try:
                    bridge.close()
                except Exception as exc:
                    errors.append("ROS bridge close: "+str(exc))
                else:
                    if self.bridge is bridge:
                        self.bridge=None
            proc=self.proc
            if proc is not None:
                try:
                    stopped=stop_process(proc,timeouts=(4,2,1))
                except Exception as exc:
                    stopped=False
                    errors.append("Gazebo process stop: "+str(exc))
                if stopped and self.proc is proc:
                    self.proc=None
                elif not stopped:
                    errors.append("Gazebo process did not exit after SIGKILL")
            # Keep the log open while an owned process may still be writing.
            if self.log is not None and self.proc is None:
                try:
                    self.log.close()
                except Exception as exc:
                    errors.append("Gazebo log close: "+str(exc))
                else:
                    self.log=None
            if close_bridge and self.bridge is None and self.proc is None:
                self.active_rates=None
            if errors:
                self.error="; ".join(errors)
                raise RuntimeError("Simulation cleanup incomplete: "+self.error)
    def restart(self, pipeline=None, pipeline_config=None):
        if self.attach:
            raise RuntimeError("Cannot restart an externally managed simulation")
        selected_pipeline=validate_pipeline(
            pipeline if pipeline is not None else self.current_pipeline,
            publishable=True,
        )
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
        self._ensure_bridge()
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.restarting:
                raise RuntimeError("Restart in progress")
            if self.batch_thread is not None and self.batch_thread.is_alive() and pipeline is None:
                raise RuntimeError("The simulation is controlled by the active configuration batch")
            self.restarting=True
            self.active_pipeline=selected_pipeline
            self.active_pipeline_config=deepcopy(pipeline_config)
            config=dict(self.settings)
            config["use_magnetometer"]=self.active_pipeline["nodes"]["magnetometer"]
        try:
            self._ensure_bridge().node.reset_for_restart()
            self.stop_sim(close_bridge=False)
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if not shutil.which("ros2"):
                raise RuntimeError("ROS 2 unavailable: source Jazzy and workspace install")
            controllers=(
                Path(self.share("scrobot_control"))/"config/controllers.yaml"
            )
            ekf=Path(self.share("scrobot_localization"))/"config/ekf.yaml"
            generated=prepare_configurations(
                rates_of(config),controllers,ekf,
                pipeline=self.active_pipeline,
                initial_pose=ODOMETRY_INITIAL_POSE,
            )
            self.log=(OUT/"gazebo.log").open("ab")
            source = REPO / "src/scrobot_simulation/worlds/badminton_court.sdf"
            capped = cap_world(source, OUT / "rtf_world.sdf", read_speed("odometry"))
            cmd=[
                "ros2","launch","scrobot_simulation","odometry_lab.launch.py",
                "world:="+capped,
                "use_magnetometer:="+str(self.active_pipeline["nodes"]["magnetometer"]).lower(),
                "use_madgwick:="+str(self.active_pipeline["nodes"]["madgwick"]).lower(),
                "ekf_params:="+generated["ekf_params"],
                "imu_rate_hz:="+str(config["imu_hz"]),
                "magnetometer_rate_hz:="+str(config["magnetometer_hz"]),
                "ground_truth_rate_hz:="+str(config["ground_truth_hz"]),
                "controller_params:="+generated["controller_params"],
            ]
            with self.lock:
                if getattr(self,"closing",False):
                    raise RuntimeError("ODOMETRY backend is shutting down")
                self.proc=subprocess.Popen(
                    cmd,stdout=self.log,stderr=subprocess.STDOUT,
                    start_new_session=True,env=lab_python_environment(REPO)
                )
                # The ROS recorder survives the Gazebo process restart. Tell
                # its clock guard that a new /clock epoch is now expected.
                self.bridge.node.note_simulation_process_started()
                self.started_at=time.time()
                self.started_monotonic=time.monotonic()
            time.sleep(0.1)
            if self.proc.poll() is not None:
                raise RuntimeError("Gazebo launch exited. Inspect "+str(OUT/"gazebo.log"))
            self.active_rates=rates_of(config)
            with self.bridge.node.lock:
                self.bridge.node.settings=dict(config)
            self.error=None
            return {"started":True}
        except Exception as exc:
            self.error=str(exc)
            self.stop_sim(close_bridge=True)
            raise
        finally:
            with self.lock:
                self.restarting=False

    def change_settings(self,raw):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.batch_thread is not None and self.batch_thread.is_alive():
                raise RuntimeError("Motion settings are locked while the simulation batch is running")
            if self.bridge is not None and self.bridge.node.state in ("pre","running"):
                raise RuntimeError("Cancel experiment before changing parameters")
            candidate=validate({**self.settings,**raw})
            if candidate==self.settings:
                return dict(self.settings)
            persist(candidate)
            self.settings=candidate
            self._refresh_saved_yaml_match_state()
            return dict(self.settings)

    def change_pipeline(self,raw):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.batch_thread is not None and self.batch_thread.is_alive():
                raise RuntimeError("Estimator pipeline is locked while the simulation batch is running")
            if self.bridge is not None and self.bridge.node.state in ("pre","running"):
                raise RuntimeError("Cancel experiment before changing the estimator pipeline")
            self.current_pipeline=validate_pipeline(raw)
            self._refresh_saved_yaml_match_state()
            return deepcopy(self.current_pipeline)

    def _refresh_saved_yaml_match_state(self):
        saved=getattr(self,"_saved_yaml_cache",None)
        self._saved_batch_matches_live=(
            saved is not None and saved["pipeline_batch"]==self.pipeline_batch
        )
        self._saved_yaml_matches_live=(
            saved is not None and
            saved["settings"]==self.settings and
            saved["pipeline"]==self.current_pipeline and
            self._saved_batch_matches_live
        )

    def _saved_yaml_snapshot(self):
        signature=_file_signature(lab_yaml_path("odometry"))
        if signature!=self._saved_yaml_signature:
            raw=read_lab_yaml("odometry")
            self._saved_yaml_cache=_validated_lab_yaml(raw)
            self._saved_yaml_signature=_file_signature(lab_yaml_path("odometry"))
            if hasattr(self,"settings") and hasattr(self,"pipeline_batch"):
                self._refresh_saved_yaml_match_state()
        return self._saved_yaml_cache

    def _published_yaml_snapshot(self):
        signature=_file_signature(PUBLISHED)
        if signature!=self._published_yaml_signature:
            document=yaml.safe_load(PUBLISHED.read_text(encoding="utf-8"))
            if not isinstance(document,dict) or document.get("schema_version")!=1:
                raise ValueError(f"Invalid odometry calibration schema: {PUBLISHED}")
            self._published_yaml_cache={
                "document":document,
                "pipeline":validate_pipeline(document.get("pipeline")),
                "rates":validated_rates(document.get("rates")),
            }
            self._published_yaml_signature=_file_signature(PUBLISHED)
        return self._published_yaml_cache

    def pipeline_batch_snapshot(self):
        """Return lightweight configuration definitions for the Configure view."""
        with self.lock:
            return {
                "pipeline_batch":{
                    "configs":deepcopy(self.pipeline_batch["configs"]),
                    "results":[],
                },
                "revision":self.batch_revision,
            }

    def pipeline_batch_results_snapshot(self):
        """Return historical plots only after the user opens the Experiment view."""
        with self.lock:
            return {
                "results":deepcopy(self.pipeline_batch["results"]),
                "revision":self.batch_revision,
            }

    def save_lab_yaml(self,pipeline=None,*,allow_batch=False):
        with self.lock:
            if getattr(self,"closing",False) and not allow_batch:
                raise RuntimeError("ODOMETRY backend is shutting down")
            if (not allow_batch and self.batch_thread is not None
                    and self.batch_thread.is_alive()):
                raise RuntimeError("Cannot save the lab configuration while a batch is running")
            if self.bridge is not None and self.bridge.node.state in ("pre", "running"):
                raise RuntimeError("Cancel experiment before saving Odometry Lab YAML")
            candidate_pipeline=(
                validate_pipeline(pipeline) if pipeline is not None
                else deepcopy(self.current_pipeline)
            )
            payload={
                **self.settings,
                "pipeline":deepcopy(candidate_pipeline),
                "pipeline_batch":deepcopy(self.pipeline_batch),
            }
            def validate_document(raw):
                batch=validate_pipeline_batch(raw.get("pipeline_batch"))
                current=validate_pipeline(raw.get("pipeline",DEFAULT_PIPELINE))
                clean=validate(_settings_without_batch(raw))
                return {**clean,"pipeline":current,"pipeline_batch":batch}
            path = save_lab_yaml("odometry", payload, validator=validate_document)
            self.current_pipeline=candidate_pipeline
            self._saved_yaml_cache=_validated_lab_yaml(payload)
            self._saved_yaml_signature=_file_signature(path)
            self._saved_batch_matches_live=True
            self._saved_yaml_matches_live=True
            self.batch_revision+=1
            return {
                "saved":str(path),
                "settings":dict(self.settings),
                "pipeline":deepcopy(self.current_pipeline),
                "pipeline_batch":{
                    "configs":deepcopy(self.pipeline_batch["configs"]),
                    "results":[],
                },
                "pipeline_batch_revision":self.batch_revision,
            }

    def load_lab_config(self):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.batch_thread is not None and self.batch_thread.is_alive():
                raise RuntimeError("Cannot load a lab configuration while a batch is running")
            if self.bridge is not None and self.bridge.node.state in ("pre", "running"):
                raise RuntimeError("Cancel the active experiment before loading a lab configuration")
            saved=self._saved_yaml_snapshot()
            if saved is None:
                raise RuntimeError("No saved Odometry Lab YAML configuration exists yet")
            settings=deepcopy(saved["settings"])
            pipeline=deepcopy(saved["pipeline"])
            # Reuse the already validated history snapshot. The Configure view
            # only needs config definitions; the history endpoint copies results
            # only when the Experiment view explicitly requests them.
            batch=saved["pipeline_batch"]
            if settings!=self.settings:
                persist(settings)
            self.settings=settings
            self.current_pipeline=pipeline
            self.pipeline_batch=batch
            self.batch_status["results"]=batch["results"]
            self._refresh_saved_yaml_match_state()
            self.batch_revision+=1
            return {
                "loaded":str(lab_yaml_path("odometry")),
                "settings":dict(self.settings),
                "pipeline":deepcopy(self.current_pipeline),
                "pipeline_batch":{
                    "configs":deepcopy(self.pipeline_batch["configs"]),
                    "results":[],
                },
                "pipeline_batch_revision":self.batch_revision,
                "restart_required":(
                    self.active_rates!=rates_of(self.settings) or
                    self.active_pipeline!=self.current_pipeline
                ),
            }

    def _assert_pipeline_batch_editable(self):
        if getattr(self,"closing",False):
            raise RuntimeError("ODOMETRY backend is shutting down")
        if self.batch_thread is not None and self.batch_thread.is_alive():
            raise RuntimeError("Cannot edit the pipeline batch while it is running")
        if self.bridge is not None and self.bridge.node.state in ("pre", "running"):
            raise RuntimeError("Cancel the experiment before editing the pipeline batch")

    def _commit_pipeline_batch(self, candidate):
        validated=validate_pipeline_batch(candidate)
        previous=self.pipeline_batch
        self.pipeline_batch=validated
        try:
            saved=self.save_lab_yaml(allow_batch=True)
        except Exception:
            self.pipeline_batch=previous
            raise
        self.batch_status["results"]=deepcopy(validated["results"])
        return {
            "saved":saved["saved"],
            "config_count":len(self.pipeline_batch["configs"]),
            "result_count":len(self.pipeline_batch["results"]),
        }

    def save_pipeline_batch(self, raw):
        with self.lock:
            self._assert_pipeline_batch_editable()
            if not isinstance(raw, dict):
                raise ValueError("Pipeline batch update must be an object")
            payload={**self.pipeline_batch,**raw}
            result=self._commit_pipeline_batch(payload)
            # Compatibility response for older clients that still use the
            # bulk batch endpoint. Targeted routes below stay deliberately small.
            result["pipeline_batch"]=deepcopy(self.pipeline_batch)
            return result

    def add_pipeline_configuration(self, raw):
        with self.lock:
            self._assert_pipeline_batch_editable()
            if not isinstance(raw, dict):
                raise ValueError("Pipeline configuration must be an object")
            self._assert_batch_config_shape(raw)
            config={
                **raw,
                "id":raw["id"].strip(),
                "name":raw["name"].strip()[:80] or "Configuration",
            }
            payload={
                "configs":[*self.pipeline_batch["configs"],config],
                "results":self.pipeline_batch["results"],
            }
            result=self._commit_pipeline_batch(payload)
            result["config"]=deepcopy(next(
                item for item in self.pipeline_batch["configs"]
                if item["id"]==config["id"]
            ))
            return result

    @staticmethod
    def _assert_batch_config_shape(raw):
        required={"id","name","selected","state"}
        if not isinstance(raw,dict) or set(raw)!=required:
            raise ValueError("A saved configuration requires id, name, selected and state")
        if not isinstance(raw["id"],str) or not isinstance(raw["name"],str):
            raise ValueError("A saved configuration ID and name must be strings")
        config_id=raw["id"].strip()
        if not config_id or len(config_id)>80:
            raise ValueError("A saved configuration ID must contain 1 to 80 non-whitespace characters")
        if type(raw["selected"]) is not bool or not isinstance(raw["state"],dict):
            raise ValueError("A saved configuration requires a boolean selection and object state")

    def remove_pipeline_configuration(self, config_id):
        with self.lock:
            self._assert_pipeline_batch_editable()
            if not isinstance(config_id, str) or not config_id.strip():
                raise ValueError("A configuration ID is required")
            config_id=config_id.strip()
            configs=self.pipeline_batch["configs"]
            if not any(item["id"]==config_id for item in configs):
                raise ValueError("The selected pipeline configuration is not saved")
            candidate={
                "configs":[item for item in configs if item["id"]!=config_id],
                "results":[
                    item for item in self.pipeline_batch["results"]
                    if item.get("config_id")!=config_id
                ],
            }
            result=self._commit_pipeline_batch(candidate)
            result["removed_id"]=config_id
            return result

    def select_pipeline_configuration(self, config_id, selected):
        with self.lock:
            self._assert_pipeline_batch_editable()
            if not isinstance(config_id, str) or not config_id.strip():
                raise ValueError("A configuration ID is required")
            if type(selected) is not bool:
                raise ValueError("selected must be boolean")
            config_id=config_id.strip()
            configs=deepcopy(self.pipeline_batch["configs"])
            item=next((entry for entry in configs if entry["id"]==config_id),None)
            if item is None:
                raise ValueError("The selected pipeline configuration is not saved")
            item["selected"]=selected
            result=self._commit_pipeline_batch({
                "configs":configs,
                "results":self.pipeline_batch["results"],
            })
            result["config_id"]=config_id
            result["selected"]=selected
            return result

    def publish_pipeline(self, config_id):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.batch_thread is not None and self.batch_thread.is_alive():
                raise RuntimeError("Cannot publish to the main simulation while a batch is running")
            if self.bridge is not None and self.bridge.node.state in ("pre", "running"):
                raise RuntimeError("Cancel the experiment before publishing a pipeline")
            saved=read_lab_yaml("odometry")
            if saved is None:
                raise RuntimeError("Save Odometry Lab YAML before publishing a configuration")
            batch=validate_pipeline_batch(saved.get("pipeline_batch"))
            item=next((entry for entry in batch["configs"] if entry["id"]==config_id),None)
            if item is None:
                raise ValueError("The selected pipeline configuration is not saved in the lab YAML")
            pipeline=validate_pipeline(item["state"],publishable=True)
            settings=validate(_settings_without_batch(saved))
            result=publish_settings(settings,pipeline=pipeline)
            result["config_id"]=item["id"]
            result["config_name"]=item["name"]
            return result

    def run_selected_batch(self):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.attach:
                raise RuntimeError("Configuration batches require the managed Odometry Lab simulation")
            if self.batch_thread is not None and self.batch_thread.is_alive():
                raise RuntimeError("A simulation batch is already running")
            if self.bridge is not None and self.bridge.node.state in ("pre", "running"):
                raise RuntimeError("Stop the active experiment before starting a batch")
            selected=[deepcopy(item) for item in self.pipeline_batch["configs"] if item["selected"]]
            if not selected:
                raise ValueError("Select at least one saved pipeline configuration for simulation")
            for item in selected:
                validate_pipeline(item["state"],publishable=True)
            self.batch_status={
                "state":"running","current":selected[0]["name"],
                "completed":0,"total":len(selected),"results":[],
                "error":None,
            }
            self.batch_thread=threading.Thread(
                target=self._run_selected_batch,
                args=(selected,),daemon=True,name="OdometryPipelineBatch"
            )
            self.batch_thread.start()
            return {"started":True,"total":len(selected)}

    def _run_selected_batch(self, selected):
        results=[]
        try:
            for index,item in enumerate(selected):
                with self.lock:
                    if getattr(self,"closing",False):
                        raise RuntimeError("ODOMETRY backend is shutting down")
                    self.batch_status.update({
                        "state":"running","current":item["name"],
                        "completed":index,"total":len(selected),
                        "results":list(results),"error":None,
                    })
                self.restart(
                    pipeline=item["state"],
                    pipeline_config={"id":item["id"],"name":item["name"]},
                )
                ready_deadline=time.monotonic()+75.0
                while time.monotonic()<ready_deadline:
                    if getattr(self,"closing",False):
                        raise RuntimeError("ODOMETRY backend is shutting down")
                    if self.proc is None or self.proc.poll() is not None:
                        raise RuntimeError("Simulation exited while preparing "+item["name"])
                    current=self.bridge.node.status()
                    # Wait until the wheel controller, ground truth and EKF
                    # are all publishing fresh samples. The subsequent 0.6 s
                    # pre-run then guarantees both pose streams bracket t=0.
                    if experiment_streams_ready(current):
                        break
                    time.sleep(0.25)
                else:
                    raise RuntimeError("Timed out waiting for fresh wheel, ground-truth and EKF streams for "+item["name"])
                self.run(batch_item=True)
                run_deadline=time.monotonic()+max(120.0,experiment_duration(self.settings)*3.0+30.0)
                while time.monotonic()<run_deadline:
                    if getattr(self,"closing",False):
                        raise RuntimeError("ODOMETRY backend is shutting down")
                    current=self.bridge.node.status()
                    if current["state"]=="complete":
                        break
                    if current["state"]=="aborted":
                        raise RuntimeError(current.get("error") or ("Experiment aborted for "+item["name"]))
                    if self.proc is None or self.proc.poll() is not None:
                        raise RuntimeError("Simulation exited during "+item["name"])
                    time.sleep(0.25)
                else:
                    raise RuntimeError("Timed out while recording "+item["name"])
                result=self.bridge.node.result()
                if not result:
                    raise RuntimeError("No recorded metrics were produced for "+item["name"])
                result["pipeline"]=deepcopy(self.active_pipeline)
                result["pipeline_config"]=deepcopy(self.active_pipeline_config)
                metrics=result.get("metrics") or {}
                filtered=metrics.get("filtered") or {}
                physical=metrics.get("physical") or {}
                position=filtered.get("position") or {}
                yaw=filtered.get("yaw") or {}
                linear=filtered.get("linear_velocity") or {}
                angular=filtered.get("angular_velocity") or {}
                physical_position=physical.get("position") or {}
                physical_yaw=physical.get("yaw") or {}
                physical_linear=physical.get("linear_velocity") or {}
                physical_angular=physical.get("angular_velocity") or {}
                data=result.get("data") or {}
                ground_truth=data.get("ground_truth",[])
                alignment=pose_alignment(data.get("ekf",[]),ground_truth,0.0)
                if alignment is None:
                    ekf_count=len(data.get("ekf",[]))
                    truth_count=len(ground_truth)
                    raise RuntimeError(
                        "No overlapping filtered-odometry and Gazebo ground-truth pose samples "
                        "after the scheduled start (EKF samples: "+str(ekf_count)+
                        ", ground-truth samples: "+str(truth_count)+")."
                    )
                alignment_time=alignment["time"]
                truth_origin=alignment["truth_origin"]
                # Do not independently re-zero the EKF path: compare it in
                # the same Gazebo start frame used by ground truth.
                filtered_origin=truth_origin
                settings=result.get("settings") or self.settings
                summary={
                    "config_id":item["id"],"config_name":item["name"],
                    "comparison_model":"ideal-reference-v1",
                    "profile":settings.get("profile"),
                    "motion_settings":{
                        key:settings.get(key)
                        for key in ("profile","linear_m_s","angular_rad_s","pre_s")
                    },
                    "alignment_time_s":round(alignment_time,6),
                    "position_rmse_m":position.get("rmse"),
                    "position_ise_m2_s":position.get("ise"),
                    "yaw_rmse_deg":yaw.get("rmse"),
                    "yaw_ise_deg2_s":yaw.get("ise"),
                    "linear_velocity_rmse_m_s":linear.get("rmse"),
                    "linear_velocity_ise_m2_s":linear.get("ise"),
                    "angular_velocity_rmse_rad_s":angular.get("rmse"),
                    "angular_velocity_ise_rad2_s":angular.get("ise"),
                    "physical_position_rmse_m":physical_position.get("rmse"),
                    "physical_position_ise_m2_s":physical_position.get("ise"),
                    "physical_yaw_rmse_deg":physical_yaw.get("rmse"),
                    "physical_yaw_ise_deg2_s":physical_yaw.get("ise"),
                    "physical_linear_velocity_rmse_m_s":physical_linear.get("rmse"),
                    "physical_linear_velocity_ise_m2_s":physical_linear.get("ise"),
                    "physical_angular_velocity_rmse_rad_s":physical_angular.get("rmse"),
                    "physical_angular_velocity_ise_rad2_s":physical_angular.get("ise"),
                    "samples":position.get("samples"),
                    "trajectory":{
                        "reference":reference_path(settings,start_time=alignment_time),
                        "ground_truth":_compact_relative_path(
                            ground_truth,origin=truth_origin,start_time=alignment_time
                        ),
                        "filtered":_compact_relative_path(
                            data.get("ekf",[]),origin=filtered_origin,start_time=alignment_time
                        ),
                    },
                    "error_series":metrics.get("series") or {},
                    "physical_error_series":metrics.get("physical_series") or {},
                    "completed_at":datetime.now(timezone.utc).isoformat(),
                }
                # Persist only after validation and compact summary construction,
                # so a malformed or non-overlapping run cannot leave an orphan
                # recording file behind.
                stored=self._write_result(result)
                summary["saved"]=stored["saved"]
                results.append(summary)
                with self.lock:
                    self.pipeline_batch["results"]=list(results)
                    self._refresh_saved_yaml_match_state()
                    self.save_lab_yaml(allow_batch=True)
                    self.batch_status.update({
                        "state":"running","completed":index+1,
                        "total":len(selected),"results":list(results),
                        "current":selected[index+1]["name"] if index+1<len(selected) else None,
                    })
            with self.lock:
                self.batch_status.update({
                    "state":"complete","current":None,
                    "completed":len(selected),"total":len(selected),
                    "results":list(results),"error":None,
                })
        except Exception as exc:
            # Stop an incomplete command sequence before saving partial results.
            # Otherwise save_lab_yaml correctly rejects an active experiment.
            try:
                if self.bridge is not None and self.bridge.node.state in ("pre", "running"):
                    self.bridge.node.abort()
            except Exception:
                pass
            with self.lock:
                self.batch_status.update({
                    "state":"failed","current":None,
                    "completed":len(results),"total":len(selected),
                    "results":list(results),"error":str(exc),
                })
                self.pipeline_batch["results"]=list(results)
                self._refresh_saved_yaml_match_state()
                try:
                    self.save_lab_yaml(allow_batch=True)
                except Exception as save_error:
                    self.batch_status["error"] += "; partial results could not be saved: "+str(save_error)


    def run(self,*,batch_item=False):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.restarting:
                raise RuntimeError("Simulation restarting")
            if self.bridge is None:
                raise RuntimeError("Start Simulation before running an experiment")
            if self.active_rates!=rates_of(self.settings):
                raise RuntimeError("Rates changed: restart Simulation to apply")
            if not batch_item and self.active_pipeline!=self.current_pipeline:
                raise RuntimeError("Estimator pipeline changed: restart Simulation to apply")
            if not self.attach and (self.proc is None or self.proc.poll() is not None):
                raise RuntimeError("Simulation not running")
            effective=dict(self.settings)
            effective["use_magnetometer"]=self.active_pipeline["nodes"]["magnetometer"]
            if self.bridge.node.settings["use_magnetometer"]!=effective["use_magnetometer"]:
                raise RuntimeError("Magnetometer mode changed: restart Simulation")
            return self.bridge.node.start(effective)

    def status(self):
        with self.lock:
            if (self.batch_status.get("state")=="running" and
                    self.batch_thread is not None and not self.batch_thread.is_alive()):
                self.batch_status.update({
                    "state":"failed","current":None,
                    "error":"The batch worker exited before reporting a terminal result.",
                })
            status=self.bridge.node.status() if self.bridge is not None else {
                "state":"idle","sim_time":0.0,"ready":False,"command":{"linear":0.0,"angular":0.0},
                "streams":{},"latest":{},"trajectory":{},"metrics":None,"settings":dict(self.settings),
                "command_topic":self.command_topic,"error":None,"elapsed":None,
            }
            gazebo_alive=self.attach or (self.proc is not None and self.proc.poll() is None)
            runtime_contract=runtime_status(
                self.proc,
                started_at=self.started_at,
                started_monotonic=self.started_monotonic,
                managed=not self.attach,
                checks={
                    "gazebo_server": {
                        "ready":gazebo_alive,
                        "message":"Waiting for the Odometry Lab Gazebo server.",
                    },
                    "odometry_bridge": {
                        "ready":self.bridge is not None and status.get("state") not in (None,"starting"),
                        "required":False,
                        "message":"Waiting for the odometry experiment bridge.",
                    },
                },
                error=self.error,
                log_ref=OUT/"gazebo.log",
                startup_timeout_s=45.0,
            )
            saved_yaml=self._saved_yaml_snapshot()
            saved_settings=saved_yaml["settings"] if saved_yaml is not None else None
            saved_pipeline=saved_yaml["pipeline"] if saved_yaml is not None else None
            published_yaml=self._published_yaml_snapshot()
            published_document=published_yaml["document"]
            pipeline_is_explicit="pipeline" in published_document
            published_match=(
                saved_settings is not None and
                pipeline_is_explicit and
                published_yaml["rates"]==rates_of(saved_settings) and
                published_yaml["pipeline"]==saved_pipeline
            )
            lab_yaml_matches=getattr(self,"_saved_yaml_matches_live",False)
            trajectory_status=status.get("trajectory") or {}
            reference_start=trajectory_status.get("alignment_time_s")
            if reference_start is None:
                reference_start=0.0
            status.update({
                "runtime_contract":runtime_contract,
                "settings":dict(self.settings),
                "reference_path":reference_path(
                    self.settings,start_time=reference_start
                ),
                "pipeline":deepcopy(self.current_pipeline),
                # Config definitions are small. Historical trajectories and
                # error series are fetched separately only when this revision changes.
                "pipeline_batch":{
                    "configs":deepcopy(self.pipeline_batch["configs"]),
                    "results":[],
                },
                "pipeline_batch_revision":self.batch_revision,
                "batch_run":{
                    key:value for key,value in self.batch_status.items()
                    if key!="results"
                },
                "active_pipeline":deepcopy(self.active_pipeline),
                "pipeline_changed":self.active_pipeline!=self.current_pipeline,
                "rates_changed":self.active_rates!=rates_of(self.settings) or
                     (self.bridge is not None and self.bridge.node.settings["use_magnetometer"]!=self.active_pipeline["nodes"]["magnetometer"]),
                "gazebo_gui":self.gui.status(),
                "logs":{"gazebo":lab_log_tail(OUT/"gazebo.log"),"gazebo_gui":lab_log_tail(self.gui.log_path)},
                "gazebo_alive":self.attach or
                    (self.proc is not None and self.proc.poll() is None),
                "gazebo_managed":not self.attach,
                "restarting":self.restarting,
                "published_match":published_match,
                "lab_yaml": {
                    "path":str(lab_yaml_path("odometry")),
                    "saved":saved_yaml is not None,
                    "matches_live":lab_yaml_matches,
                    "matches_motion":saved_settings==self.settings,
                    "matches_pipeline":saved_pipeline==self.current_pipeline,
                    "matches_batch":getattr(self,"_saved_batch_matches_live",False),
                },
                "mobility_lab_yaml": {
                    "path": str(lab_yaml_path("mobility")),
                    "saved": self.mobility_yaml_saved,
                    "note": "Live odometry simulator still uses PUBLISHED Mobility calibration until explicitly transferred and simulation restarted.",
                },
                "server_error":self.error,
                "motor_model":self.motor_model,
                "command_topic":self.command_topic,
            })
            return status

    def publish(self):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            if self.batch_thread is not None and self.batch_thread.is_alive():
                raise RuntimeError("Cannot publish rates while a simulation batch is running")
            if self.bridge is not None and self.bridge.node.state in ("pre","running"):
                raise RuntimeError("Cancel experiment before publishing")
            saved = read_lab_yaml("odometry")
            if saved is None:
                raise RuntimeError("Save Odometry Lab YAML before publishing")
            return publish_settings(validate(_settings_without_batch(saved)))

    def _write_result(self, result):
        recordings=OUT/"recordings"
        recordings.mkdir(parents=True,exist_ok=True)
        base=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        base+="_"+result["settings"]["profile"]
        folder=recordings/base
        suffix=1
        while folder.exists():
            folder=recordings/(base+f"_{suffix:02d}")
            suffix+=1
        staging=Path(tempfile.mkdtemp(prefix=".odometry_recording_",dir=recordings))
        snapshot=deepcopy(result)
        try:
            snapshot["run_metadata"]=run_metadata(
                "odometry","recording",folder.name,outcome="completed"
            )
            write_result(staging/"result.json",snapshot)
            for stream,rows in snapshot["data"].items():
                if rows:
                    (staging/(stream+".csv")).write_text(
                        csv_text(rows),encoding="utf-8"
                    )
            # The final recording becomes visible only after every file succeeds.
            os.replace(staging,folder)
        except Exception:
            shutil.rmtree(staging,ignore_errors=True)
            raise
        return {"saved":str(folder),"metrics":snapshot["metrics"]}

    def result(self):
        with self.lock:
            return (
                self.bridge.node.result()
                if self.bridge is not None else None
            ) or {}

    def abort_experiment(self):
        with self.lock:
            if self.bridge is not None:
                self.bridge.node.abort()
            return {"aborted":self.bridge is not None}

    def save(self):
        with self.lock:
            if getattr(self,"closing",False):
                raise RuntimeError("ODOMETRY backend is shutting down")
            result=self.bridge.node.result() if self.bridge is not None else None
            if not result:
                raise RuntimeError("No complete experiment to save")
            result=deepcopy(result)
            result["pipeline"]=deepcopy(self.active_pipeline)
            result["pipeline_config"]=deepcopy(self.active_pipeline_config)
            return self._write_result(result)

    def stop_simulation(self):
        with self.lock:
            if self.restarting:
                raise RuntimeError("Cannot stop Gazebo while a simulation restart is in progress")
            if self.batch_thread is not None and self.batch_thread.is_alive():
                raise RuntimeError(
                    "Cannot stop Gazebo while a configuration batch is running. "
                    "Use Cancel to abort the active configuration first."
                )
            self.stop_sim(close_bridge=True)
            return {"stopped":True}

    def close(self):
        # Block new launches first, then drain the batch before closing ROS.
        errors=[]
        with self.lock:
            self.closing=True
            worker=self.batch_thread
            active=worker is not None and worker.is_alive()
            if active and self.bridge is not None:
                try:
                    self.bridge.node.abort()
                except Exception as exc:
                    errors.append("ROS abort: "+str(exc))
            try:
                self.stop_sim(close_bridge=not active)
            except Exception as exc:
                errors.append(str(exc))
        if active:
            worker.join(timeout=8.0)
            with self.lock:
                if worker.is_alive():
                    errors.append("ODOMETRY batch worker did not stop during backend shutdown")
                else:
                    try:
                        self.stop_sim(close_bridge=True)
                    except Exception as exc:
                        errors.append(str(exc))
        if errors:
            self.error="; ".join(errors)
            raise RuntimeError("ODOMETRY backend shutdown incomplete: "+self.error)


