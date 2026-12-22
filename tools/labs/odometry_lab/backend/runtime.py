#!/usr/bin/env python3
"""Isolated SCROBOT Odometry Lab web control and CSV export."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime,timezone
import io
import json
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

from core import DEFAULTS, RATE_NAMES, validate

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
    load_rates, prepare_configurations, validated_rates,
)


def saved_settings():
    saved_yaml = read_lab_yaml("odometry")
    if saved_yaml is not None:
        return validate(saved_yaml)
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


def publish_settings(settings):
    """Back up and replace only the SIMULATION YAML, never hardware configs."""
    before=load_rates(PUBLISHED)
    after=rates_of(settings)
    if before==after:
        return {"changed":False,"path":str(PUBLISHED),"backup":None}
    BACKUPS.mkdir(parents=True,exist_ok=True)
    stamp=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    backup=BACKUPS/(stamp+".yaml")
    old=PUBLISHED.read_text(encoding="utf-8")
    with backup.open("x",encoding="utf-8") as f:
        f.write(old)
    doc={
        "schema_version":1,
        "rates":after,
    }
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
        os.replace(tmp,PUBLISHED)
    finally:
        tmp.unlink(missing_ok=True)
    if load_rates(PUBLISHED)!=after:
        raise RuntimeError("Publication failed verification")
    return {"changed":True,"path":str(PUBLISHED),"backup":str(backup)}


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
        self.settings=saved_settings()
        OUT.mkdir(parents=True,exist_ok=True)
        sim_share=Path(self.share("scrobot_simulation"))
        mobility=yaml.safe_load(
            (sim_share/"config/mobility_calibration.yaml").read_text(encoding="utf-8")
        )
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
        self.error=None
        self.active_rates=None
        if self.attach:
            self._ensure_bridge()
            self.active_rates=rates_of(self.settings)

    def _ensure_bridge(self):
        if self.bridge is None:
            from ros_adapter import RosBridge
            self.bridge=RosBridge(self.settings,self.command_topic)
        return self.bridge

    def start_simulation(self):
        if self.attach:
            raise RuntimeError("Cannot start a simulation in attach mode")
        if self.proc is not None and self.proc.poll() is None:
            return {"started":True,"already_running":True}
        self._ensure_bridge()
        return self.restart()

    def stop_sim(self, *, close_bridge=False):
        self.gui.close()
        if self.bridge is not None and close_bridge:
            try:
                self.bridge.node.abort()
            finally:
                self.bridge.close()
                self.bridge=None
        proc=self.proc
        self.proc=None
        if proc is not None:
            stop_process(proc, timeouts=(4, 2, 1))
        if self.log is not None:
            self.log.close()
            self.log=None
        if close_bridge:
            self.active_rates=None

    def restart(self):
        if self.attach:
            raise RuntimeError("Cannot restart an externally managed simulation")
        self._ensure_bridge()
        with self.lock:
            if self.restarting:
                raise RuntimeError("Restart in progress")
            self.restarting=True
            config=dict(self.settings)
        try:
            self._ensure_bridge().node.reset_for_restart()
            self.stop_sim(close_bridge=False)
            if not shutil.which("ros2"):
                raise RuntimeError("ROS 2 unavailable: source Jazzy and workspace install")
            controllers=(
                Path(self.share("scrobot_control"))/"config/controllers.yaml"
            )
            ekf=Path(self.share("scrobot_localization"))/"config/ekf.yaml"
            generated=prepare_configurations(
                rates_of(config),controllers,ekf
            )
            self.log=(OUT/"gazebo.log").open("ab")
            source = REPO / "src/scrobot_simulation/worlds/badminton_court.sdf"
            capped = cap_world(source, OUT / "rtf_world.sdf", read_speed("odometry"))
            cmd=[
                "ros2","launch","scrobot_simulation","odometry_lab.launch.py",
                "world:="+capped,
                "use_magnetometer:="+str(config["use_magnetometer"]).lower(),
                "imu_rate_hz:="+str(config["imu_hz"]),
                "magnetometer_rate_hz:="+str(config["magnetometer_hz"]),
                "ground_truth_rate_hz:="+str(config["ground_truth_hz"]),
                "controller_params:="+generated["controller_params"],
                "ekf_params:="+generated["ekf_params"],
            ]
            self.proc=subprocess.Popen(
                cmd,stdout=self.log,stderr=subprocess.STDOUT,
                start_new_session=True,env=lab_python_environment(REPO)
            )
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
            if self.bridge is not None and self.bridge.node.state in ("pre","running"):
                raise RuntimeError("Cancel experiment before changing parameters")
            self.settings=validate({**self.settings,**raw})
            persist(self.settings)
            return dict(self.settings)

    def save_lab_yaml(self):
        with self.lock:
            if self.bridge is not None and self.bridge.node.state in ("pre", "running"):
                raise RuntimeError("Cancel experiment before saving Odometry Lab YAML")
            path = save_lab_yaml("odometry", self.settings, validator=validate)
            return {"saved": str(path), "settings": dict(self.settings)}

    def run(self):
        with self.lock:
            if self.restarting:
                raise RuntimeError("Simulation restarting")
            if self.bridge is None:
                raise RuntimeError("Start Simulation before running an experiment")
            if self.active_rates!=rates_of(self.settings):
                raise RuntimeError("Rates changed: restart Simulation to apply")
            if not self.attach and (self.proc is None or self.proc.poll() is not None):
                raise RuntimeError("Simulation not running")
            if self.bridge.node.settings["use_magnetometer"]!=self.settings["use_magnetometer"]:
                raise RuntimeError("Magnetometer mode changed: restart Simulation")
            return self.bridge.node.start(self.settings)

    def status(self):
        with self.lock:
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
            status.update({
                "runtime_contract":runtime_contract,
                "settings":dict(self.settings),
                "rates_changed":self.active_rates!=rates_of(self.settings) or
                     (self.bridge is not None and self.bridge.node.settings["use_magnetometer"]!=self.settings["use_magnetometer"]),
                "gazebo_gui":self.gui.status(),
                "logs":{"gazebo":lab_log_tail(OUT/"gazebo.log"),"gazebo_gui":lab_log_tail(self.gui.log_path)},
                "gazebo_alive":self.attach or
                    (self.proc is not None and self.proc.poll() is None),
                "gazebo_managed":not self.attach,
                "restarting":self.restarting,
                "published_match":(
                    read_lab_yaml("odometry") is not None and
                    load_rates(PUBLISHED)==rates_of(validate(read_lab_yaml("odometry")))
                ),
                "lab_yaml": {
                    "path": str(lab_yaml_path("odometry")),
                    "saved": read_lab_yaml("odometry") is not None,
                    "matches_live": read_lab_yaml("odometry") == self.settings,
                },
                "mobility_lab_yaml": {
                    "path": str(lab_yaml_path("mobility")),
                    "saved": read_lab_yaml("mobility") is not None,
                    "note": "Live odometry simulator still uses PUBLISHED Mobility calibration until explicitly transferred and simulation restarted.",
                },
                "server_error":self.error,
                "motor_model":self.motor_model,
                "command_topic":self.command_topic,
            })
            return status

    def publish(self):
        with self.lock:
            if self.bridge is not None and self.bridge.node.state in ("pre","running"):
                raise RuntimeError("Cancel experiment before publishing")
            saved = read_lab_yaml("odometry")
            if saved is None:
                raise RuntimeError("Save Odometry Lab YAML before publishing")
            return publish_settings(validate(saved))

    def save(self):
        result=self.bridge.node.result() if self.bridge is not None else None
        if not result:
            raise RuntimeError("No complete experiment to save")
        folder=OUT/"recordings"/(
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            +"_"+result["settings"]["profile"]
        )
        folder.mkdir(parents=True,exist_ok=False)
        result["run_metadata"] = run_metadata("odometry", "recording", folder.name, outcome="completed")
        write_result(folder/"result.json", result)
        for stream,rows in result["data"].items():
            if rows:
                (folder/(stream+".csv")).write_text(csv_text(rows))
        return {"saved":str(folder),
                "metrics":result["metrics"]}

    def stop_simulation(self):
        self.stop_sim(close_bridge=True)
        return {"stopped":True}

    def close(self):
        self.stop_sim(close_bridge=True)


