#!/usr/bin/env python3
"""SCROBOT Nav2 path-planning laboratory: local-only experiment orchestration."""
import argparse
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
import uuid
import webbrowser
from copy import deepcopy
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import yaml
from planning.core import PLANNERS, lattice_filepath, migrate_saved_config, nav2_params, validate
from planning.map_builder import write_court_map
from planning.history_store import (list_runs as saved_runs,
                                    delete_run as remove_run,
                                    delete_all as remove_all_runs)
from tracking.service import TrackingService
from integration.service import IntegrationService
from planning.publish import (production_status as read_production_planners,
                              publish as write_production_planners)
from planning.scene import load_scene, save_scene, validate_scene, SCENE_PATH
from planning.calibration import (load_inputs, build_world,
                         inputs_fingerprint, saved_summary)

try: import psutil
except ImportError: psutil=None

HERE=Path(__file__).resolve().parent
LAB=HERE.parent
REPO=HERE.parents[2]
sys.path.insert(0,str(REPO/"tools"))
from shared.browser_assets import browser_asset
from shared.process_metrics import ProcessSampler
from shared.gpu_metrics import GPUSampler
from shared.lab_ui import GazeboGUI
from shared.processes import is_running as running, interrupt_process as interrupt
from shared.log_text import clean as clean_log
from shared.sim_speed import get as read_speed, save as save_speed, cap_world
from shared.lab_configs import (path_for as lab_yaml_path, read as read_lab_yaml,
                                save as save_lab_yaml)
CONFIG=lab_yaml_path("nav2")
TEMPLATE=LAB/"config"/"lab.yaml"
WEB=HERE/"web"
LAUNCH=HERE/"launch"/"planning.launch.py"
RVIZ=HERE/"config"/"planning.rviz"
WORLD=REPO/"src"/"scrobot_simulation"/"worlds"/"badminton_court.sdf"
LANDMARKS=REPO/"src"/"scrobot_localization"/"config"/"court_landmarks.yaml"
PRODUCTION_NAV2=REPO/"src"/"scrobot_navigation"/"config"/"nav2_params.yaml"
PRODUCTION_PERCEPTION=REPO/"src"/"scrobot_perception"/"config"/"perception.yaml"


def status_file(path):
    try: return json.loads(path.read_text())
    except (ValueError,FileNotFoundError):return None


# Shared browser-log sanitization.
def sanitize_log(text):
    return clean_log(text)


def log_tail(path,limit=6000):
    if not path or not path.exists():return ""
    with path.open("rb") as f:
        f.seek(max(0,path.stat().st_size-limit*2))
        return sanitize_log(f.read().decode("utf-8","replace"))[-limit:]




def preflight(env):
    if not shutil.which("ros2") or not shutil.which("gz"):
        raise RuntimeError("Source ROS 2 Jazzy and Gazebo before starting Nav2 Lab")
    result=subprocess.run(["ros2","pkg","list"],env=env,capture_output=True,
                          text=True,timeout=15,check=False)
    if result.returncode:
        raise RuntimeError("Could not list ROS packages: "+result.stderr[-600:])
    installed=set(result.stdout.splitlines())
    required={"nav2_map_server","nav2_planner","nav2_navfn_planner",
              "nav2_smac_planner","nav2_theta_star_planner",
              "nav2_lifecycle_manager","ros_gz_sim","scrobot_simulation",
              "tf2_ros",
              "ros_gz_bridge"}
    missing=sorted(required-installed)
    if missing:
        raise RuntimeError("Missing ROS packages: "+", ".join(missing))
    if not Path(lattice_filepath()).is_file():
        raise RuntimeError("Missing Nav2 differential-drive lattice primitives: "+lattice_filepath())
    graph=subprocess.run(["ros2","topic","list"],env=env,capture_output=True,
                         text=True,timeout=10,check=False)
    if graph.returncode:
        raise RuntimeError("ROS topic discovery failed")
    collision=set(graph.stdout.splitlines()) & {
        "/clock","/joint_states","/diff_drive_controller/odom","/map"}
    if collision:
        raise RuntimeError("Lab ROS_DOMAIN_ID already has active robot/map: "+str(sorted(collision)))


class Service:
    def __init__(self,config=CONFIG):
        self.config_path=Path(config)
        self.lock=threading.RLock()
        self.stack=None
        self.rviz=None
        self.gui=None
        self.trial=None
        self.trial_mode=None
        self.active_dir=None
        self.env=None
        self.run_dir=None
        self.stack_log=None
        self.run_log=None
        self.loaded_config=None
        self.loaded_inputs=None
        previous=self.config()["planning"]["start"]
        self.scene=load_scene(default={"robot":previous,"obstacles":[]})
        self.goal=deepcopy(self.config()["planning"]["goal"])
        self.scene_revision=0
        self.obstacle_revision=0
        self.epochs=[0.0]*len(self.scene["obstacles"])
        self._pose_file=None
        self.process_sampler=ProcessSampler(psutil,interval_s=1.5)
        self.gpu_sampler=GPUSampler(interval_s=2.0)

    def _sim_time(self):
        state=status_file(self.active_dir/"map_status.json") if self.active_dir else None
        return float((state or {}).get("sim_time_s") or 0.)

    def _write_pose_file(self):
        if self._pose_file is None:return
        data={"robot":self.scene["robot"],"goal":self.goal,
              "obstacles":self.scene["obstacles"],"epochs":self.epochs,
              "revision":self.scene_revision,"obstacle_revision":self.obstacle_revision}
        temp=self._pose_file.with_suffix(".tmp")
        temp.write_text(json.dumps(data))
        temp.replace(self._pose_file)

    def _scene_changed(self, obstacles=False):
        self.scene_revision+=1
        if obstacles:self.obstacle_revision+=1
        self._write_pose_file()
        if self.active_dir and running(self.stack):
            for file in (self.active_dir/"paths").glob("*.json"):file.unlink(missing_ok=True)

    def _require_editable(self):
        if running(self.trial) and self.trial_mode!="live":
            raise RuntimeError("Finish or cancel the single benchmark before editing")

    def scene_status(self):
        return {"scene":deepcopy(self.scene),"goal":deepcopy(self.goal),
                "revision":self.scene_revision,"path":str(SCENE_PATH),
                "saved":SCENE_PATH.exists(),"restart_required":False}

    def set_poses(self,body):
        with self.lock:
            proposed=deepcopy(self.scene)
            proposed["robot"]=body.get("robot")
            proposed=validate_scene(proposed,check_overlap=False)
            cfg=self.config()
            cfg["planning"]["start"]=proposed["robot"]
            cfg["planning"]["goal"]=body.get("goal")
            validate(cfg)
            goal=deepcopy(cfg["planning"]["goal"])
            if proposed!=self.scene or goal!=self.goal:
                self._require_editable()
                self.scene=proposed
                self.goal=goal
                self._scene_changed()
            return self.scene_status()

    def save_scene(self,body):
        with self.lock:
            self.scene=save_scene(self.scene)
            return self.scene_status()

    def load_scene(self):
        with self.lock:
            self._require_editable()
            if not SCENE_PATH.exists():raise FileNotFoundError("No saved scene YAML")
            self.scene=load_scene(default=self.scene)
            self.epochs=[self._sim_time()]*len(self.scene["obstacles"])
            self._scene_changed(obstacles=True)
            return self.scene_status()

    def config(self):
        # Nav2 owns an independently saved YAML under tools/configs/labs/.
        # Until first Save, use its bundled template rather than production.
        if self.config_path == CONFIG:
            data=read_lab_yaml("nav2")
            if data is None:
                data=yaml.safe_load(TEMPLATE.read_text())
        else:
            data=yaml.safe_load(self.config_path.read_text())
        return validate(migrate_saved_config(data))

    def calibration_status(self):
        current=load_inputs()
        response=saved_summary(current)
        response["restart_required"]=(
            running(self.stack) and self.loaded_inputs is not None and
            inputs_fingerprint(current)!=inputs_fingerprint(self.loaded_inputs)
        )
        response["calibration_snapshot_file"]=(
            str(self.active_dir/"calibration_snapshot.yaml")
            if running(self.stack) and self.active_dir else None
        )
        return response

    def env_for(self,cfg):
        env=os.environ.copy()
        domain=int(cfg["simulation"]["ros_domain_id"])
        env["ROS_DOMAIN_ID"]=str(domain)
        env["GZ_PARTITION"]=f"scrobot_nav2_lab_{domain}"
        return env

    def save(self,payload):
        if not isinstance(payload,dict):
            raise ValueError("Expected configuration object")
        with self.lock:
            cfg=deepcopy(self.config())
            values=payload.get("planning",{})
            if not isinstance(values,dict):
                raise ValueError("planning must be an object")
            for key in ("planner","timeout_s","depth_obstacles","resolution_m"):
                if key in values:cfg["planning"][key]=values[key]
            for section in ("start","goal"):
                if section in values:
                    if not isinstance(values[section],dict):
                        raise ValueError(section+" must be an object")
                    for coord in ("x","y","yaw_deg"):
                        if coord in values[section]:
                            cfg["planning"][section][coord]=values[section][coord]
            cfg["planning"]["start"]=deepcopy(self.scene["robot"])
            cfg["planning"]["depth_obstacles"]=False
            validate(cfg)
            if cfg["planning"]["goal"]!=self.goal:
                self._require_editable()
                self.goal=deepcopy(cfg["planning"]["goal"])
                self._scene_changed()
            if self.config_path == CONFIG:
                save_lab_yaml("nav2",cfg,validator=validate)
            else:
                tmp=self.config_path.with_suffix(".tmp")
                tmp.write_text(yaml.safe_dump(cfg,sort_keys=False))
                tmp.replace(self.config_path)
            return cfg

    def production_planners(self):
        with self.lock:
            return read_production_planners(PRODUCTION_NAV2)

    def publish_planners(self,body):
        if body.get("confirm") is not True:
            raise ValueError("Confirm before publishing planners to main simulation")
        with self.lock:
            return write_production_planners(
                PRODUCTION_NAV2,body.get("enabled"),body.get("default"),
                body.get("expected_sha256"),
                self.root()/"_planner_publish_backups")

    def root(self):
        return Path(self.config()["experiment"]["run_root"]).expanduser()

    def stack_start(self):
        with self.lock:
            if running(self.stack):raise RuntimeError("Lab simulation is already running")
            if running(self.trial):raise RuntimeError("Stop planner trial before restarting")
            cfg=self.config()
            loaded_scene=validate_scene(self.scene,check_overlap=False)
            cfg["planning"]["start"]=deepcopy(loaded_scene["robot"])
            cfg["planning"]["goal"]=deepcopy(self.goal)
            cfg["planning"]["depth_obstacles"]=False
            calibration=load_inputs()
            self.env=self.env_for(cfg)
            preflight(self.env)
            root=self.root()
            root.mkdir(parents=True,exist_ok=True)
            self.active_dir=root/"_planning_active"
            self.active_dir.mkdir(parents=True,exist_ok=True)
            (self.active_dir/"map_status.json").unlink(missing_ok=True)
            pose_file=self.active_dir/"pose_display.json"
            self._pose_file=pose_file
            self.epochs=[0.0]*len(loaded_scene["obstacles"])
            self._write_pose_file()
            # Build world + ROS overrides from validated saved owner YAMLs.
            # These are frozen for the entire Gazebo session.
            scene=build_world(calibration,self.active_dir)
            actual_cap=read_speed("nav2")
            cap_world(scene["world_path"],scene["world_path"],actual_cap)
            cfg["simulation"]["max_rtf"]=actual_cap
            self.process_sampler.reset()
            self.loaded_config=deepcopy(cfg)
            self.loaded_inputs=calibration
            (self.active_dir/"calibration_snapshot.yaml").write_text(
                yaml.safe_dump(calibration,sort_keys=False))
            resource=scene["tag_resource_dir"]
            old_resource=self.env.get("GZ_SIM_RESOURCE_PATH","")
            self.env["GZ_SIM_RESOURCE_PATH"]=(
                resource+(os.pathsep+old_resource if old_resource else "")
            )
            map_path,geometry=write_court_map(
                scene["world_path"],scene["landmarks_path"],
                self.active_dir/"static_map",cfg["planning"]["resolution_m"])
            generated=nav2_params(yaml.safe_load(PRODUCTION_NAV2.read_text()),
                                  cfg,map_path,geometry)
            params=self.active_dir/"nav2_planning.yaml"
            params.write_text(yaml.safe_dump(generated,sort_keys=False))
            (self.active_dir/"config_snapshot.yaml").write_text(
                yaml.safe_dump(cfg,sort_keys=False))
            cache=self.active_dir/"paths"
            cache.mkdir(exist_ok=True)
            for f in cache.glob("*.json"):f.unlink()
            self.stack_log=self.active_dir/"stack.log"
            self.gui = GazeboGUI(self.active_dir/"gazebo_gui.log", env=self.env, cwd=REPO)
            launch_values={"pose_file":str(self._pose_file),
                           "map_status_file":str(self.active_dir/"map_status.json"),
                           "world":scene["world_path"]}
            args=["ros2","launch",str(LAUNCH),
                  "nav2_params_file:="+str(params),
                  "path_cache:="+str(cache)]
            args.extend(f"{key}:={value}" for key,value in launch_values.items())
            with self.stack_log.open("w") as log:
                self.stack=subprocess.Popen(args,env=self.env,cwd=REPO,
                  stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            self.run_dir=None
            return self.status()

    def trial_start(self, options=None):
        opts=options or {}
        mode=opts.get('mode','single')
        if mode not in ('single','live'):
            raise ValueError('Planning mode must be single or live')
        interval=opts.get('interval_s',2.0)
        if type(interval) not in (float,int) or not math.isfinite(interval) or not .5<=interval<=10.:
            raise ValueError('Live interval must be 0.5–10 seconds')
        with self.lock:
            if not running(self.stack):raise RuntimeError("Start simulation first")
            if running(self.trial):raise RuntimeError("Planner benchmark already running")
            cfg=self.config()
            # The run's RTF is the APPLIED cap from this Gazebo session,
            # not a newly saved slider value awaiting a simulation restart.
            cfg["simulation"]["max_rtf"]=self.loaded_config["simulation"]["max_rtf"]
            cfg["planning"]["start"]=deepcopy(self.scene["robot"])
            cfg["planning"]["goal"]=deepcopy(self.goal)
            cfg["planning"]["depth_obstacles"]=False
            if inputs_fingerprint(load_inputs()) != inputs_fingerprint(self.loaded_inputs):
                raise RuntimeError(
                    "Another lab's saved calibration changed since Nav2 launch. "
                    "Restart this lab to apply it before benchmarking.")
            if (cfg["planning"]["depth_obstacles"]!=self.loaded_config["planning"]["depth_obstacles"]
                or cfg["planning"]["resolution_m"]!=self.loaded_config["planning"]["resolution_m"]):
                raise RuntimeError("Costmap settings changed. Restart simulation to apply them.")
            root=self.root()
            self.run_dir=root/(datetime.now().strftime("%Y%m%d_%H%M%S")+
                               "_planning_"+uuid.uuid4().hex[:5])
            self.run_dir.mkdir()
            (self.run_dir/"config_snapshot.yaml").write_text(yaml.safe_dump(cfg,sort_keys=False))
            shutil.copyfile(self.active_dir/"nav2_planning.yaml",
                            self.run_dir/"nav2_params_snapshot.yaml")
            shutil.copyfile(self.active_dir/"calibration_snapshot.yaml",
                            self.run_dir/"calibration_snapshot.yaml")
            (self.run_dir/"scene_snapshot.yaml").write_text(
                yaml.safe_dump(validate_scene(self.scene,check_overlap=False),sort_keys=False))
            for file in (self.active_dir/"paths").glob("*.json"):file.unlink(missing_ok=True)
            self.run_log=self.run_dir/"trial.log"
            pid=self.planner_pid()
            cmd=[sys.executable,str(HERE/"runner.py"),
                 "--config",str(self.run_dir/"config_snapshot.yaml"),
                 "--output",str(self.run_dir),
                 "--cache",str(self.active_dir/"paths"),"--scene-file",str(self._pose_file),
                 "--map-status",str(self.active_dir/"map_status.json")]
            if pid:cmd+=["--planner-pid",str(pid)]
            if mode=="live":cmd+=["--live-interval-s",str(interval)]
            self.trial_mode=mode
            with self.run_log.open("w") as log:
                self.trial=subprocess.Popen(cmd,env=self.env,cwd=HERE,
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            return self.status()

    def planner_pid(self):
        if not psutil or not running(self.stack):return None
        try:
            root=psutil.Process(self.stack.pid)
            for p in root.children(recursive=True):
                command=" ".join(p.cmdline())
                if ("planner_server" in command and
                    ("nav2_planner" in command or "/planner_server" in command)):
                    return p.pid
        except (psutil.NoSuchProcess,psutil.AccessDenied):
            pass
        return None

    def abort_trial(self):
        with self.lock:
            interrupt(self.trial)
            return self.status()

    def add_obstacle(self,body):
        with self.lock:
            self._require_editable()
            candidate=deepcopy(self.scene)
            candidate["obstacles"].append(body.get("obstacle"))
            self.scene=validate_scene(candidate,check_overlap=False)
            self.epochs.append(self._sim_time())
            self._scene_changed(obstacles=True)
            return self.scene_status()

    def remove_obstacle(self,body):
        with self.lock:
            self._require_editable()
            index=body.get("index")
            if type(index) is not int or not 0<=index<len(self.scene["obstacles"]):
                raise ValueError("Select a valid obstacle index")
            self.scene["obstacles"].pop(index)
            self.epochs.pop(index)
            self._scene_changed(obstacles=True)
            return self.scene_status()

    def clear_obstacles(self):
        with self.lock:
            self._require_editable()
            self.scene["obstacles"]=[]
            self.epochs=[]
            self._scene_changed(obstacles=True)
            return self.scene_status()

    def open_gui(self):
        with self.lock:
            if not running(self.stack):
                raise RuntimeError("Start simulation before opening Gazebo GUI")
            if self.gui is None:
                raise RuntimeError("Gazebo GUI helper not initialized")
            self.gui.open()
            return self.status()

    def close_gui(self):
        with self.lock:
            if self.gui:
                self.gui.close()
            return self.status()

    def open_rviz(self):
        with self.lock:
            if not running(self.stack):raise RuntimeError("Start simulation first")
            if running(self.rviz):return self.status()
            with (self.active_dir/"rviz.log").open("w") as log:
                self.rviz=subprocess.Popen(["rviz2","-d",str(RVIZ),
                    "--ros-args","-p","use_sim_time:=true"],
                    env=self.env,cwd=REPO,stdout=log,stderr=subprocess.STDOUT,
                    start_new_session=True)
            return self.status()

    def close_rviz(self):
        with self.lock:
            interrupt(self.rviz)
            return self.status()

    def stop(self):
        with self.lock:
            interrupt(self.trial)
            if running(self.trial):
                try:self.trial.wait(timeout=5)
                except subprocess.TimeoutExpired:interrupt(self.trial,signal.SIGTERM)
            interrupt(self.rviz)
            if self.gui:
                self.gui.close()
            interrupt(self.stack)
            if running(self.stack):
                try:
                    self.stack.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    interrupt(self.stack,signal.SIGTERM)
                    try:self.stack.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        interrupt(self.stack,signal.SIGKILL)
                        self.stack.wait(timeout=3)
            self.loaded_config=None
            self.loaded_inputs=None
            self._pose_file=None
            self.process_sampler.reset()
            return self.status()

    def status(self):
        with self.lock:
            summary=status_file(self.run_dir/"summary.json") if self.run_dir else None
            outputs=[]
            if summary:
                outputs=[{"planner":name,**item}
                         for name,item in summary.get("results",{}).items()]
            return {
                "stack_running":running(self.stack),
                "stack_exit_code":self.stack.poll() if self.stack else None,
                "rviz_running":running(self.rviz),
                "gazebo_gui":self.gui.status() if self.gui else {"running":False},
                "gui_log":log_tail(self.gui.log_path) if self.gui else "",
                "rviz_log":log_tail(self.active_dir/"rviz.log") if self.active_dir else "",
                "trial_running":running(self.trial),
                "trial_mode":self.trial_mode if running(self.trial) else None,
                "trial_exit_code":self.trial.poll() if self.trial else None,
                "run_name":self.run_dir.name if self.run_dir else None,
                "summary":summary,"results":outputs,
                "obstacles":deepcopy(self.scene["obstacles"]),
                "scene":deepcopy(self.scene),
                "scene_yaml":str(SCENE_PATH),
                "scene_saved":SCENE_PATH.exists(),
                "scene_restart_required":False,
                "map_status":status_file(self.active_dir/"map_status.json")
                    if running(self.stack) and self.active_dir else None,
                "process_resources":self.process_sampler.sample(
                    self.stack.pid if running(self.stack) else None,
                    self.rviz.pid if running(self.rviz) else None),
                "gpu_resources":self.gpu_sampler.sample(),
                "moving_obstacle_error":"",
                "scene_revision":self.scene_revision,
                "stack_log":log_tail(self.stack_log),
                "trial_log":log_tail(self.run_log),
                "domain":self.config()["simulation"]["ros_domain_id"],
                "calibration":saved_summary(self.loaded_inputs)
                    if self.loaded_inputs is not None else None,
                "loaded_depth":self.loaded_config["planning"]["depth_obstacles"]
                    if running(self.stack) and self.loaded_config else None,
                "applied_max_rtf":self.loaded_config["simulation"].get("max_rtf")
                    if running(self.stack) and self.loaded_config else None,
            }

    def history(self):
        with self.lock:
            output=[]
            for folder in saved_runs(self.root())[:25]:
                info=status_file(folder/"summary.json")
                if info:output.append({"name":folder.name,"summary":info})
            return output

    def delete_history(self,body):
        with self.lock:
            if running(self.trial):
                raise RuntimeError("Stop the current planner run before deleting history")
            name=body.get("name")
            deleted=remove_run(self.root(),name)
            if self.run_dir is not None and self.run_dir.name==deleted:
                self.run_dir=None
                self.run_log=None
            return {"deleted":[deleted],"remaining":len(saved_runs(self.root()))}

    def clear_history(self,body):
        with self.lock:
            if body.get("confirm") is not True:
                raise ValueError("Explicit confirmation required to delete all history")
            if running(self.trial):
                raise RuntimeError("Stop the current planner run before clearing history")
            deleted=remove_all_runs(self.root())
            if self.run_dir is not None and self.run_dir.name in deleted:
                self.run_dir=None
                self.run_log=None
            return {"deleted":deleted,"remaining":len(saved_runs(self.root()))}


class Handler(BaseHTTPRequestHandler):
    service=None
    tracking=None
    integration=None

    def shared_speed_status(self):
        """One saved speed cap; each tab reports its own applied world cap."""
        saved = read_speed("nav2")
        planner_applied = (
            self.service.loaded_config.get("simulation", {}).get("max_rtf")
            if running(self.service.stack) and self.service.loaded_config
            else None)
        tracker_applied = (
            self.tracking.applied_rtf if running(self.tracking.stack) else None)
        integration = getattr(self, "integration", None)
        integration_applied = (integration.applied_rtf
                               if integration is not None and running(integration.stack)
                               else None)
        applied = {"planner": planner_applied, "tracker": tracker_applied,
                   "integration": integration_applied}
        return {
            "max_rtf": saved,
            "applied": applied,
            "restart_required": {
                name: value is not None and abs(value - saved) > 1e-6
                for name, value in applied.items()
            },
            "note": (
                "Planner, Tracker and Integration share the saved Gazebo RTF cap. "
                "Each running simulation keeps its launch-time cap until "
                "that tab's simulator is restarted. ROS simulated-Hz targets "
                "and production calibration remain unchanged."
            ),
        }

    def save_shared_speed(self, body):
        if set(body) != {"max_rtf"}:
            raise ValueError("Set only max_rtf")
        save_speed("nav2", body["max_rtf"])
        return self.shared_speed_status()

    def json_reply(self,data,code=200):
        body=json.dumps(data).encode()
        try:
            self.send_response(code)
            self.send_header("Content-Type","application/json; charset=utf-8")
            self.send_header("Cache-Control","no-store")
            self.send_header("X-Content-Type-Options","nosniff")
            self.send_header("Content-Length",str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            self.close_connection = True

    def do_GET(self):
        path=urlparse(self.path).path
        try:
            if path=="/api/integration/config":return self.json_reply(self.integration.config())
            if path=="/api/integration/tracker":return self.json_reply(self.integration.tracker_profile())
            if path=="/api/integration/results":
                batch=parse_qs(urlparse(self.path).query).get("batch",[])
                if len(batch)>1:return self.json_reply({"error":"One batch ID required"},400)
                return self.json_reply(self.integration.results(batch[0] if batch else None))
            if path=="/api/integration/trace":
                names=parse_qs(urlparse(self.path).query).get("name",[])
                if len(names)!=1:return self.json_reply({"error":"One run name required"},400)
                return self.json_reply(self.integration.trace(names[0]))
            if path=="/api/integration/status":return self.json_reply(self.integration.status())
            if path=="/api/tracker/config":return self.json_reply(self.tracking.config())
            if path=="/api/tracker/defaults":return self.json_reply(self.tracking.defaults())
            if path=="/api/tracker/physical-limits":return self.json_reply(self.tracking.physical_limits())
            if path=="/api/tracker/status":return self.json_reply(self.tracking.status())
            if path=="/api/tracker/history":return self.json_reply(self.tracking.history())
            if path=="/api/tracker/history/trace":
                names=parse_qs(urlparse(self.path).query).get("name",[])
                if len(names)!=1:
                    return self.json_reply({"error":"One experiment name is required"},400)
                try:
                    trace=self.tracking.history_trace(names[0])
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(trace)
            if path=="/api/tracker/history/comparison":
                query=parse_qs(urlparse(self.path).query)
                names=query.get("name",[])
                tolerance=query.get("tolerance_m",["0.05"])
                try:
                    if len(tolerance)!=1:
                        raise ValueError("Exactly one convergence tolerance is required")
                    compared=self.tracking.history_comparison(
                        names,float(tolerance[0]))
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(compared)
            if path=="/api/tracker/history/batch-performance":
                query=parse_qs(urlparse(self.path).query)
                batches=query.get("batch",[])
                tolerance=query.get("tolerance_m",["0.05"])
                try:
                    if len(batches)!=1 or len(tolerance)!=1:
                        raise ValueError("One batch ID and tolerance are required")
                    result=self.tracking.batch_performance(batches[0],float(tolerance[0]))
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(result)
            if path=="/api/tracker/history/timeline":
                names=parse_qs(urlparse(self.path).query).get("name",[])
                if len(names)!=1:
                    return self.json_reply({"error":"One experiment name is required"},400)
                try:
                    timeline=self.tracking.history_timeline(names[0])
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(timeline)
            if path=="/api/tracker/speed":return self.json_reply(self.tracking.sim_speed())
            if path=="/api/sim-speed":return self.json_reply(self.shared_speed_status())
            if path=="/api/config":return self.json_reply(self.service.config())
            if path=="/api/planners/production":return self.json_reply(self.service.production_planners())
            if path=="/api/scene":return self.json_reply(self.service.scene_status())
            if path=="/api/calibration":return self.json_reply(
                self.service.calibration_status())
            if path=="/api/status":return self.json_reply(self.service.status())
            if path=="/api/history":return self.json_reply(self.service.history())
            asset=browser_asset(path,nav2=True)
            if asset:
                source,mime=asset
                body=source.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type",mime)
                self.send_header("Cache-Control","no-store")
                self.send_header("X-Content-Type-Options","nosniff")
                self.send_header("Content-Length",str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path=="/lab-rtf.js":
                body=(LAB/"shared"/"rtf_control.js").read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "application/javascript; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            integration_file={"/integration":"index.html",
                              "/integration/":"index.html",
                              "/integration/index.html":"index.html",
                              "/integration/app.js":"app.js",
                              "/integration/style.css":"style.css"}.get(path)
            if integration_file:
                body=(HERE.parent/"integration"/"web"/integration_file).read_bytes()
                mime={"html":"text/html","js":"application/javascript",
                      "css":"text/css"}[integration_file.split(".")[-1]]
                self.send_response(200)
                self.send_header("Content-Type",mime+"; charset=utf-8")
                self.send_header("Cache-Control","no-store")
                self.send_header("Content-Length",str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            tracker_file={"/tracker":"index.html","/tracker/":"index.html",
                          "/tracker/index.html":"index.html",
                          "/tracker/app.js":"app.js",
                          "/tracker/plotly-basic-3.1.0.min.js":"plotly-basic-3.1.0.min.js",
                          "/tracker/chart_scales.js":"chart_scales.js",
                          "/tracker/timeline_geometry.js":"timeline_geometry.js",
                          "/tracker/math_formulas.js":"math_formulas.js",
                          "/tracker/style.css":"style.css"}.get(path)
            if tracker_file:
                body=(HERE.parent/"tracking"/"web"/tracker_file).read_bytes()
                mime={"html":"text/html","js":"application/javascript",
                      "css":"text/css"}[tracker_file.split(".")[-1]]
                self.send_response(200)
                self.send_header("Content-Type",mime+"; charset=utf-8")
                self.send_header("Cache-Control","no-store")
                self.send_header("Content-Length",str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            filename={"/":"index.html","/index.html":"index.html",
                      "/app.js":"app.js","/style.css":"style.css"}.get(path)
            if not filename:return self.json_reply({"error":"Not found"},404)
            body=(WEB/filename).read_bytes()
            mime={"html":"text/html","js":"application/javascript",
                  "css":"text/css"}[filename.split(".")[-1]]
            self.send_response(200)
            self.send_header("Content-Type",mime+"; charset=utf-8")
            self.send_header("Cache-Control","no-store")
            self.send_header("Content-Length",str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            self.close_connection = True
        except Exception as exc:self.json_reply({"error":str(exc)},500)

    def do_POST(self):
        path=urlparse(self.path).path
        mapping={
            "/api/integration/save":lambda x:self.integration.save(x),
            "/api/integration/start":lambda x:self.integration.start(x),
            "/api/integration/reset":lambda x:self.integration.reset(x),
            "/api/integration/run":lambda x:self.integration.run(x),
            "/api/integration/abort":lambda x:self.integration.abort(),
            "/api/integration/stop":lambda x:self.integration.stop(),
            "/api/integration/history/delete_batch":lambda x:self.integration.delete_batch(x),
            "/api/integration/gazebo/open":lambda x:self.integration.open_gui(),
            "/api/integration/gazebo/close":lambda x:self.integration.close_gui(),
            "/api/integration/rviz/open":lambda x:self.integration.open_rviz(),
            "/api/integration/rviz/close":lambda x:self.integration.close_rviz(),
            "/api/tracker/save":lambda x:{"settings":self.tracking.save(x)},
            "/api/tracker/publish":lambda x:self.tracking.publish_controller(x),
            "/api/tracker/preview":lambda x:self.tracking.preview(x),
            "/api/tracker/speed":lambda x:self.tracking.set_speed(x["max_rtf"]),
            "/api/tracker/start":lambda x:self.tracking.start(x),
            "/api/tracker/reset":lambda x:self.tracking.reset(x),
            "/api/tracker/run":lambda x:self.tracking.run(x),
            "/api/tracker/abort":lambda x:self.tracking.abort(),
            "/api/tracker/stop":lambda x:self.tracking.stop(),
            "/api/tracker/rviz/open":lambda x:self.tracking.open_rviz(),
            "/api/tracker/rviz/close":lambda x:self.tracking.close_rviz(),
            "/api/tracker/gazebo/open":lambda x:self.tracking.open_gui(),
            "/api/tracker/gazebo/close":lambda x:self.tracking.close_gui(),
            "/api/tracker/history/delete":lambda x:self.tracking.delete(x),
            "/api/tracker/history/delete_batch":lambda x:self.tracking.delete_batch(x),
            "/api/tracker/history/clear":lambda x:self.tracking.clear_history(x),
            "/api/sim-speed":lambda x:self.save_shared_speed(x),
            "/api/save":lambda x:{"config":self.service.save(x)},
            "/api/planners/publish":lambda x:self.service.publish_planners(x),
            "/api/scene/save":lambda x:self.service.save_scene(x),
            "/api/scene/load":lambda x:self.service.load_scene(),
            "/api/scene/poses":lambda x:self.service.set_poses(x),
            "/api/start":lambda x:self.service.stack_start(),
            "/api/stop":lambda x:self.service.stop(),
            "/api/plan":lambda x:self.service.trial_start(x),
            "/api/cancel":lambda x:self.service.abort_trial(),
            "/api/history/delete":lambda x:self.service.delete_history(x),
            "/api/history/clear":lambda x:self.service.clear_history(x),
            "/api/gazebo-gui/open":lambda x:self.service.open_gui(),
            "/api/gazebo-gui/close":lambda x:self.service.close_gui(),
            "/api/rviz/open":lambda x:self.service.open_rviz(),
            "/api/rviz/close":lambda x:self.service.close_rviz(),
            "/api/obstacles/add":lambda x:self.service.add_obstacle(x),
            "/api/obstacles/remove":lambda x:self.service.remove_obstacle(x),
            "/api/obstacles/clear":lambda x:self.service.clear_obstacles(),
        }
        if path not in mapping:return self.json_reply({"error":"Not found"},404)
        origin=self.headers.get("Origin","")
        if origin and urlparse(origin).hostname not in ("localhost","127.0.0.1"):
            return self.json_reply({"error":"Cross-origin request blocked"},403)
        if self.headers.get("Content-Type","").split(";")[0].strip()!="application/json":
            return self.json_reply({"error":"JSON body required"},415)
        try:
            length=int(self.headers.get("Content-Length","0"))
            if length<0 or length>16000:
                return self.json_reply({"error":"Invalid request size"},413)
            body=json.loads(self.rfile.read(length) or "{}")
            if not isinstance(body,dict):raise ValueError("Expected JSON object")
            return self.json_reply(mapping[path](body))
        except (ValueError,RuntimeError,FileNotFoundError,subprocess.TimeoutExpired) as exc:
            return self.json_reply({"error":str(exc)},400)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            self.close_connection = True
        except Exception as exc:return self.json_reply({"error":str(exc)},500)

    def log_message(self,*_):
        return


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=8772)
    p.add_argument("--no-browser",action="store_true")
    a=p.parse_args()
    Handler.service=Service()
    Handler.tracking=TrackingService()
    Handler.integration=IntegrationService()
    server=ThreadingHTTPServer(("127.0.0.1",a.port),Handler)
    print(f"SCROBOT Nav2 Path Planning Lab: http://127.0.0.1:{a.port}",flush=True)
    if not a.no_browser:webbrowser.open_new_tab(f"http://127.0.0.1:{a.port}")
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        Handler.service.stop()
        Handler.tracking.stop()
        Handler.integration.stop()
        server.server_close()


if __name__=="__main__":main()
