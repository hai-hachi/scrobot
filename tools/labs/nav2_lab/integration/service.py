"""Physical Nav2 Integration Lab: saved scenes, paired scorecard, batch lifecycle."""
from copy import deepcopy
from pathlib import Path
from threading import RLock
import json
import math
import os
import tempfile
import time

from tools.labs.shared.python_env import lab_python_environment
from tools.labs.shared.runtime_status import runtime_status

from planning.scene import validate_scene
from tracking.core import CONTROLLERS

ROOT = Path(__file__).resolve().parents[4]
SETTINGS = ROOT / "tools/labs/configs/labs/nav2_integration.yaml"
RESULTS = ROOT / "evaluation_results/nav2_lab/integration"
PLANNERS = ("NavFnAStar", "SmacLattice", "ThetaStar")
CASES = ("empty", "static", "dynamic")
SMC = tuple(c for c in CONTROLLERS if c.startswith("SMC_"))
METRICS = (
    "goal_position_rmse_m", "goal_position_ise_m2s",
    "goal_heading_rmse_rad", "goal_heading_ise_rad2s",
    "final_position_m", "final_heading_rad",
    "distance_m", "completion_s", "replans",
    "initial_heading_s", "terminal_heading_s",
)
DEFAULT = {
    "start": {"x": 3.0, "y": 0.0, "yaw_deg": 0.0},
    "goal": {"x": 1.0, "y": 0.0, "yaw_deg": 0.0},
    "cases": {"empty": [], "static": [], "dynamic": []},
    "controller_b": "SMC_EX_2ND",
    "rpp_collision_detection": False,
    "completion_tolerance": {"position_m": 0.02, "heading_deg": 1.0},
    "steady_state_timeout_s": 5.0,
    "disturbance": {
        "enabled": False, "delay_s": 3.0, "duration_s": 0.5,
        "force_n": 5.0, "direction_deg": 90.0, "torque_nm": 0.0,
    },
}


def finite_number(value, name, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(name + " must be numeric")
    if not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(name + " outside valid range")
    return float(value)


def pose(value, name):
    if not isinstance(value, dict) or set(value) != {"x", "y", "yaw_deg"}:
        raise ValueError(name + " must have x, y, yaw_deg")
    return {
        "x": finite_number(value["x"], name+".x", -8.5, 8.5),
        "y": finite_number(value["y"], name+".y", -4.5, 4.5),
        "yaw_deg": finite_number(value["yaw_deg"], name+".yaw_deg", -180, 180),
    }


def validate_settings(value):
    optional = {"completion_tolerance", "steady_state_timeout_s",
                "rpp_collision_detection"}
    if not isinstance(value, dict) or (set(value) - optional) != (set(DEFAULT) - optional):
        raise ValueError("Integration settings fields do not match schema")
    # Existing v1 YAML files have no completion-tolerance section.
    raw_tolerance = value.get("completion_tolerance", DEFAULT["completion_tolerance"])
    if not isinstance(raw_tolerance, dict) or set(raw_tolerance) != set(DEFAULT["completion_tolerance"]):
        raise ValueError("Completion tolerance requires position_m and heading_deg")
    tolerance = {
        "position_m": finite_number(raw_tolerance["position_m"],
                                    "completion_tolerance.position_m", 0.005, 0.30),
        "heading_deg": finite_number(raw_tolerance["heading_deg"],
                                     "completion_tolerance.heading_deg", 0.1, 30.0),
    }
    steady_timeout = finite_number(
        value.get("steady_state_timeout_s", DEFAULT["steady_state_timeout_s"]),
        "steady_state_timeout_s", 1.0, 60.0)
    start = pose(value["start"], "start")
    goal = pose(value["goal"], "goal")
    if math.hypot(start["x"]-goal["x"], start["y"]-goal["y"]) < 0.2:
        raise ValueError("Goal must differ from start by at least 0.2 m")
    cases = value["cases"]
    if not isinstance(cases, dict) or set(cases) != set(CASES):
        raise ValueError("Expected empty, static and dynamic environments")
    checked = {}
    for name in CASES:
        items = cases[name]
        scene = validate_scene({"robot": start, "obstacles": items})
        if name == "empty" and scene["obstacles"]:
            raise ValueError("Empty case must not have obstacles")
        if name == "static" and any(x["kind"] != "box" for x in scene["obstacles"]):
            raise ValueError("Static case must contain cubes only")
        checked[name] = scene["obstacles"]
    controller = value["controller_b"]
    if controller not in SMC:
        raise ValueError("Controller B must be an SMC from Tracker Lab")
    rpp_collision = value.get("rpp_collision_detection",
                              DEFAULT["rpp_collision_detection"])
    if not isinstance(rpp_collision, bool):
        raise ValueError("RPP collision detection must be Boolean")
    d = value["disturbance"]
    if not isinstance(d, dict) or set(d) != set(DEFAULT["disturbance"]):
        raise ValueError("Disturbance fields do not match schema")
    if not isinstance(d["enabled"], bool):
        raise ValueError("Disturbance enabled must be Boolean")
    disturbance = {
        "enabled": d["enabled"],
        "delay_s": finite_number(d["delay_s"], "delay_s", 0, 120),
        "duration_s": finite_number(d["duration_s"], "duration_s", 0.05, 10),
        "force_n": finite_number(d["force_n"], "force_n", 0, 200),
        "direction_deg": finite_number(d["direction_deg"], "direction_deg", -180, 180),
        "torque_nm": finite_number(d["torque_nm"], "torque_nm", -50, 50),
    }
    return {"start": start, "goal": goal, "cases": checked,
            "controller_b": controller,
            "rpp_collision_detection": rpp_collision,
            "completion_tolerance": tolerance,
            "steady_state_timeout_s": steady_timeout,
            "disturbance": disturbance}


def scorecard(rows):
    """Pair only matching planner/case/run keys. Lower metrics win.

    Navigation success beats failure. Numeric metrics are compared only
    between two successful runs against their respective active paths.
    """
    table = {}
    totals = {"RPP": 0, "SMC": 0}
    for row in rows:
        if (not isinstance(row, dict) or row.get("planner") not in PLANNERS
                or row.get("case") not in CASES
                or row.get("controller") not in ("RPP", "SMC")
                or not isinstance(row.get("run_key"), str)
                or not row["run_key"] or len(row["run_key"]) > 80):
            continue
        key = (row["case"], row["planner"], row["run_key"])
        table.setdefault(key, {})[row["controller"]] = row
    groups = []
    for (case, planner, run_key), pair in sorted(table.items()):
        wins = {"RPP": [], "SMC": []}
        a, b = pair.get("RPP"), pair.get("SMC")
        if a and b:
            a_success=a.get("status")=="success"
            b_success=b.get("status")=="success"
            if a_success != b_success:
                # A successful navigation wins over an aborted/failed run
                # regardless of partial goal errors or elapsed time.
                winner="RPP" if a_success else "SMC"
                wins[winner].append("status")
                totals[winner]+=1
            elif a_success and b_success:
                for metric in METRICS:
                    av, bv = a.get(metric), b.get(metric)
                    if any(isinstance(v, bool) or not isinstance(v, (int, float))
                           or not math.isfinite(v) or v < 0 for v in (av, bv)):
                        continue
                    if abs(av-bv) <= max(1e-9, 1e-6*max(av, bv)):
                        continue
                    winner = "RPP" if av < bv else "SMC"
                    wins[winner].append(metric)
                    totals[winner] += 1
        groups.append({"case":case, "planner":planner, "run_key":run_key,
                       "runs":pair, "wins":wins})
    return {"groups": groups, "total_wins": totals, "metrics": METRICS}



import re
import signal
import shutil
import subprocess
import sys
import threading
import time
import uuid
from datetime import datetime

from planning.calibration import saved_summary
from integration.failure import classify_failure
from shared.process_metrics import ProcessSampler
from shared.gpu_metrics import GPUSampler
from tracking.service import (
    running, interrupt, read_json, preflight as tracker_preflight,
    choose_tracking_domain, cleanup_owned_session,
)
from tracking.physical_limits import capabilities
from shared.sim_speed import get as read_speed
from shared.lab_configs import path_for, read as read_lab, save as save_lab
from shared.lab_ui import GazeboGUI, log_tail

try:
    import psutil
except ImportError:
    psutil=None

LAB=Path(__file__).resolve().parents[1]
HERE=Path(__file__).resolve().parent
LAUNCH=HERE/"launch/integration.launch.py"
RVIZ=HERE/"config/integration.rviz"

class IntegrationService:
    """Owns one isolated Gazebo stack and sequential 18-run batch worker.

    Each experiment tears down and reconstructs Gazebo + ROS to eliminate
    wheel state, previous goal handles and accumulated motor response.
    This does not create a background ChatGPT task: the worker lives only
    inside the local running laboratory server.
    """
    def __init__(self,settings_path=SETTINGS,results_path=RESULTS):
        self.path=Path(settings_path)
        self.results_path=Path(results_path)
        self.lock=RLock()
        self.stack=None
        self.started_at=None
        self.trial=None
        self.worker=None
        self.abort_event=threading.Event()
        self.rviz=None
        self.gui=None
        self.env=None
        self.partition=None
        self.domain_id=None
        self.active_dir=None
        self.run_dir=None
        self.stack_log=None
        self.run_log=None
        self.profiles=None
        self.applied_rtf=None
        self.calibration=None
        self.last_error=None
        self.batch_id=None
        self.batch_running=False
        self.batch_done=0
        self.batch_total=18
        self.batch_case=None
        self.batch_planner=None
        self.batch_controller=None
        self.sampler=ProcessSampler(psutil,interval_s=1.5)
        self.gpu=GPUSampler(interval_s=2.0)

    def _tracker_snapshot(self):
        """Read the same saved Tracker YAML that Tracker Lab itself uses.

        Read at Start and at every batch start. A running batch retains
        a frozen configuration for reproducible paired comparisons.
        """
        from tracking.core import defaults, validate
        saved=read_lab("tracking")
        return validate(saved if saved is not None else defaults())

    def tracker_profile(self):
        """Read-only preview of the exact Tracker source used by Integration."""
        from tracking.core import defaults, validate
        saved=read_lab("tracking")
        value=validate(saved if saved is not None else defaults())
        return {
            "saved":saved is not None,
            "source":str(path_for("tracking")) if saved is not None else "Tracker Lab defaults",
            "shared":value["shared"],
            "rpp":value["rpp"],
            "heading_smc":value["heading_smc"],
            "smc_ey_1st":value["smc_ey_1st"],
            "smc_ey_2nd":value["smc_ey_2nd"],
            "smc_ex_1st":value["smc_ex_1st"],
            "smc_ex_2nd":value["smc_ex_2nd"],
            "batch_running":self.batch_running,
        }

    def config(self):
        with self.lock:
            saved = read_lab("nav2_integration", path=self.path)
            if saved is None:
                return {"settings": deepcopy(DEFAULT), "saved": False}
            return {"settings": validate_settings(saved), "saved": True}

    def save(self, value):
        checked = validate_settings(value)
        with self.lock:
            if self.batch_running:
                raise RuntimeError("Cannot change integration settings during batch")
            save_lab("nav2_integration", checked, path=self.path,
                     validator=validate_settings)
        return {"settings": checked, "saved": True}

    def _preflight(self,env):
        tracker_preflight(env)
        for pkg in ("ros_gz_interfaces","nav2_planner","nav2_map_server","nav2_navfn_planner",
                    "nav2_smac_planner","nav2_theta_star_planner"):
            result=subprocess.run(["ros2","pkg","prefix",pkg],env=env,
                                  capture_output=True,text=True,timeout=10)
            if result.returncode:
                raise RuntimeError("Missing ROS package "+pkg)
        from planning.core import lattice_filepath
        if not Path(lattice_filepath()).is_file():
            raise RuntimeError("Missing Smac lattice primitives")

    def _start_stack(self,settings,case,tracker,controller):
        """Call only with lock held. No mixing with another lab's domain."""
        if running(self.stack):
            raise RuntimeError("Integration simulation already running")
        from integration.runtime import generate
        self.env=lab_python_environment(ROOT)
        self._preflight(self.env)
        self.domain_id,occupied=choose_tracking_domain(self.env)
        self.partition="scrobot_integration_"+str(self.domain_id)+"_"+uuid.uuid4().hex[:8]
        self.env["ROS_DOMAIN_ID"]=str(self.domain_id)
        self.env["GZ_PARTITION"]=self.partition
        self.applied_rtf=read_speed("nav2")
        self.results_path.mkdir(parents=True,exist_ok=True)
        self.active_dir=self.results_path/("_active_"+uuid.uuid4().hex[:8])
        self.active_dir.mkdir()
        selected=deepcopy(tracker)
        selected["controller"]=controller
        self.profiles=generate(settings,case,selected,self.active_dir,self.applied_rtf)
        self.calibration=saved_summary(self.profiles["inputs"])
        physics=self.profiles["physics"]
        motor=self.profiles["motor"]
        self.env["GZ_SIM_RESOURCE_PATH"]=(
            self.profiles["tag_resource_dir"]+
            os.pathsep+self.env.get("GZ_SIM_RESOURCE_PATH",""))
        from tracking.physical_limits import capabilities as wheel_capabilities
        caps=wheel_capabilities()
        command=["ros2","launch",str(LAUNCH)]
        values={
            "world":self.profiles["world"],
            "nav2_params":self.profiles["nav2_params"],
            "controller_params":self.profiles["controller_params"],
            "pose_file":self.profiles["pose_file"],
            "map_status_file":self.profiles["map_status_file"],
            "monitor_file":self.profiles["monitor_file"],
            "robot_x":settings["start"]["x"],
            "robot_y":settings["start"]["y"],
            "robot_yaw":math.radians(settings["start"]["yaw_deg"]),
            "ground_truth_rate_hz":self.profiles["odom"]["ground_truth_hz"],
            "enable_motor_response":"true" if motor["model"]=="first_order" else "false",
            "motor_max_rpm":caps["wheel_max_rpm"],
            "motor_accel_rpmps":caps["wheel_max_rpm_per_s"],
            **{key:motor[key] for key in (
                "tau_left","tau_right","gain_left","gain_right")},
            **physics,
        }
        command.extend(f"{name}:={value}" for name,value in values.items())
        self.gui=GazeboGUI(self.active_dir/"gazebo_gui.log",env=self.env,cwd=ROOT)
        self.stack_log=self.active_dir/"stack.log"
        with self.stack_log.open("w") as log:
            self.stack=subprocess.Popen(command,env=self.env,cwd=ROOT,
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            self.started_at=time.time()
        return self.status()

    def _stop_stack(self):
        interrupt(self.trial)
        if running(self.trial):
            try:self.trial.wait(timeout=6)
            except subprocess.TimeoutExpired:
                interrupt(self.trial,signal.SIGTERM)
                try:self.trial.wait(timeout=3)
                except subprocess.TimeoutExpired:interrupt(self.trial,signal.SIGKILL)
        interrupt(self.rviz)
        if self.gui:self.gui.close()
        interrupt(self.stack)
        if running(self.stack):
            try:self.stack.wait(timeout=12)
            except subprocess.TimeoutExpired:
                interrupt(self.stack,signal.SIGTERM)
                try:self.stack.wait(timeout=4)
                except subprocess.TimeoutExpired:interrupt(self.stack,signal.SIGKILL)
        cleanup_owned_session(self.partition,self.domain_id)
        self.stack=None
        self.trial=None
        self.rviz=None
        self.gui=None
        self.partition=None
        self.domain_id=None
        self.applied_rtf=None
        self.sampler.reset()

    def start(self,body):
        if not isinstance(body,dict) or set(body)-{"settings","case"}:
            raise ValueError("Expected settings and selected case")
        settings=validate_settings(body.get("settings",self.config()["settings"]))
        case=body.get("case","empty")
        if case not in CASES:raise ValueError("Unknown case")
        with self.lock:
            if self.batch_running:
                raise RuntimeError("Batch is running")
            if running(self.stack):
                raise RuntimeError("Integration simulator already running")
            tracker=self._tracker_snapshot()
            self.last_error=None
            self._start_stack(settings,case,tracker,"RPP")
            return self.status()

    def reset(self,body):
        with self.lock:
            if self.batch_running:raise RuntimeError("Batch is running")
            self._stop_stack()
        return self.start(body)

    def run(self,body):
        if not isinstance(body,dict) or set(body)!={"settings"}:
            raise ValueError("Batch requires current integration settings")
        settings=validate_settings(body["settings"])
        with self.lock:
            if self.batch_running:
                raise RuntimeError("Integration batch already running")
            if running(self.trial):
                raise RuntimeError("Stop the current run first")
            tracker=self._tracker_snapshot()
            self.abort_event.clear()
            self.batch_id=datetime.now().strftime("%Y%m%d_%H%M%S")+"_"+uuid.uuid4().hex[:4]
            self.batch_done=0
            self.batch_total=len(CASES)*len(PLANNERS)*2
            self.batch_case=self.batch_planner=self.batch_controller=None
            self.last_error=None
            self.batch_running=True
            self.worker=threading.Thread(
                target=self._batch_worker,args=(deepcopy(settings),deepcopy(tracker),self.batch_id),
                name="integration_lab_batch",daemon=True)
            self.worker.start()
            return self.status()

    def _run_one(self,settings,tracker,case,planner,controller,batch_id,paired_initial_path=None):
        with self.lock:
            self._stop_stack()
            self.batch_case=case
            self.batch_planner=planner
            self.batch_controller=controller
            self._start_stack(settings,case,tracker,controller)
            run_dir=self.results_path/(
                batch_id+"_"+case+"_"+planner+"_"+("rpp" if controller=="RPP" else "smc"))
            run_dir.mkdir(parents=True,exist_ok=False)
            self.run_dir=run_dir
            job={
                "run_key":batch_id+"_"+case+"_"+planner,
                "case":case,"planner":planner,
                "controller_id":controller,
                "controller_label":"RPP" if controller=="RPP" else "SMC",
                "batch_id":batch_id,
                "start":settings["start"],"goal":settings["goal"],
                "disturbance":settings["disturbance"],
                "rpp_collision_detection":settings["rpp_collision_detection"],
                "obstacle_count":len(settings["cases"][case]),
                "shared":tracker["shared"],
                "heading_controller_profile":{
                    "rpp_rotate_to_heading":tracker["rpp"]["use_rotate_to_heading"],
                    "rpp_rotate_to_heading_min_angle_rad":tracker["rpp"]["rotate_to_heading_min_angle"],
                    "smc_initial_enabled":tracker["heading_smc"]["initial_enabled"],
                    "smc_terminal_enabled":tracker["heading_smc"]["terminal_enabled"],
                    "smc_initial_gain":tracker["heading_smc"]["initial_gain"],
                    "smc_terminal_gain":tracker["heading_smc"]["terminal_gain"],
                    "smc_initial_tolerance_deg":tracker["heading_smc"]["initial_tolerance_deg"],
                },
                "completion_tolerance":settings["completion_tolerance"],
                "steady_state_timeout_s":settings["steady_state_timeout_s"],
                "replan_interval_s":2.0,
                "rtf_cap":self.applied_rtf,
                "initial_path_file":str(paired_initial_path) if paired_initial_path else None,
            }
            job_path=run_dir/"job.json"
            job_path.write_text(json.dumps(job,indent=2))
            (run_dir/"integration_settings.json").write_text(
                json.dumps(settings,indent=2))
            (run_dir/"tracker_settings.json").write_text(
                json.dumps(tracker,indent=2))
            shutil.copyfile(self.profiles["nav2_params"],run_dir/"nav2_params.yaml")
            shutil.copyfile(self.active_dir/"calibration_snapshot.yaml",
                            run_dir/"calibration_snapshot.yaml")
            self.run_log=run_dir/"trial.log"
            command=[sys.executable,str(HERE/"runner.py"),
                     "--job",str(job_path),"--output",str(run_dir),
                     "--stack-log",str(self.stack_log)]
            with self.run_log.open("w") as log:
                self.trial=subprocess.Popen(command,env=self.env,cwd=LAB,
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        max_wall=max(210.,3*tracker["shared"]["max_sim_duration_s"]/
                     max(.1,self.applied_rtf))
        begin=time.monotonic()
        while running(self.trial):
            if self.abort_event.wait(.2):
                interrupt(self.trial)
            if time.monotonic()-begin>max_wall:
                interrupt(self.trial,signal.SIGTERM)
                break
        if self.trial:
            try:self.trial.wait(timeout=6)
            except subprocess.TimeoutExpired:
                interrupt(self.trial,signal.SIGKILL)
        summary=read_json(run_dir/"summary.json")
        if summary is None:
            message="No trial summary; inspect trial log"
            summary={**job,"controller":job["controller_label"],
                     "status":"cancelled" if self.abort_event.is_set() else "error",
                     "error":message,
                     **classify_failure(message,stage="runtime",
                                        cancelled=self.abort_event.is_set())}
        for name in METRICS:
            summary.setdefault(name,None)
        summary["batch_id"]=batch_id
        summary["run_name"]=run_dir.name
        summary["run_key"]=job["run_key"]
        summary["case"]=case
        summary["planner"]=planner
        summary["controller"]=job["controller_label"]
        atomic_file=self.results_path/(run_dir.name+".json")
        temp=atomic_file.with_suffix(".tmp")
        temp.write_text(json.dumps(summary,indent=2))
        os.replace(temp,atomic_file)
        return summary

    def _batch_worker(self,settings,tracker,batch_id):
        try:
            for case in CASES:
                for planner in PLANNERS:
                    # The first (RPP) planning result is frozen and replayed
                    # for SMC. The pair must not silently compare different
                    # initial paths when planning fails.
                    initial_path=None
                    for controller in ("RPP",settings["controller_b"]):
                        if self.abort_event.is_set():return
                        label="RPP" if controller=="RPP" else "SMC"
                        stem=batch_id+"_"+case+"_"+planner+"_"+label.lower()
                        try:
                            if label=="SMC" and initial_path is None:
                                raise RuntimeError(
                                    "Paired initial path unavailable: RPP did not produce "
                                    "a valid initial path; SMC skipped to preserve fairness")
                            summary=self._run_one(
                                settings,tracker,case,planner,controller,batch_id,
                                paired_initial_path=initial_path if label=="SMC" else None)
                            if label=="RPP":
                                candidate=self.results_path/stem/"initial_path.json"
                                if candidate.is_file():
                                    initial_path=candidate
                        except Exception as exc:
                            with self.lock:self.last_error=str(exc)
                            # A failed stack launch can leave run_dir pointing
                            # to the previous trial. Use the intended pair key.
                            file=self.results_path/(stem+".json")
                            if not file.exists():
                                failure={
                                    "batch_id":batch_id,
                                    "run_key":batch_id+"_"+case+"_"+planner,
                                    "run_name":stem,
                                    "case":case,
                                    "planner":planner,
                                    "controller":label,
                                    "status":"cancelled" if self.abort_event.is_set() else "error",
                                    "error":str(exc),
                                    **classify_failure(
                                        str(exc),stage="simulation_start",
                                        cancelled=self.abort_event.is_set()),
                                }
                                for key in METRICS:failure[key]=None
                                temp=file.with_suffix(".tmp")
                                temp.write_text(json.dumps(failure,indent=2))
                                os.replace(temp,file)
                        finally:
                            with self.lock:self.batch_done+=1
        finally:
            with self.lock:
                self._stop_stack()
                self.batch_running=False
                self.batch_case=self.batch_planner=self.batch_controller=None

    def abort(self):
        with self.lock:
            self.abort_event.set()
            interrupt(self.trial)
            return self.status()

    def stop(self):
        self.abort_event.set()
        with self.lock:
            self._stop_stack()
            return self.status()

    def open_gui(self):
        with self.lock:
            if not running(self.stack):
                raise RuntimeError("Start Integration simulator first")
            self.gui.open()
            return self.status()

    def close_gui(self):
        with self.lock:
            if self.gui:self.gui.close()
            return self.status()

    def open_rviz(self):
        with self.lock:
            if not running(self.stack):raise RuntimeError("Start simulation first")
            if running(self.rviz):return self.status()
            log=self.active_dir/"rviz.log"
            with log.open("w") as f:
                self.rviz=subprocess.Popen(
                    ["rviz2","-d",str(RVIZ),"--ros-args","-p","use_sim_time:=true"],
                    env=self.env,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,
                    start_new_session=True)
            return self.status()

    def close_rviz(self):
        with self.lock:
            interrupt(self.rviz)
            return self.status()

    def status(self):
        with self.lock:
            active=running(self.stack)
            monitor=(read_json(self.active_dir/"monitor.json")
                     if active and self.active_dir else None)
            map_health=(read_json(self.active_dir/"map_status.json")
                        if active and self.active_dir else None)
            live=read_json(self.run_dir/"live.json") if self.run_dir else None
            summary=read_json(self.run_dir/"summary.json") if self.run_dir else None
            runtime=runtime_status(
                self.stack,
                started_at=self.started_at,
                checks={
                    "nav2_monitor": {
                        "ready": monitor is not None,
                        "message": "Waiting for the Nav2 runtime monitor.",
                    },
                    "map_status": {
                        "ready": map_health is not None,
                        "message": "Waiting for the map/localization status report.",
                    },
                },
                error=self.last_error,
                log_ref=self.stack_log,
                startup_timeout_s=90.0,
            )
            return {
                "runtime_contract":runtime,
                "stack_running":active,"trial_running":running(self.trial),
                "batch_running":self.batch_running,"batch_id":self.batch_id,
                "batch_done":self.batch_done,"batch_total":self.batch_total,
                "batch_case":self.batch_case,"batch_planner":self.batch_planner,
                "batch_controller":self.batch_controller,
                "last_error":self.last_error,
                "run_name":self.run_dir.name if self.run_dir else None,
                "ros_domain_id":self.domain_id if active else None,
                "gazebo_partition":self.partition if active else None,
                "applied_max_rtf":self.applied_rtf,
                "monitor":monitor,"map_status":map_health,
                "gpu_resources":self.gpu.sample(),
                "live":live,"summary":summary,
                "calibration":self.calibration,
                "resources":self.sampler.sample(
                    self.stack.pid if active else None,
                    self.rviz.pid if running(self.rviz) else None),
                "gazebo_gui":self.gui.status() if self.gui else {"running":False},
                "rviz_running":running(self.rviz),
                "stack_log":log_tail(self.stack_log),
                "trial_log":log_tail(self.run_log),
                "rviz_log":log_tail(self.active_dir/"rviz.log")
                    if self.active_dir else "",
                "gazebo_log":log_tail(self.gui.log_path) if self.gui else "",
            }

    def _rows(self):
        rows=[]
        if self.results_path.exists():
            for file in sorted(self.results_path.glob("*.json"))[:1000]:
                if file.is_symlink() or file.stat().st_size>200_000:continue
                try:
                    record=json.loads(file.read_text(encoding="utf-8"))
                    if isinstance(record,dict):
                        # Historic path-relative errors are not comparable
                        # with newly computed fixed-goal RMSE/ISE. Leave the
                        # archived source files unchanged, but suppress their
                        # path-error keys in current batch comparisons.
                        rows.append({key:value for key,value in record.items()
                            if key not in (
                                "crosstrack_rmse_m","crosstrack_ise_m2s",
                                "heading_rmse_rad","heading_ise_rad2s")})
                except (ValueError,UnicodeError,OSError):continue
        return rows

    def results(self,batch_id=None):
        rows=self._rows()
        batches=sorted({r.get("batch_id") for r in rows
                        if isinstance(r.get("batch_id"),str)})
        if batch_id is not None:
            if batch_id not in batches:
                raise ValueError("Unknown saved batch")
            selected=batch_id
        else:
            selected=self.batch_id if self.batch_id in batches else (
                batches[-1] if batches else None)
        filtered=[r for r in rows if r.get("batch_id")==selected]
        return {**scorecard(filtered),
                "batches":list(reversed(batches)),
                "selected_batch":selected,
                "total_saved":len(rows),
                "runs":len(filtered)}

    def trace(self,name):
        if not isinstance(name,str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,120}",name):
            raise ValueError("Invalid run name")
        folder=self.results_path/name
        if not folder.is_dir() or folder.is_symlink():
            raise FileNotFoundError("Run not found")
        def limited(filename,limit=8000000):
            source=folder/filename
            if source.is_symlink() or not source.is_file() or source.stat().st_size>limit:
                raise FileNotFoundError("Run trace missing or too large")
            return json.loads(source.read_text(encoding="utf-8"))
        series=limited("series.json")
        # Historical trials predate velocity telemetry.
        try:
            velocity=limited("velocity_series.json")
        except FileNotFoundError:
            velocity=[]
        # Older runs have no contact-monitoring trace.
        try:
            contacts=limited("contact_events.json")
        except FileNotFoundError:
            contacts=[]
        history=limited("path_history.json")
        summary=limited("summary.json")
        if not all(isinstance(items,list) for items in (series,history,velocity,contacts)):
            raise ValueError("Invalid saved trace")
        step=max(1,math.ceil(len(series)/1500))
        return {"name":name,"summary":summary,
                "series":series[::step]+([series[-1]] if series and
                    (len(series)-1)%step!=0 else []),
                "velocity":velocity[::max(1,math.ceil(len(velocity)/1500))]+
                    ([velocity[-1]] if velocity and (len(velocity)-1)%max(1,math.ceil(len(velocity)/1500))!=0 else []),
                "paths":history[:120],
                "contacts":contacts[:500]}

    def delete_batch(self,body):
        if not isinstance(body,dict) or set(body)!={"batch_id"}:
            raise ValueError("Batch ID required")
        batch=body["batch_id"]
        if not isinstance(batch,str) or not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[a-f0-9]{4}",batch):
            raise ValueError("Invalid batch ID")
        with self.lock:
            if self.batch_running and batch==self.batch_id:
                raise RuntimeError("Cannot delete an active batch")
            items=[p for p in self.results_path.glob(batch+"_*.json")
                   if p.is_file() and not p.is_symlink()]
            folders=[p for p in self.results_path.glob(batch+"_*")
                     if p.is_dir() and not p.is_symlink()]
            for path in items:path.unlink()
            for path in folders:shutil.rmtree(path)
        return {"deleted":len(items),"batch_id":batch}
