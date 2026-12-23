"""Tracker Lab lifecycle: reproducible physics runs and safety-scoped files."""
import json
import math
import os
from copy import deepcopy
from datetime import datetime
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import yaml
import threading
import time
import uuid

ROOT=Path(__file__).resolve().parents[4]
TOOLS=ROOT/"tools"/"labs"
sys.path.insert(0,str(TOOLS))
from shared.lab_configs import read as read_lab,save as save_lab,path_for
from shared.lab_ui import GazeboGUI,log_tail
from shared.processes import (is_running as running, interrupt_process as interrupt, stop_process)
from shared.sim_speed import get as speed_get,save as speed_save
from shared.process_metrics import ProcessSampler
from shared.python_env import lab_python_environment
from shared.runtime_status import runtime_status
from tracking.core import (defaults,validate,reference,initial_pose,
                           downsample_error_series,integrate_squared_error,
                           convergence_time)
from tracking.physical_limits import capabilities
from tracking.world import write_world
from tracking.configuration import generate
from tracking.health import controller_failure

try:
    import psutil
except ImportError:
    psutil=None

HERE=Path(__file__).resolve().parent
LAUNCH=HERE/"launch/tracking.launch.py"
RVIZ=HERE/"config/tracking.rviz"
RUNS=ROOT/"evaluation_results/nav2_lab/tracking"
# Preserve existing run IDs; new IDs start controller -> path -> initial pose.
RUN_PATTERN=re.compile(
    r"(?:[0-9]{8}_[0-9]{6}_tracking_[0-9a-f]{5}|"
    r"(?:rpp|sy1|ey1|ey2|sx1|sx2)-(?:str|arc|rect|sine)-"
    r"(?:M|[A-Z]{1,3})-[0-9]{12}-[0-9a-f]{4})\Z"
)




def read_json(file):
    try:return json.loads(Path(file).read_text())
    except (OSError,ValueError,TypeError):return None


def preflight(env):
    if not shutil.which("ros2") or not shutil.which("gz"):
        raise RuntimeError("Source ROS 2 Jazzy, Gazebo Harmonic and the workspace")
    for pkg in ("scrobot_simulation","scrobot_tracker_controller",
                "nav2_controller","ros_gz_sim","ros_gz_bridge","controller_manager"):
        result=subprocess.run(["ros2","pkg","prefix",pkg],env=env,
            stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=10)
        if result.returncode:
            raise RuntimeError("Missing ROS package "+pkg+
                               " — build and source the workspace")
    # Jazzy upstream controller_server schedules with WallRate.
    # Do not silently run a 25 Hz wall loop at 0.25 RTF.
    sys.path.insert(0,str(TOOLS/"performance_lab"))
    from nav2_timing import installed_sim_clock_overlay
    if not installed_sim_clock_overlay()["active"]:
        raise RuntimeError(
          "Nav2 ROS-clock controller overlay is not active. "
          "Run: python3 tools/labs/performance_lab/prepare_nav2_sim_clock.py --build; "
          "source install/setup.bash. Unpatched Jazzy WallRate would invalidate 0.25 RTF tracking.")


TRACKER_DOMAIN_CANDIDATES=tuple(range(78,90))
# An unrelated ROS participant in a candidate domain is also sufficient
# reason not to put the Tracker there. Unique per-session GZ_PARTITION prevents
# Gazebo transport from attaching to a previous orphaned simulation.
TRACKER_IGNORED_TOPICS=frozenset(("/rosout","/parameter_events"))


def discover_domain_topics(env,domain):
    """Fresh ROS graph probe: never trust a cached ros2 daemon after a crash."""
    check_env=env.copy()
    check_env["ROS_DOMAIN_ID"]=str(domain)
    try:
        result=subprocess.run(
            ["ros2","topic","list","--no-daemon"],env=check_env,
            capture_output=True,text=True,timeout=12)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(
            f"ROS graph probe timed out in domain {domain}; "
            "check your sourced ROS 2 middleware and its discovery settings") from exc
    if result.returncode:
        detail=(result.stderr or result.stdout).strip()
        raise RuntimeError(
            f"Fresh ROS graph probe failed in domain {domain}: "
            f"{detail[-600:] or 'unknown error'}")
    return frozenset(result.stdout.splitlines())-TRACKER_IGNORED_TOPICS


def choose_tracking_domain(env,probe=discover_domain_topics):
    """Use 78 if free; otherwise find another isolated domain, never kill users."""
    occupied={}
    for domain in TRACKER_DOMAIN_CANDIDATES:
        active=probe(env,domain)
        if not active:
            return domain,occupied
        occupied[domain]=sorted(active)
    details="; ".join(
        f"{domain}: {', '.join(topics[:4])}" for domain,topics in occupied.items())
    raise RuntimeError(
        "No free Tracker ROS domain 78-89. Existing ROS participants: "+
        details+". Stop old Tracker sessions or other owners; "
        "the lab will not kill another simulation automatically.")


def cleanup_owned_session(partition,domain,process_api=psutil):
    """Best-effort orphan cleanup: terminate ONLY this lab's tagged children.

    A crash can make the ros2 launch parent exit before its Gazebo/ROS child
    processes. Never broad-kill gz, ROS, or all processes in a DDS domain.
    Unique randomized GZ_PARTITION and ROS_DOMAIN_ID must BOTH match.
    """
    if not partition or domain is None or process_api is None:
        return 0
    owned=[]
    for process in process_api.process_iter():
        try:
            if process.pid==os.getpid():
                continue
            inherited=process.environ()
            if (inherited.get("GZ_PARTITION")==partition and
                    inherited.get("ROS_DOMAIN_ID")==str(domain) and
                    process.is_running()):
                owned.append(process)
        except Exception:
            # Other users' processes and kernel processes may be inaccessible.
            # Never act on a PID whose ownership could not be verified.
            continue
    for process in owned:
        try: process.terminate()
        except Exception: pass
    if owned:
        try:
            _,alive=process_api.wait_procs(owned,timeout=3)
            for process in alive:
                try: process.kill()
                except Exception: pass
        except Exception:
            pass
    return len(owned)


class TrackingService:
    def __init__(self,run_root=RUNS):
        self.root=Path(run_root)
        self.lock=threading.RLock()
        self.stack=None
        self.started_at=None
        self.started_monotonic=None
        self.trial=None
        self.rviz=None
        self.gui=None
        self.env=None
        self.active_dir=None
        self.run_dir=None
        self.stack_log=None
        self.run_log=None
        self.settings_at_launch=None
        self.applied_rtf=None
        self.domain_id=None
        self.partition=None
        self.occupied_domains={}
        self.last_cleanup_count=0
        self.sampler=ProcessSampler(psutil,interval_s=1.5)

    def defaults(self):
        return deepcopy(defaults())

    def physical_limits(self):
        """Read-only true URDF/95rpm speed capabilities used by all trackers."""
        return capabilities()

    def config(self):
        saved=read_lab("tracking")
        return deepcopy(validate(saved if saved is not None else defaults()))

    def save(self,data):
        checked=deepcopy(validate(data))
        save_lab("tracking",checked,validator=validate)
        return checked

    def publish_controller(self,body):
        """Publish one validated Tracker controller as production FollowPath.

        The production behavior trees continue using controller ID FollowPath.
        A dedicated variant parameter lets the shared SMC plugin distinguish
        its three control laws in that alias. No lab-only costmap, heading
        pre/post phase or simulated-world settings are published.
        """
        if not isinstance(body,dict) or body.get("confirm") is not True:
            raise ValueError("Confirm publishing a controller to Main")
        controller=body.get("controller")
        if controller not in ("RPP","SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
            raise ValueError("Unknown controller to publish")
        checked=validate(body.get("settings"))
        target=ROOT/"src/scrobot_navigation/config/nav2_params.yaml"
        with self.lock:
            # Generate the exact Nav2 parameter dictionaries used by Tracker.
            with tempfile.TemporaryDirectory(prefix="tracker_publish_") as directory:
                generated=generate(checked,Path(directory))
                lab=yaml.safe_load(Path(generated["nav2_params"]).read_text())
            selected=deepcopy(
                lab["controller_server"]["ros__parameters"][controller])
            if controller.startswith("SMC_"):
                # Heading assistance is lab-only until explicitly published
                # as a separate feature; preserve production behaviour.
                selected={k:v for k,v in selected.items() if not k.startswith("heading_")}
                selected["smc_variant"]=controller
            original=target.read_text()
            production=yaml.safe_load(original)
            params=production["controller_server"]["ros__parameters"]
            params["FollowPath"]=selected
            params["controller_plugins"]=["FollowPath"]
            params["progress_checker"]["required_movement_radius"]=float(
                checked["shared"]["progress_radius_m"])
            params["progress_checker"]["movement_time_allowance"]=float(
                checked["shared"]["progress_timeout_sim_s"])
            params["goal_checker"]["xy_goal_tolerance"]=float(
                checked["shared"]["goal_xy_tolerance_m"])
            params["goal_checker"]["yaw_goal_tolerance"]=math.radians(
                checked["shared"]["goal_yaw_tolerance_deg"])
            backup_dir=self.root/"_tracker_publish_backups"
            backup_dir.mkdir(parents=True,exist_ok=True)
            backup=backup_dir/(datetime.now().strftime("%Y%m%d_%H%M%S")+
                               "_"+uuid.uuid4().hex[:8]+".yaml")
            backup.write_text(original)
            rendered=yaml.safe_dump(production,sort_keys=False)
            tmp=target.with_suffix(".yaml.tracker_tmp")
            try:
                tmp.write_text(rendered)
                os.replace(tmp,target)
            finally:
                tmp.unlink(missing_ok=True)
            return {"published":controller,"nav2_controller_id":"FollowPath",
                    "file":str(target),"backup":str(backup),
                    "restart_required":True,
                    "smc_plugin_rebuild_required":controller.startswith("SMC_")}

    def sim_speed(self):
        saved = speed_get("nav2")
        applied = self.applied_rtf if running(self.stack) else None
        return {"max_rtf": saved,
                "applied_max_rtf": applied,
                "restart_required": applied is not None and
                                    abs(applied - saved) > 1e-6}

    def set_speed(self,value):
        with self.lock:
            speed_save("nav2",value)
            return self.sim_speed()

    def preview(self,values):
        checked=validate(values)
        return {"path":checked["path"],
                "points":[[round(x,4),round(y,4)] for x,y in reference(checked["path"])],
                "pose":initial_pose(checked),
                "controller":checked["controller"]}

    @staticmethod
    def _run_id(config,batch=None):
        """Readable safe ID: controller-path-pose-timestamp-suffix."""
        controller={"RPP":"rpp","SMC_EY_1ST":"ey1","SMC_EY_2ND":"ey2",
                    "SMC_EX_1ST":"sx1","SMC_EX_2ND":"sx2"}[config["controller"]]
        path={"straight":"str","circle":"arc",
              "right_angles":"rect","curve":"sine"}[config["path"]]
        pose=(batch["pose"] if batch is not None else "M")
        if pose=="Current":pose="M"
        return (f"{controller}-{path}-{pose}-"+
                datetime.now().strftime("%y%m%d%H%M%S")+"-"+
                uuid.uuid4().hex[:4])

    def _safe_folder(self,name):
        if not isinstance(name,str) or not RUN_PATTERN.fullmatch(name):
            raise ValueError("Invalid experiment ID")
        folder=self.root/name
        base=self.root.resolve()
        if folder.is_symlink() or folder.resolve().parent!=base:
            raise ValueError("Unsafe experiment folder")
        if not folder.is_dir() or not (folder/"summary.json").is_file():
            raise FileNotFoundError("Experiment not found")
        return folder

    def _history_rows(self):
        if not self.root.exists():return []
        rows=[]
        # Controller-first IDs no longer sort chronologically by name.
        ordered=sorted((p for p in self.root.iterdir()
                        if p.is_dir() and not p.is_symlink()),
                       key=lambda p:p.stat().st_mtime,reverse=True)
        for folder in ordered:
            if not folder.is_dir() or folder.is_symlink() or not RUN_PATTERN.fullmatch(folder.name):
                continue
            summary=read_json(folder/"summary.json")
            if summary:
                trace_file=folder/"series.json"
                rows.append({
                    "name":folder.name,"summary":summary,
                    "batch":read_json(folder/"batch_group.json")
                        if (folder/"batch_group.json").is_file()
                        and not (folder/"batch_group.json").is_symlink() else None,
                    "has_trace":trace_file.is_file() and not trace_file.is_symlink(),
                    "has_timeline":(folder/"timeline.json").is_file()
                        and not (folder/"timeline.json").is_symlink()
                })
        return rows

    def history(self):
        # A 200-trial batch must remain inspectable after a page reload.
        return self._history_rows()[:250]

    def _full_error_series(self,folder):
        """Safe, validated, chronological error stream, full resolution."""
        source=folder/"series.json"
        if source.is_symlink() or not source.is_file():
            raise FileNotFoundError("This run has no completed tracking trace")
        if source.stat().st_size>8_000_000:
            raise ValueError("Saved tracking trace exceeds the safe size limit")
        saved=read_json(source)
        if not isinstance(saved,list):
            raise ValueError("Saved tracking trace must be a JSON list")
        points=[]
        for sample in saved:
            if not isinstance(sample,dict):
                continue
            elapsed=sample.get("sim_s")
            signed=sample.get("error_m")
            if (type(elapsed) not in (int,float) or
                type(signed) not in (int,float) or
                not math.isfinite(elapsed) or not math.isfinite(signed) or
                elapsed<0 or (points and elapsed<=points[-1]["sim_s"])):
                continue
            point={"sim_s":float(elapsed),"error_m":float(signed)}
            yaw=sample.get("heading_error_deg")
            if type(yaw) in (int,float) and math.isfinite(yaw):
                point["heading_error_deg"]=float(yaw)
            points.append(point)
        if len(points)<2:
            raise ValueError("This experiment has no plottable tracking samples")
        return points

    def history_trace(self,name):
        """Only downsample the drawing, never the RMSE observation stream."""
        with self.lock:
            folder=self._safe_folder(name)
            samples=self._full_error_series(folder)
            summary=read_json(folder/"summary.json") or {}
            result=summary.get("results") or {}
            drawing=downsample_error_series(samples,1200)
            # Body-frame tracking errors come from saved 10 Hz telemetry,
            # not the cross-track-only ground-truth RMSE series.
            telemetry=[]
            timeline=folder/"timeline.json"
            if timeline.is_file() and not timeline.is_symlink() and timeline.stat().st_size<=12_000_000:
                frames=read_json(timeline)
                if isinstance(frames,list):
                    for frame in frames:
                        if not isinstance(frame,dict):continue
                        error=frame.get("errors") or {}
                        t=frame.get("t")
                        if (type(t) not in (int,float) or not math.isfinite(t)
                                or (telemetry and t<=telemetry[-1]["t"])):
                            continue
                        values=[error.get(key) for key in ("ex","ey","etheta")]
                        if not all(type(v) in (float,int) and math.isfinite(v)
                                   for v in values):continue
                        telemetry.append({"t":float(t),"ex":float(values[0]),
                                          "ey":float(values[1]),"etheta":float(values[2]),
                                          "phase":frame.get("phase")})
            if len(telemetry)>1200:
                step=math.ceil(len(telemetry)/1199)
                reduced=telemetry[::step]
                if reduced[-1]["t"]!=telemetry[-1]["t"]:
                    reduced.append(telemetry[-1])
                telemetry=reduced
            return {
                "name":folder.name,"controller":summary.get("controller"),
                "path":summary.get("path"),"seed":summary.get("seed"),
                "start_pose":summary.get("start_pose"),
                "requested_speed_mps":summary.get("requested_speed_mps"),
                "status":summary.get("status"),
                "cross_track_rmse_m":result.get("cross_track_rmse_m"),
                "duration_sim_s":result.get("duration_sim_s"),
                "elapsed_sim_s":result.get("elapsed_sim_s"),
                "rmse_method":result.get("rmse_method"),
                "full_resolution":result.get("plot_full_resolution") is True,
                "rmse_plot_verified":result.get("plot_rmse_verified"),
                "source_samples":len(samples),
                "shown_samples":len(drawing),
                "errors":telemetry,
                "points":[{"t":p["sim_s"],"e":p["error_m"]}
                          for p in drawing],
            }

    def history_comparison(self,names,tolerance_m=.05):
        """Independent full-duration RMSE / ISE / sustained settling.

        Runs may have different path lengths, start poses and durations.
        No common-time truncation is applied. Missing ground-truth intervals
        are excluded from the integrals and reset sustained settling.
        """
        if not isinstance(names,list) or not 1<=len(names)<=16:
            raise ValueError("Select between one and sixteen experiments")
        if (type(tolerance_m) not in (float,int) or
                not math.isfinite(tolerance_m) or not .01<=tolerance_m<=.50):
            raise ValueError("Convergence tolerance must be 0.01-0.50 m")
        if len(set(names))!=len(names):
            raise ValueError("duplicate experiment IDs")
        with self.lock:
            values=[]
            descriptions=[]
            for name in names:
                folder=self._safe_folder(name)
                series=self._full_error_series(folder)
                summary=read_json(folder/"summary.json") or {}
                result=summary.get("results") or {}
                observed=integrate_squared_error(series)
                settled=convergence_time(series,tolerance_m,
                                         minimum_settle_s=1.0)
                # Heading error is measured against the local path tangent,
                # in radians. Use the SAME saved GT timestamps as lateral
                # metrics; never replace absent legacy data with zero.
                heading_series=[
                    (p["sim_s"],math.radians(p["heading_error_deg"]))
                    for p in series if "heading_error_deg" in p]
                heading_observed=integrate_squared_error(heading_series)
                settings=read_json(folder/"config_snapshot.json") or {}
                yaw_deg=(settings.get("shared") or {}).get(
                    "goal_yaw_tolerance_deg",9.17)
                if (type(yaw_deg) not in (int,float) or
                        not math.isfinite(yaw_deg) or not 1<=yaw_deg<=45):
                    yaw_deg=9.17
                yaw_tolerance=math.radians(yaw_deg)
                heading_settled=(convergence_time(
                    heading_series,yaw_tolerance,minimum_settle_s=1.0,
                    maximum_tolerance=math.pi)
                    if len(heading_series)>=2 else None)
                phases=summary.get("phases") or {}
                descriptions.append(summary)
                values.append({
                    "name":name,"path":summary.get("path"),
                    "controller":summary.get("controller"),
                    "status":summary.get("status"),
                    "initial_pose_label":(
                        (read_json(folder/"batch_group.json") or {}).get("pose")
                        if (folder/"batch_group.json").is_file()
                        and not (folder/"batch_group.json").is_symlink()
                        else None),
                    "start_pose":summary.get("start_pose"),
                    "rmse_m":round(observed["rmse_m"],6)
                        if observed["rmse_m"] is not None else None,
                    "ise_m2_s":round(observed["ise_m2_s"],7),
                    "settling_sim_s":settled,
                    "convergence_sim_s":settled,
                    "converged":settled is not None,
                    "observed_duration_sim_s":round(
                        observed["duration_sim_s"],5),
                    "duration_sim_s":summary.get("total_duration_sim_s",
                        result.get("elapsed_sim_s",observed["duration_sim_s"])),
                    "initial_heading_sim_s":(phases.get("initial_heading") or {}).get(
                        "duration_sim_s",0.0),
                    "follow_path_sim_s":summary.get("follow_path_duration_sim_s"),
                    "terminal_heading_sim_s":(phases.get("terminal_heading") or {}).get(
                        "duration_sim_s",0.0),
                    "heading_rmse_deg":(
                        round(math.degrees(heading_observed["rmse_m"]),5)
                        if heading_observed["rmse_m"] is not None else None),
                    "heading_ise_rad2_s":(
                        round(heading_observed["ise_m2_s"],7)
                        if heading_observed["duration_sim_s"]>0 else None),
                    "heading_settling_sim_s":heading_settled,
                    "heading_tolerance_deg":float(yaw_deg),
                    "excluded_gt_gaps":observed["gap_count"],
                    "full_resolution":result.get("plot_full_resolution") is True,
                    "summary_rmse_m":result.get("cross_track_rmse_m"),
                })
            return {
                "convergence_tolerance_m":float(tolerance_m),
                "minimum_settle_sim_s":1.0,
                "method":"full_run_sim_time_trapezoidal_ise",
                "all_full_resolution":all(r["full_resolution"] for r in values),
                "same_path":len({r.get("path") for r in descriptions})==1,
                "same_start_pose":len({json.dumps(r.get("start_pose"),sort_keys=True)
                                       for r in descriptions})==1,
                "same_reference_speed":len({r.get("requested_speed_mps")
                                             for r in descriptions})==1,
                "runs":values,
            }

    def batch_performance(self,batch_id,tolerance_m=.05):
        """Compare saved runs only within the same batch, path and start pose."""
        if not isinstance(batch_id,str) or not re.fullmatch(r"[a-zA-Z0-9_-]{1,64}",batch_id):
            raise ValueError("Invalid batch ID")
        if (type(tolerance_m) not in (float,int) or
                not math.isfinite(tolerance_m) or not .01<=tolerance_m<=.50):
            raise ValueError("Convergence tolerance must be 0.01-0.50 m")
        with self.lock:
            rows=[r for r in self._history_rows()
                  if isinstance(r.get("batch"),dict) and r["batch"].get("id")==batch_id]
        if not rows:
            raise FileNotFoundError("Saved batch not found")
        if len(rows)>200:
            raise ValueError("Batch exceeds the 200-run limit")
        groups={}
        keys=("rmse_m","ise_m2_s","settling_sim_s","heading_rmse_deg",
              "heading_ise_rad2_s","heading_settling_sim_s")
        for row in rows:
            summary=row["summary"]
            pose=row["batch"].get("pose")
            path=summary.get("path") or row["batch"].get("path")
            start=summary.get("start_pose")
            # A pose label alone is not proof of identical initial conditions.
            key=(pose,path,json.dumps(start,sort_keys=True))
            group=groups.setdefault(key,{"pose":pose,"path":path,"start_pose":start,
                                          "runs":[]})
            metric={"name":row["name"],"controller":summary.get("controller"),
                    "status":summary.get("status"),"error":summary.get("error")}
            if row["has_trace"] and summary.get("status") in ("success","error","cancelled"):
                try:
                    metric.update(self.history_comparison([row["name"]],tolerance_m)["runs"][0])
                except (FileNotFoundError,ValueError,OSError) as exc:
                    metric["metrics_error"]=str(exc)
            group["runs"].append(metric)
        for group in groups.values():
            best={}
            eligible=[r for r in group["runs"] if r.get("status")=="success"]
            for key in keys:
                values=[r[key] for r in eligible
                        if type(r.get(key)) in (int,float) and math.isfinite(r[key])
                        and r.get("rmse_m") is not None
                        and (not key.startswith("heading_") or r.get("heading_rmse_deg") is not None)]
                if values:
                    best[key]=min(values)
            group["best"]=best
        return {"batch_id":batch_id,"tolerance_m":float(tolerance_m),
                "groups":list(groups.values())}

    def history_timeline(self,name):
        """Read-only replay of robot, reference and SMC telemetry."""
        with self.lock:
            folder=self._safe_folder(name)
            path=folder/"timeline.json"
            if path.is_symlink() or not path.is_file():
                raise FileNotFoundError("Detailed timeline unavailable for this older run")
            if path.stat().st_size>12_000_000:
                raise ValueError("Tracking timeline exceeds size limit")
            frames=read_json(path)
            if not isinstance(frames,list):
                raise ValueError("Malformed tracking timeline")
            summary=read_json(folder/"summary.json") or {}
            data=[]
            for frame in frames:
                if not isinstance(frame,dict) or not isinstance(frame.get("ref"),dict):
                    continue
                time_value=frame.get("t")
                if type(time_value) not in (int,float) or not math.isfinite(time_value) or time_value<0:
                    continue
                data.append(frame)
            # An early-aborted trial may have just one real pose sample.
            # It is inspectable, but does not establish tracking metrics.
            if not data:
                raise ValueError(summary.get("error") or "Saved run has no usable timeline frames")
            if len(data)>2500:
                last=data[-1]
                stride=math.ceil((len(data)-1)/2499)
                data=data[::stride]
                if data[-1]["t"]!=last["t"]:data.append(last)
            config=read_json(folder/"config_snapshot.json") or {}
            reference=read_json(folder/"reference.json") or {}
            return {"name":name,"controller":summary.get("controller"),
                    "config":config,"reference":reference,"frames":data,
                    "phases":summary.get("phases") or {},
                    "start_sim_s":summary.get("start_sim_s"),
                    "follow_path_start_sim_s":summary.get("follow_path_start_sim_s"),
                    "follow_path_end_sim_s":summary.get("follow_path_end_sim_s")}

    def delete(self,body):
        with self.lock:
            if running(self.trial):
                raise RuntimeError("Stop tracking before deleting experiments")
            if body.get("confirm") is not True:
                raise ValueError("Confirm experiment deletion")
            folder=self._safe_folder(body.get("name"))
            shutil.rmtree(folder)
            if self.run_dir==folder:
                self.run_dir=None;self.run_log=None
            return {"deleted":folder.name}

    def delete_batch(self,body):
        """Delete only runs whose validated metadata has this exact batch ID."""
        with self.lock:
            if running(self.trial):
                raise RuntimeError("Stop tracking before deleting a batch")
            if not isinstance(body,dict) or body.get("confirm") is not True:
                raise ValueError("Confirm permanent batch deletion")
            batch_id=body.get("batch_id")
            if (not isinstance(batch_id,str) or
                    not re.fullmatch(r"[a-zA-Z0-9_-]{1,64}",batch_id)):
                raise ValueError("Invalid batch ID")
            # Resolve and check all candidate paths before deleting any.
            names=[row["name"] for row in self._history_rows()
                   if isinstance(row.get("batch"),dict)
                   and row["batch"].get("id")==batch_id]
            if not names:
                raise FileNotFoundError("Batch not found")
            folders=[self._safe_folder(name) for name in names]
            for folder in folders:
                shutil.rmtree(folder)
            if self.run_dir in folders:
                self.run_dir=None
                self.run_log=None
            return {"batch_id":batch_id,"deleted":len(folders)}

    def clear_history(self,body):
        with self.lock:
            if running(self.trial):
                raise RuntimeError("Stop tracking before deleting experiments")
            if body.get("confirm") is not True:
                raise ValueError("Confirm clearing tracking history")
            names=[entry["name"] for entry in self._history_rows()]
            for name in names:shutil.rmtree(self._safe_folder(name))
            if self.run_dir is not None and self.run_dir.name in names:
                self.run_dir=None;self.run_log=None
            return {"deleted":len(names)}

    def _stack_start(self,checked):
        if running(self.stack):
            raise RuntimeError("Tracker simulator is already running")
        self.env=lab_python_environment(ROOT)
        preflight(self.env)
        self.domain_id,self.occupied_domains=choose_tracking_domain(self.env)
        self.partition=f"scrobot_tracker_lab_{self.domain_id}_{uuid.uuid4().hex[:8]}"
        self.env["ROS_DOMAIN_ID"]=str(self.domain_id)
        self.env["GZ_PARTITION"]=self.partition
        self.root.mkdir(parents=True,exist_ok=True)
        self.active_dir=self.root/"_tracking_active"
        self.active_dir.mkdir(parents=True,exist_ok=True)
        self.applied_rtf=speed_get("nav2")
        world=write_world(self.active_dir/"tracking_flat_world.sdf",self.applied_rtf)
        profiles=generate(checked,self.active_dir)
        physics=profiles["inputs"]["mobility"]["physics"]
        motor=profiles["inputs"]["mobility"]["motor"]
        odom=profiles["inputs"]["odometry"]
        pose=initial_pose(checked)
        (self.active_dir/"reference.json").write_text(
            json.dumps({"points":reference(checked["path"])}))
        (self.active_dir/"config_snapshot.json").write_text(
            json.dumps({**checked,"resolved_pose":pose,
                        "max_rtf":self.applied_rtf},indent=2))
        (self.active_dir/"health.json").unlink(missing_ok=True)
        self.settings_at_launch=deepcopy(checked)
        self.gui=GazeboGUI(self.active_dir/"gazebo_gui.log",
                          env=self.env,cwd=ROOT)
        args=["ros2","launch",str(LAUNCH),
              "world:="+str(world),
              "path_json:="+str(self.active_dir/"reference.json"),
              "monitor_file:="+str(self.active_dir/"health.json"),
              "nav2_params:="+profiles["nav2_params"],
              "controller_params:="+profiles["controller_params"],
              "robot_x:="+str(pose["x"]),"robot_y:="+str(pose["y"]),
              "robot_yaw:="+str(math.radians(pose["yaw_deg"])),
              "ground_truth_rate_hz:="+str(odom["ground_truth_hz"]),
              "enable_motor_response:="+("true" if motor["model"]=="first_order" else "false"),
              "motor_max_rpm:="+str(capabilities()["wheel_max_rpm"]),
              "motor_accel_rpmps:="+str(capabilities()["wheel_max_rpm_per_s"])]
        args.extend(f"{name}:={value}" for name,value in physics.items())
        args.extend(f"{name}:={motor[name]}" for name in (
            "tau_left","tau_right","gain_left","gain_right"))
        self.stack_log=self.active_dir/"stack.log"
        with self.stack_log.open("w") as logfile:
            self.stack=subprocess.Popen(args,env=self.env,cwd=ROOT,
                stdout=logfile,stderr=subprocess.STDOUT,start_new_session=True)
        self.started_at=time.time()
        self.started_monotonic=time.monotonic()
        return self.status()

    def start(self,values):
        with self.lock:
            if running(self.trial):
                raise RuntimeError("Stop current trial before restarting")
            config=deepcopy(validate(values))
            if running(self.stack):
                raise RuntimeError("Simulator is running; use Restart/Reset")
            return self._stack_start(config)

    def reset(self,values):
        with self.lock:
            if running(self.trial):
                raise RuntimeError("Stop current trial before resetting")
            config=deepcopy(validate(values))
            self.stop()
            return self._stack_start(config)

    def run(self,values):
        with self.lock:
            if running(self.trial):raise RuntimeError("Tracking trial already running")
            if not isinstance(values,dict):
                raise ValueError("Expected tracking configuration")
            requested=deepcopy(values)
            batch=requested.pop("__batch",None)
            if batch is not None:
                if not isinstance(batch,dict) or set(batch)!={"id","pose","path"}:
                    raise ValueError("Invalid batch group metadata")
                if (not isinstance(batch["id"],str) or
                    not re.fullmatch(r"[a-zA-Z0-9_-]{1,64}",batch["id"])):
                    raise ValueError("Invalid batch ID")
                if (not isinstance(batch["pose"],str) or
                    not re.fullmatch(r"(Current|[A-Z]{1,3})",batch["pose"])):
                    raise ValueError("Invalid batch pose label")
                if batch["path"]!=requested.get("path"):
                    raise ValueError("Batch path does not match the trial")
            checked=deepcopy(validate(requested))
            # Rebuild the world for EVERY comparison after a trial, guaranteeing
            # identical initial conditions (no teleport physics/odom residue).
            if (not running(self.stack) or self.trial is not None or
                    checked!=self.settings_at_launch):
                self.stop()
                self._stack_start(checked)
            fatal=controller_failure(self.stack_log)
            if fatal:
                raise RuntimeError(fatal)
            self.root.mkdir(parents=True,exist_ok=True)
            self.run_dir=self.root/self._run_id(checked,batch)
            self.run_dir.mkdir()
            if batch is not None:
                (self.run_dir/"batch_group.json").write_text(
                    json.dumps(batch,sort_keys=True))
            session=json.loads((self.active_dir/"config_snapshot.json").read_text())
            path_file=self.run_dir/"config_snapshot.json"
            path_file.write_text(json.dumps(session,indent=2))
            shutil.copyfile(self.active_dir/"reference.json",
                            self.run_dir/"reference.json")
            shutil.copyfile(self.active_dir/"calibration_snapshot.yaml",
                            self.run_dir/"calibration_snapshot.yaml")
            shutil.copyfile(self.active_dir/"tracking_controller.yaml",
                            self.run_dir/"nav2_params_snapshot.yaml")
            self.run_log=self.run_dir/"trial.log"
            command=[sys.executable,str(HERE/"runner.py"),
                     "--config",str(path_file),"--output",str(self.run_dir),
                     "--stack-log",str(self.stack_log)]
            with self.run_log.open("w") as logfile:
                self.trial=subprocess.Popen(command,env=self.env,cwd=HERE.parent,
                    stdout=logfile,stderr=subprocess.STDOUT,start_new_session=True)
            return self.status()

    def abort(self):
        with self.lock:
            interrupt(self.trial)
            return self.status()

    def open_gui(self):
        with self.lock:
            if not running(self.stack):
                raise RuntimeError("Start tracking simulation first")
            self.gui.open()
            return self.status()

    def close_gui(self):
        with self.lock:
            if self.gui:self.gui.close()
            return self.status()

    def open_rviz(self):
        with self.lock:
            if not running(self.stack):
                raise RuntimeError("Start tracking simulation first")
            if running(self.rviz):return self.status()
            dest=self.active_dir/"rviz.log"
            with dest.open("w") as logfile:
                self.rviz=subprocess.Popen(
                    ["rviz2","-d",str(RVIZ),"--ros-args","-p","use_sim_time:=true"],
                    cwd=ROOT,env=self.env,stdout=logfile,
                    stderr=subprocess.STDOUT,start_new_session=True)
            return self.status()

    def close_rviz(self):
        with self.lock:
            interrupt(self.rviz)
            return self.status()

    def stop(self):
        with self.lock:
            # The shared helper terminates the process groups owned directly
            # by this service. The domain/partition sweep remains necessary:
            # ros2 launch can exit while Gazebo/controller descendants survive.
            stop_process(self.trial, timeouts=(5, 2, 1))
            stop_process(self.rviz, timeouts=(3, 2, 1))
            if self.gui:self.gui.close()
            stop_process(self.stack, timeouts=(10, 5, 3))
            self.last_cleanup_count=cleanup_owned_session(
                self.partition,self.domain_id)
            self.sampler.reset()
            self.stack=None
            self.trial=None
            self.rviz=None
            self.applied_rtf=None
            self.domain_id=None
            self.partition=None
            self.occupied_domains={}
            return self.status()

    def status(self):
        with self.lock:
            active=running(self.stack)
            health=read_json(self.active_dir/"health.json") if active and self.active_dir else None
            runtime_contract=runtime_status(
                self.stack,
                started_at=self.started_at,
                started_monotonic=self.started_monotonic,
                checks={
                    "nav2_health": {
                        "ready": health is not None,
                        "message": "Waiting for the Tracker Nav2 health monitor.",
                    },
                },
                error=controller_failure(self.stack_log) if active else None,
                log_ref=self.stack_log,
                startup_timeout_s=90.0,
            )
            summary=read_json(self.run_dir/"summary.json") if self.run_dir else None
            live=read_json(self.run_dir/"live.json") if self.run_dir else None
            return {
                "runtime_contract":runtime_contract,
                "stack_running":active,
                "ros_domain_id":self.domain_id if running(self.stack) else None,
                "gazebo_partition":self.partition if running(self.stack) else None,
                "occupied_ros_domains":self.occupied_domains,
                "last_cleanup_count":self.last_cleanup_count,
                "controller_error":controller_failure(self.stack_log)
                    if running(self.stack) else None,
                "trial_running":running(self.trial),
                "stack_exit_code":self.stack.poll() if self.stack else None,
                "trial_exit_code":self.trial.poll() if self.trial else None,
                "rviz_running":running(self.rviz),
                "gazebo_gui":self.gui.status() if self.gui else {"running":False},
                "run_name":self.run_dir.name if self.run_dir else None,
                "summary":summary,"live":live,
                "health":health,
                "applied_max_rtf":self.applied_rtf,
                "calibration_source":(
                    read_json(self.active_dir/"config_snapshot.json")
                    if running(self.stack) and self.active_dir else None),
                "resources":self.sampler.sample(
                    self.stack.pid if running(self.stack) else None,
                    self.rviz.pid if running(self.rviz) else None),
                "stack_log":log_tail(self.stack_log),
                "trial_log":log_tail(self.run_log),
                "rviz_log":log_tail(self.active_dir/"rviz.log")
                    if self.active_dir else "",
                "gazebo_log":log_tail(self.gui.log_path) if self.gui else "",
            }
