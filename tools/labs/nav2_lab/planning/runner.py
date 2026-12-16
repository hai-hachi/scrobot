#!/usr/bin/env python3
"""Benchmark actual Nav2 ComputePathToPose actions; never commands robot motion."""
import argparse
import hashlib
import json
import math
import signal
import time
import traceback
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from shared.experiment_results import run_metadata, write_result
from copy import deepcopy

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data

from core import PLANNERS, minimum_clearance, path_length, path_turning, validate
from timing import deadline_reason, wall_watchdog

try: import psutil
except ImportError: psutil=None

STOP=False


def cancel_signal(_sig,_frame):
    global STOP
    STOP=True


def seconds(duration):
    return duration.sec+duration.nanosec/1e9


def pose(x,y,yaw_deg,frame="map",stamp=None):
    p=PoseStamped()
    p.header.frame_id=frame
    if stamp is not None:p.header.stamp=stamp
    p.pose.position.x=float(x)
    p.pose.position.y=float(y)
    theta=math.radians(yaw_deg)
    p.pose.orientation.z=math.sin(theta/2)
    p.pose.orientation.w=math.cos(theta/2)
    return p


def costmap_fingerprint(msg):
    if msg is None:return None
    data=bytes((int(x)+256)%256 for x in msg.data)
    h=hashlib.sha256()
    h.update(data)
    h.update(f"{msg.info.width}x{msg.info.height}@{msg.info.resolution}".encode())
    return h.hexdigest()[:16]


class ProcessProfile:
    """Per-request planner_server process delta; NOT isolated plugin RSS."""
    def __init__(self,pid):
        self.process=None
        self.before_cpu=None
        self.before_rss=None
        self.peak_rss=None
        if psutil and pid:
            try:self.process=psutil.Process(int(pid))
            except (psutil.NoSuchProcess,ValueError):pass

    def _sample(self):
        if self.process is None:return None
        try:
            cpu=self.process.cpu_times()
            rss=self.process.memory_info().rss
            self.peak_rss=max(rss,self.peak_rss or 0)
            return cpu.user+cpu.system,rss
        except (psutil.NoSuchProcess,psutil.AccessDenied):
            return None

    def begin(self):
        values=self._sample()
        if values:self.before_cpu,self.before_rss=values

    def end(self):
        values=self._sample()
        if values is None or self.before_cpu is None:
            return {"planner_process_cpu_s":None,"planner_process_rss_mb":None,
                    "planner_process_peak_rss_mb":None,"planner_process_rss_delta_mb":None}
        cpu,rss=values
        return {
            "planner_process_cpu_s":max(0.,cpu-self.before_cpu),
            "planner_process_rss_mb":round(rss/1e6,3),
            "planner_process_peak_rss_mb":round(self.peak_rss/1e6,3),
            "planner_process_rss_delta_mb":round((rss-self.before_rss)/1e6,3),
        }


class PlannerTrial(Node):
    def __init__(self,config):
        super().__init__("nav2_lab_planner_trial",
            parameter_overrides=[Parameter("use_sim_time",Parameter.Type.BOOL,True)],
            automatically_declare_parameters_from_overrides=True)
        self.config=config
        self.map=None
        self.costmap=None
        self.costmap_count=0
        qos_map=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,"/nav2_lab/scene_map",self.on_map,qos_map)
        # Volatile is compatible with either volatile or transient-local costmap publishers.
        qos_costmap=QoSProfile(depth=5,durability=DurabilityPolicy.VOLATILE,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,"/global_costmap/costmap",self.on_costmap,qos_costmap)
        self.client=ActionClient(self,ComputePathToPose,"/compute_path_to_pose")

    def on_map(self,msg):self.map=msg
    def on_costmap(self,msg):
        self.costmap=msg
        self.costmap_count+=1
    def until(self,condition,timeout,label,profiler=None,time_basis="wall"):
        """Wait with explicit time bases: startup=wall, planner=ROS sim time.

        Wall watchdog protects a stalled clock; it is never the benchmark
        deadline when `time_basis='sim'`.
        """
        if time_basis not in ("wall","sim"):
            raise ValueError("Unsupported timeout time base")
        wall_start=time.monotonic()
        sim_start=self.get_clock().now().nanoseconds*1e-9
        last_sim=sim_start
        last_sim_progress_wall=wall_start
        cap=self.config.get("simulation",{}).get("max_rtf",.25)
        while not STOP:
            if profiler:profiler._sample()
            if condition():return
            wall_now=time.monotonic()
            if time_basis=="wall":
                if wall_now-wall_start>=timeout:
                    raise RuntimeError(f"Wall-time readiness timeout: {label}")
            else:
                current_sim=self.get_clock().now().nanoseconds*1e-9
                if current_sim > last_sim + 1e-6:
                    last_sim=current_sim
                    last_sim_progress_wall=wall_now
                # A frozen /clock is not a slow 0.25 RTF simulation.
                # Avoid waiting minutes for a simulated-time timeout.
                if wall_now-last_sim_progress_wall > 12.:
                    raise RuntimeError(f"Planner {label}: /clock stalled for 12 wall seconds")
                reason=deadline_reason(
                    sim_start,current_sim,
                    wall_start,wall_now,timeout,cap)
                if reason:
                    raise RuntimeError(
                        f"Planner {label}: {reason} "
                        f"(limit {timeout} simulated seconds, cap {cap} RTF, "
                        f"wall watchdog {wall_watchdog(timeout,cap):.0f} s)")
            rclpy.spin_once(self,timeout_sec=.06)
        raise RuntimeError("Cancelled")

    def ready(self):
        self.until(lambda:self.map is not None and self.costmap is not None,
                   55,"static map / global costmap never published")
        self.until(lambda:self.client.server_is_ready(),40,
                   "Nav2 compute_path_to_pose action unavailable")
    def plan_one(self,planner,profiler):
        if not self.client.server_is_ready():
            raise RuntimeError("Planner action server is not active")
        values=self.config["planning"]
        goal=ComputePathToPose.Goal()
        stamp=self.get_clock().now().to_msg()
        goal.start=pose(**values["start"],stamp=stamp)
        goal.goal=pose(**values["goal"],stamp=stamp)
        goal.use_start=True
        goal.planner_id=planner
        hash_before=costmap_fingerprint(self.costmap)
        # Compute wall duration includes ROS action transport; Nav2 reports its
        # own planning_time separately.
        profiler.begin()
        began=time.monotonic()
        began_sim=self.get_clock().now().nanoseconds*1e-9
        future=self.client.send_goal_async(goal)
        self.until(future.done,5.0,"action goal acknowledgement",profiler,
                   time_basis="sim")
        handle=future.result()
        if not handle or not handle.accepted:
            raise RuntimeError("Planner rejected request")
        result_future=handle.get_result_async()
        try:
            self.until(result_future.done,values["timeout_s"],
                       f"planner {planner}",profiler,time_basis="sim")
        except Exception:
            cancelled=handle.cancel_goal_async()
            for _ in range(15):
                if cancelled.done():break
                rclpy.spin_once(self,timeout_sec=.06)
            raise
        wall=time.monotonic()-began
        simulated=max(0.,self.get_clock().now().nanoseconds*1e-9-began_sim)
        result=result_future.result()
        if result.status!=GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"Action status {result.status}")
        answer=result.result
        if getattr(answer,"error_code",0):
            raise RuntimeError(f"Nav2 planner error {answer.error_code}")
        coords=[(p.pose.position.x,p.pose.position.y) for p in answer.path.poses]
        if not coords:raise RuntimeError("Empty global path")
        return {
            "status":"success","path":coords,"path_points":len(coords),
            "path_yaws":[2*math.atan2(p.pose.orientation.z,p.pose.orientation.w) for p in answer.path.poses],
            "planning_wall_s":round(wall,5),
            "planning_sim_s":round(simulated,5),
            "timeout_basis":"ros_sim",
            "planner_timeout_sim_s":float(values["timeout_s"]),
            "planning_nav2_s":round(seconds(answer.planning_time),5),
            "path_length_m":round(path_length(coords),5),
            "total_turning_rad":round(path_turning(coords),5),
            "min_costmap_lethal_clearance_m":minimum_clearance(coords,self.costmap),
            "costmap_hash_start":hash_before,
            "costmap_hash_end":costmap_fingerprint(self.costmap),
            **profiler.end(),
        }


def write_summary(path,payload):
    target=Path(path)
    if target.name == "summary.json" and isinstance(payload, dict):
        previous=payload.get("run_metadata", {})
        payload["run_metadata"]=run_metadata("nav2", "planner", target.parent.name, outcome="finished" if payload.get("ended_wall_time") else "running", created_at_utc=previous.get("created_at_utc"))
    write_result(target, payload)


def read_scene(path):
    if path is None:return None
    try:return json.loads(path.read_text())
    except (OSError,ValueError):return None


def wait_scene_costmap(node,scene,status_path):
    if scene is None or status_path is None:return
    revision=scene["obstacle_revision"]
    node.until(lambda:(read_scene(status_path) or {}).get("obstacle_revision",-1)>=revision,
               5.0,"virtual scene map publication",time_basis="sim")
    count=node.costmap_count
    node.until(lambda:node.costmap_count>=count+2,5.0,
               "virtual scene costmap refresh",time_basis="sim")


def run(config,run_dir,cache,planner_pid=None,scene_file=None,map_status=None):
    validate(config)
    run_dir=Path(run_dir);run_dir.mkdir(parents=True,exist_ok=True)
    cache=Path(cache);cache.mkdir(parents=True,exist_ok=True)
    selected=list(PLANNERS) if config["planning"]["planner"]=="all" else [config["planning"]["planner"]]
    output={
        "phase":"path_planning","requested":selected,
        "start":config["planning"]["start"],"goal":config["planning"]["goal"],
        "depth_obstacles":config["planning"]["depth_obstacles"],
        "status":"running","started_wall_time":time.time(),
        "max_rtf_cap":config.get("simulation",{}).get("max_rtf",.25),
        "planner_timeout_basis":"ros_sim",
        "resource_note":"CPU delta and RSS are of shared Nav2 planner_server process; plugin allocations are not isolated.",
        "results":{}
    }
    summary=run_dir/"summary.json"
    write_summary(summary,output)
    node=None
    rclpy.init()
    try:
        node=PlannerTrial(config)
        node.ready()
        current=read_scene(scene_file)
        wait_scene_costmap(node,current,map_status)
        revision=current["revision"] if current else None
        output["map_frame"]=node.map.header.frame_id
        output["map_dimensions"]=[node.map.info.width,node.map.info.height]
        if node.map.header.frame_id!="map":
            raise RuntimeError("Static map is not published in court-fixed map frame")
        for name in selected:
            if STOP:raise RuntimeError("Cancelled")
            profiler=ProcessProfile(planner_pid)
            try:
                record=node.plan_one(name,profiler)
                file=run_dir/(name+".json")
                snapshot={"planner":name,"points":record.pop("path"),"frame_id":"map","scene_revision":revision,"yaws":record.pop("path_yaws")}
                file.write_text(json.dumps(snapshot,indent=2))
                cached=cache/(name+".json")
                tmp=cached.with_suffix(".tmp")
                tmp.write_text(json.dumps(snapshot))
                tmp.replace(cached)
                output["results"][name]=record
            except Exception as exc:
                output["results"][name]={"status":"error","error":str(exc),**profiler.end()}
                (cache/(name+".json")).unlink(missing_ok=True)
            write_summary(summary,output)
        fingerprints=[v["costmap_hash_start"] for v in output["results"].values()
                      if v["status"]=="success"]
        output["costmap_consistent"]=len(set(fingerprints))<=1
        output["status"]="success" if all(
            v["status"]=="success" for v in output["results"].values()) else "partial"
    except Exception as exc:
        output["status"]="cancelled" if STOP else "error"
        output["error"]=str(exc)
        if not STOP:traceback.print_exc()
    finally:
        output["ended_wall_time"]=time.time()
        write_summary(summary,output)
        if node:node.destroy_node()
        rclpy.shutdown()
    return 0 if output["status"]=="success" else 1


def run_live(config, run_dir, cache, interval_s, planner_pid=None,scene_file=None,map_status=None):
    """Continuously recompute all three Nav2 paths from the latest costmap."""
    validate(config)
    interval=float(interval_s)
    if not math.isfinite(interval) or not .5<=interval<=10.0:
        raise ValueError("Live replanning interval must be 0.5–10 seconds")
    run_dir=Path(run_dir);run_dir.mkdir(parents=True,exist_ok=True)
    cache=Path(cache);cache.mkdir(parents=True,exist_ok=True)
    names=list(PLANNERS)
    output={
        "phase":"live_path_planning","mode":"live","requested":names,
        "start":config["planning"]["start"],"goal":config["planning"]["goal"],
        "depth_obstacles":config["planning"]["depth_obstacles"],
        "interval_s":interval,"interval_time_basis":"ros_sim","cycle":0,"completed_cycles":0,
        "status":"starting","started_wall_time":time.time(),
        "max_rtf_cap":config.get("simulation",{}).get("max_rtf",.25),
        "planner_timeout_basis":"ros_sim",
        "resource_note":"CPU/RSS includes shared planner_server callbacks and costmap; plugin memory is not isolated.",
        "counts":{name:{"success":0,"failure":0} for name in names},
        "results":{},
    }
    summary=run_dir/"summary.json"
    write_summary(summary,output)
    node=None
    rclpy.init()
    try:
        node=PlannerTrial(config)
        node.ready()
        if node.map.header.frame_id!="map":
            raise RuntimeError("Static map is not in court-fixed map frame")
        output["map_frame"]=node.map.header.frame_id
        output["map_dimensions"]=[node.map.info.width,node.map.info.height]
        output["status"]="running"
        last_obstacle_revision=None
        while not STOP:
            current=read_scene(scene_file)
            revision=current["revision"] if current else None
            if current:
                if current["obstacle_revision"]!=last_obstacle_revision:
                    wait_scene_costmap(node,current,map_status)
                    last_obstacle_revision=current["obstacle_revision"]
                node.config["planning"]["start"]=deepcopy(current["robot"])
                node.config["planning"]["goal"]=deepcopy(current["goal"])
                output["start"]=deepcopy(current["robot"])
                output["goal"]=deepcopy(current["goal"])
                output["scene_revision"]=revision
            started=time.monotonic()  # CPU/ROS action profile remains wall time.
            started_sim=node.get_clock().now().nanoseconds * 1e-9
            output["cycle"]+=1
            hashes=[]
            output["results"]={}
            for name in names:
                if STOP or (current and (read_scene(scene_file) or {}).get("revision")!=revision):break
                profiler=ProcessProfile(planner_pid)
                try:
                    record=node.plan_one(name,profiler)
                    if current and (read_scene(scene_file) or {}).get("revision")!=revision:break
                    snapshot={"planner":name,"points":record.pop("path"),"frame_id":"map","scene_revision":revision,"yaws":record.pop("path_yaws")}
                    output["results"][name]=record
                    output["counts"][name]["success"]+=1
                    (run_dir/(name+".json")).write_text(json.dumps(snapshot))
                    cached=cache/(name+".json")
                    tmp=cached.with_suffix(".tmp")
                    tmp.write_text(json.dumps(snapshot))
                    tmp.replace(cached)
                    hashes.append(record["costmap_hash_start"])
                except Exception as exc:
                    output["results"][name]={"status":"error","error":str(exc),
                                             **profiler.end()}
                    output["counts"][name]["failure"]+=1
                    (cache/(name+".json")).unlink(missing_ok=True)
                output["last_planner"]=name
                output["last_updated_wall_time"]=time.time()
                write_summary(summary,output)
            if STOP:break
            if current and (read_scene(scene_file) or {}).get("revision")!=revision:continue
            output["completed_cycles"]+=1
            output["costmap_consistent"]=len(set(hashes))<=1
            output["last_cycle_wall_s"]=round(time.monotonic()-started,3)
            output["last_updated_wall_time"]=time.time()
            write_summary(summary,output)
            # Plan at a configured interval in simulated seconds, independent
            # of Gazebo RTF. Never pile up requests when a cycle overruns.
            remaining=started_sim+interval - node.get_clock().now().nanoseconds * 1e-9
            while not STOP and remaining>0:
                if current and (read_scene(scene_file) or {}).get("revision")!=revision:break
                rclpy.spin_once(node,timeout_sec=min(.1,max(0.005,remaining)))
                remaining=started_sim+interval - node.get_clock().now().nanoseconds * 1e-9
        output["status"]="stopped"
    except Exception as exc:
        output["status"]="stopped" if STOP else "error"
        if not STOP:
            output["error"]=str(exc)
            traceback.print_exc()
    finally:
        output["ended_wall_time"]=time.time()
        write_summary(summary,output)
        if node:node.destroy_node()
        rclpy.shutdown()
    return 0 if output["status"]=="stopped" else 1


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--config",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--cache",required=True,type=Path)
    parser.add_argument("--planner-pid",type=int)
    parser.add_argument("--scene-file",type=Path)
    parser.add_argument("--map-status",type=Path)
    parser.add_argument("--live-interval-s",type=float,default=None,
                        help="Replan all three plugins every N simulated seconds (minimum cycle period)")
    a=parser.parse_args()
    signal.signal(signal.SIGINT,cancel_signal)
    signal.signal(signal.SIGTERM,cancel_signal)
    settings=yaml.safe_load(a.config.read_text())
    if a.live_interval_s is not None:
        raise SystemExit(run_live(settings,a.output,a.cache,
                                  a.live_interval_s,a.planner_pid,a.scene_file,a.map_status))
    raise SystemExit(run(settings,a.output,a.cache,a.planner_pid,a.scene_file,a.map_status))


if __name__=="__main__":main()
