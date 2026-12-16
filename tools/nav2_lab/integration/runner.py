#!/usr/bin/env python3
"""Real physical Nav2 planner/controller trial in Gazebo.

Every run uses one planner and one controller, with the same spawn, goal,
calibration, physical wheel envelope and case geometry. Dynamic cases replan
while moving; the last accepted FollowPath path becomes the error reference.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from shared.experiment_results import run_metadata, write_result
import signal
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from integration.metrics import GoalPoseMetrics, distance_to_goal, within_goal_tolerance
from integration.convergence import SteadyStateMonitor
from integration.failure import classify_failure
from integration.controller_diagnostics import describe_follow_path
from integration.collisions import CollisionMonitor

from integration.service import PLANNERS, SMC
from tracking.core import wrap
from tracking.health import controller_failure

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as NavPath
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Float64MultiArray
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import ComputePathToPose, FollowPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


class GoalToleranceReached(Exception):
    """The physical goal pose is inside both completion tolerances."""


class SteadyStateFailure(RuntimeError):
    """The robot stopped moving before satisfying both tolerances."""


STOP=False
def stop_signal(*_):
    global STOP
    STOP=True


def atomic_json(path,document):
    target=Path(path)
    if target.name == "summary.json" and isinstance(document, dict):
        previous=document.get("run_metadata", {})
        document["run_metadata"]=run_metadata("nav2", "integration", target.parent.name, outcome=document.get("status", "unknown"), created_at_utc=previous.get("created_at_utc"))
    write_result(target, document)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def pose_stamped(x,y,heading,stamp):
    p=PoseStamped()
    p.header.frame_id="map"
    p.header.stamp=stamp
    p.pose.position.x=float(x)
    p.pose.position.y=float(y)
    p.pose.orientation.z=math.sin(heading/2)
    p.pose.orientation.w=math.cos(heading/2)
    return p


def path_points(path):
    return [(p.pose.position.x,p.pose.position.y) for p in path.poses]


def serialized_path(path):
    return [{"x":float(p.pose.position.x),"y":float(p.pose.position.y),
             "yaw":float(yaw(p.pose.orientation))} for p in path.poses]


def path_from_snapshot(snapshot,stamp):
    if not isinstance(snapshot,list) or len(snapshot)<2:
        raise ValueError("Shared initial path requires two or more poses")
    path=NavPath()
    path.header.frame_id="map"
    path.header.stamp=stamp
    for sample in snapshot:
        if not isinstance(sample,dict) or set(sample)!={"x","y","yaw"}:
            raise ValueError("Invalid shared initial path waypoint")
        values=[sample["x"],sample["y"],sample["yaw"]]
        if not all(type(v) in (int,float) and math.isfinite(v) for v in values):
            raise ValueError("Non-finite shared initial path waypoint")
        path.poses.append(pose_stamped(*values,stamp))
    if not any(math.dist(a,b)>1e-6 for a,b in
               zip(path_points(path),path_points(path)[1:])):
        raise ValueError("Shared initial path has no nonzero segment")
    return path


def wrench_message(force_n,angle_deg,torque_nm):
    angle=math.radians(angle_deg)
    fx=force_n*math.cos(angle)
    fy=force_n*math.sin(angle)
    return ('entity: {name: "scrobot", type: MODEL}, '
            'wrench: {force: {x: %.9g, y: %.9g, z: 0}, '
            'torque: {x: 0, y: 0, z: %.9g}}' % (fx,fy,torque_nm))


class Trial(Node):
    def __init__(self,job,output,stack_log=None):
        super().__init__("nav2_integration_trial",
            parameter_overrides=[Parameter("use_sim_time",Parameter.Type.BOOL,True)],
            automatically_declare_parameters_from_overrides=True)
        self.job=job
        self.output=Path(output)
        self.stack_log=Path(stack_log) if stack_log else None
        self.controller_log_start=(self.stack_log.stat().st_size
             if self.stack_log is not None and self.stack_log.is_file() else 0)
        self.planner=ActionClient(self,ComputePathToPose,"/compute_path_to_pose")
        self.controller=ActionClient(self,FollowPath,"/follow_path")
        self.planner_state="unavailable"
        self.controller_state="unavailable"
        self.planner_lifecycle=self.create_client(GetState,"/planner_server/get_state")
        self.controller_lifecycle=self.create_client(GetState,"/controller_server/get_state")
        self.lifecycle_pending={}
        self.create_timer(.4,self.poll_lifecycle)
        self.paths=self.create_publisher(NavPath,"/nav2_lab/integration/active_path",10)
        self.trail_pub=self.create_publisher(NavPath,"/nav2_lab/integration/trajectory",10)
        self.trail=NavPath()
        self.trail.header.frame_id="map"
        self.last_trail_sample=None
        self.create_timer(.5,self.publish_trail)
        self.cmd=self.create_publisher(TwistStamped,"/tracker/cmd_vel_raw",10)
        self.create_subscription(Odometry,"/evaluation/ground_truth_odom",
                                 self.on_gt,qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray,"/tracker/smc_diagnostics",
                                 self.on_smc_diag,10)
        self.create_subscription(TwistStamped,"/tracker/cmd_vel_raw",
                                 self.on_cmd,10)
        self.create_subscription(Contacts,"/nav2_lab/integration/contacts",
                                 self.on_contacts,qos_profile_sensor_data)
        self.collisions=CollisionMonitor(job.get("obstacle_count",0))
        self.latest_command=None
        self.latest_smc_request=None
        self.velocity_series=[]
        self.gt_count=0
        self.latest_gt=None
        self.latest_gt_wall=0.
        self.phase=None
        self.phase_wall=0.
        self.phase_sim=None
        self.smc_diag_samples=0
        self.singularity_counts={"events":0,"clamps":0,"crossings":0}
        self.metrics=GoalPoseMetrics(
            job["goal"],start=job["start"],
            xy_tolerance_m=job["completion_tolerance"]["position_m"])
        self.steady_monitor=SteadyStateMonitor(
            job["goal"],job["completion_tolerance"],job["steady_state_timeout_s"])
        self.steady_failure=None
        self.execution_stage="startup"
        self.active=False
        self.result_handle=None
        self.result_future=None
        self.start_sim=None
        self.last_clock=None
        self.last_clock_wall=time.monotonic()
        self.last_write_wall=0.
        self.freeze_replans=False
        self.next_replan=None
        self.wrench_applied=False
        self.wrench_cleared=False
        self.wrench_event=None
        self.events=[]
        self.record={
            "run_key":job["run_key"],"case":job["case"],
            "planner":job["planner"],"controller":job["controller_label"],
            "controller_id":job["controller_id"],
            "batch_id":job["batch_id"],
            "status":"initializing",
            "disturbance":job["disturbance"],
            "rtf_cap":job["rtf_cap"],
            "rpp_collision_detection":job.get("rpp_collision_detection"),
            "start":job["start"],"goal":job["goal"],
            "replan_interval_s":job["replan_interval_s"],
            "replanning_frozen":False,
            "convergence_target":{"position_m":0.0,"heading_deg":0.0},
            "completion_tolerance":dict(job["completion_tolerance"]),
            "heading_controller_profile":job.get("heading_controller_profile",{}),
            "steady_state_timeout_s":job["steady_state_timeout_s"],
            "failure_reason":None,
            "completion_reason":None,
            "failure_reason":None,
            "failure_source":None,
            "failure_label":None,
            "failure_detail":None,
            "error":None,
        }

    def clock(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_cmd(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if stamp<=0:stamp=self.clock()
        if self.active:
            self.latest_command={"t":stamp,"v":msg.twist.linear.x,
                                 "w":msg.twist.angular.z}

    def on_contacts(self,msg):
        if not self.active or not self.metrics.path:
            return
        new=self.collisions.add(msg.contacts,self.clock(),self.latest_gt,self.start_sim)
        for contact in new:
            # A physical collision is diagnostic only: never change FollowPath
            # outcome or suppress the event on an aborted trial.
            self.events.append({"event":"obstacle_collision",**contact})

    def on_gt(self,msg):
        self.gt_count+=1
        p=msg.pose.pose
        t=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if t<=0:t=self.clock()
        self.latest_gt={"x":p.position.x,"y":p.position.y,"yaw":yaw(p.orientation),
                        "stamp":t}
        self.latest_gt_wall=time.monotonic()
        if self.active and self.metrics.path:
            cmd=self.latest_command
            requested=self.latest_smc_request
            if self.metrics.start_t is None:
                relative_t=0.0
            else:
                relative_t=t-self.metrics.start_t
            sample={"t":round(relative_t,5),
                    "actual_v":round(msg.twist.twist.linear.x,6),
                    "actual_w":round(msg.twist.twist.angular.z,6),
                    "cmd_v":None,"cmd_w":None,
                    "smc_requested_v":None,"smc_requested_w":None}
            # Do not interpolate across missing commands or report a stale
            # command as current; missing values render as gaps in the plot.
            if cmd is not None and 0<=t-cmd["t"]<=0.3:
                sample["cmd_v"]=round(cmd["v"],6)
                sample["cmd_w"]=round(cmd["w"],6)
            if requested is not None and 0<=t-requested["t"]<=0.3:
                sample["smc_requested_v"]=round(requested["v"],6)
                sample["smc_requested_w"]=round(requested["w"],6)
            self.velocity_series.append(sample)
            self.metrics.add(
                t,p.position.x,p.position.y,self.latest_gt["yaw"],
                phase=(self.phase if self.job["controller_id"]!="RPP"
                    and self.phase_sim is not None
                    and abs(t-self.phase_sim)<=0.25 else None))
            failure=self.steady_monitor.add(
                t,p.position.x,p.position.y,self.latest_gt["yaw"])
            if failure is not None:self.steady_failure=failure
            if self.last_trail_sample is None or t-self.last_trail_sample>=.10:
                pt=PoseStamped()
                pt.header.frame_id="map"
                pt.header.stamp=msg.header.stamp
                pt.pose=msg.pose.pose
                self.trail.poses.append(pt)
                self.last_trail_sample=t
                if len(self.trail.poses)>2500:
                    self.trail.poses=self.trail.poses[::2]

    def within_completion(self):
        pose=self.latest_gt
        return bool(self.active and self.metrics.samples and pose and
            within_goal_tolerance(
                pose["x"],pose["y"],pose["yaw"],self.job["goal"],
                self.job["completion_tolerance"]["position_m"],
                math.radians(self.job["completion_tolerance"]["heading_deg"])))

    def check_early_cutoff(self):
        if self.within_completion():
            raise GoalToleranceReached()
        if self.steady_failure is not None:
            raise SteadyStateFailure(
                "Robot remained in steady state outside completion tolerances "
                "for %.2f simulated seconds" %
                self.job["steady_state_timeout_s"])

    def publish_trail(self):
        if self.trail.poses:
            self.trail.header.stamp=self.get_clock().now().to_msg()
            self.trail_pub.publish(self.trail)

    def on_smc_diag(self,msg):
        if len(msg.data)>=23 and self.job["controller_id"]!="RPP":
            self.phase=int(msg.data[20])
            self.phase_sim=float(msg.data[22])
            self.phase_wall=time.monotonic()
            self.smc_diag_samples+=1
            if len(msg.data)>=17:
                self.latest_smc_request={
                    "t":self.phase_sim,"v":float(msg.data[15]),
                    "w":float(msg.data[16])}
            if len(msg.data)>=31:
                counts=tuple(max(0,int(v)) for v in msg.data[28:31])
                # Each Integration trial launches a fresh controller
                # process; count the FIRST diagnostic too, since a guard
                # may already have activated before the first callback.
                self.singularity_counts=dict(zip(
                    ("events","clamps","crossings"),counts))

    def poll_lifecycle(self):
        for name,client in (("planner",self.planner_lifecycle),
                            ("controller",self.controller_lifecycle)):
            if not client.service_is_ready():continue
            future=self.lifecycle_pending.get(name)
            if future is not None:
                if future.done():
                    try:
                        state=future.result().current_state
                        setattr(self,name+"_state",state.label.lower())
                    except Exception:
                        setattr(self,name+"_state","unavailable")
                    self.lifecycle_pending[name]=None
                continue
            self.lifecycle_pending[name]=client.call_async(GetState.Request())

    def check(self,started_wall,started_sim=None,timeout_sim=None):
        if STOP:raise RuntimeError("Integration run cancelled")
        now=time.monotonic()
        if self.stack_log and now-self.last_write_wall>=.5:
            error=controller_failure(self.stack_log)
            if error:raise RuntimeError(error)
        if now-started_wall>max(150.,3*(timeout_sim or 30.)/max(.10,self.job["rtf_cap"])):
            raise RuntimeError("Integration wall-clock watchdog exceeded")
        t=self.clock()
        if self.last_clock is not None and t>self.last_clock+1e-6:
            self.last_clock_wall=now
        if self.last_clock is not None and t<self.last_clock-.01:
            raise RuntimeError("Gazebo simulation clock reset during navigation")
        self.last_clock=t
        if t>0 and now-self.last_clock_wall>12.:
            raise RuntimeError("Gazebo /clock stalled")
        if started_sim is not None and timeout_sim is not None and t-started_sim>timeout_sim:
            raise RuntimeError("Integration simulated-time deadline exceeded")

    def until(self,predicate,timeout_wall=150.,timeout_sim=None):
        start_wall=time.monotonic()
        start_sim=self.clock()
        while not predicate():
            self.check(start_wall,start_sim,timeout_sim)
            if time.monotonic()-start_wall>timeout_wall and timeout_sim is None:
                raise RuntimeError("Navigation startup timed out")
            rclpy.spin_once(self,timeout_sec=.05)
            if self.active:self.check_early_cutoff()
            # A long replanning action must not delay the scheduled force.
            if self.active and self.start_sim is not None:
                self.disturbance_tick()
            self.write_progress()

    def live(self):
        metrics=self.metrics.summary(
            max(0.,self.clock()-self.start_sim) if self.start_sim is not None else None)
        return {**self.record,**metrics,"sim_time_s":self.clock(),
                "ground_truth_samples":self.gt_count,
                **self.collisions.summary(),
                "planner_state":self.planner_state,
                "controller_state":self.controller_state,
                "smc_phase":self.phase if self.job["controller_id"]!="RPP" else None,
                "smc_diag_samples":self.smc_diag_samples,
                "singularity_encountered":self.singularity_counts["events"]>0,
                "singularity_events":self.singularity_counts["events"],
                "singularity_clamps":self.singularity_counts["clamps"],
                "singularity_crossings":self.singularity_counts["crossings"],
                "steady_state":self.steady_failure,
                "events":self.events[-25:]}

    def write_progress(self,force=False):
        now=time.monotonic()
        if not force and now-self.last_write_wall<.35:return
        self.last_write_wall=now
        atomic_json(self.output/"live.json",self.live())

    def plan(self,start=None):
        self.execution_stage="replanning" if self.active else "planning"
        p=self.latest_gt if start is None else start
        if p is None:raise RuntimeError("No Gazebo ground-truth start pose")
        stamp=self.get_clock().now().to_msg()
        request=ComputePathToPose.Goal()
        request.start=pose_stamped(p["x"],p["y"],p["yaw"],stamp)
        goal=self.job["goal"]
        request.goal=pose_stamped(goal["x"],goal["y"],
                                  math.radians(goal["yaw_deg"]),stamp)
        request.planner_id=self.job["planner"]
        request.use_start=True
        pending=self.planner.send_goal_async(request)
        self.until(pending.done,timeout_sim=8.)
        handle=pending.result()
        if handle is None or not handle.accepted:
            raise RuntimeError("Planner rejected "+self.job["planner"])
        result_future=handle.get_result_async()
        self.until(result_future.done,timeout_sim=30.)
        result=result_future.result()
        if result is None or result.status!=GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError("Planner failed (status %s)" %
                               (result.status if result else "unknown"))
        path=result.result.path
        if len(path.poses)<2:
            raise RuntimeError("Planner returned fewer than two poses")
        # All controllers receive the same requested terminal heading;
        # the geometric final segment tangent remains independent.
        final=path.poses[-1].pose.orientation
        terminal=math.radians(goal["yaw_deg"])
        final.z=math.sin(terminal/2)
        final.w=math.cos(terminal/2)
        final.x=final.y=0.
        return path

    def follow(self,path):
        self.execution_stage="follow_path"
        goal=FollowPath.Goal()
        goal.path=path
        goal.controller_id=self.job["controller_id"]
        goal.goal_checker_id="goal_checker"
        goal.progress_checker_id="progress_checker"
        pending=self.controller.send_goal_async(goal)
        self.until(pending.done,timeout_sim=8.)
        handle=pending.result()
        if handle is None or not handle.accepted:
            raise RuntimeError("FollowPath rejected controller "+goal.controller_id)
        # The previous goal was preempted, not an additional successful run.
        self.result_handle=handle
        self.result_future=handle.get_result_async()
        self.metrics.accept_path(path_points(path),self.clock())
        self.paths.publish(path)
        self.events.append({"event":"path_accepted","sim_s":self.clock(),
                            "version":self.metrics.version})
        self.execution_stage="navigation"

    def publish_wrench(self,clear=False):
        world="/world/badminton_court/wrench"
        if clear:
            command=["gz","topic","-t",world+"/clear","-m","gz.msgs.Entity",
                     "-p",'name: "scrobot", type: MODEL']
        else:
            d=self.job["disturbance"]
            command=["gz","topic","-t",world+"/persistent",
                     "-m","gz.msgs.EntityWrench",
                     "-p",wrench_message(d["force_n"],d["direction_deg"],d["torque_nm"])]
        proc=subprocess.run(command,capture_output=True,text=True,timeout=7,
                            check=False)
        if proc.returncode:
            raise RuntimeError("Gazebo wrench publish failed: "+
                               (proc.stderr or proc.stdout)[-500:])

    def disturbance_tick(self):
        d=self.job["disturbance"]
        if not d["enabled"] or self.start_sim is None:return
        elapsed=self.clock()-self.start_sim
        if not self.wrench_applied and elapsed>=d["delay_s"]:
            self.publish_wrench()
            self.wrench_applied=True
            self.wrench_event=self.clock()
            self.events.append({"event":"wrench_start","sim_s":self.wrench_event})
        if self.wrench_applied and not self.wrench_cleared and (
                elapsed>=d["delay_s"]+d["duration_s"]):
            self.publish_wrench(clear=True)
            self.wrench_cleared=True
            self.events.append({"event":"wrench_clear","sim_s":self.clock()})

    def navigate(self):
        # Controller service readiness alone is insufficient: require ACTIVE
        # lifecycle, actual ground truth, and both Nav2 action servers.
        self.until(lambda:
                   self.gt_count>=4 and self.latest_gt is not None and
                   self.planner_state=="active" and self.controller_state=="active" and
                   self.planner.server_is_ready() and self.controller.server_is_ready(),
                   timeout_wall=180.)
        saved=self.job.get("initial_path_file")
        if saved:
            first=path_from_snapshot(
                json.loads(Path(saved).read_text(encoding="utf-8")),
                self.get_clock().now().to_msg())
            self.record["initial_path_source"]="paired_RPP"
        else:
            first=self.plan()
            self.record["initial_path_source"]="Nav2_compute_path"
        atomic_json(self.output/"initial_path.json",serialized_path(first))
        self.record["initial_path_length_m"]=sum(
            math.dist(a,b) for a,b in zip(path_points(first),path_points(first)[1:]))
        self.follow(first)
        self.start_sim=self.clock()
        self.active=True
        self.record["status"]="running"
        self.execution_stage="navigation"
        self.next_replan=self.start_sim+self.job["replan_interval_s"]
        self.write_progress(True)
        max_sim=float(self.job["shared"]["max_sim_duration_s"])
        wall_start=time.monotonic()
        while True:
            self.check(wall_start,self.start_sim,max_sim)
            rclpy.spin_once(self,timeout_sec=.05)
            self.disturbance_tick()
            self.check_early_cutoff()
            self.write_progress()
            if self.result_future is not None and self.result_future.done():
                result=self.result_future.result()
                outcome=getattr(result,"result",None) if result else None
                self.record["follow_path_status"]=result.status if result else None
                self.record["follow_path_error_code"]=getattr(outcome,"error_code",None)
                self.record["follow_path_error_msg"]=getattr(outcome,"error_msg","") or ""
                self.record.update(describe_follow_path(
                    self.record["follow_path_error_code"],
                    self.record["follow_path_error_msg"],
                    self.stack_log,self.controller_log_start))
                if result and result.status==GoalStatus.STATUS_SUCCEEDED:
                    pose=self.latest_gt
                    if pose is None or not within_goal_tolerance(
                            pose["x"],pose["y"],pose["yaw"],self.job["goal"],
                            self.job["completion_tolerance"]["position_m"],
                            math.radians(self.job["completion_tolerance"]["heading_deg"])):
                        raise RuntimeError(
                            "Nav2 reported success outside measured ground-truth "
                            "final pose tolerances (%.3f m, %.2f deg)" % (
                                self.job["completion_tolerance"]["position_m"],
                                self.job["completion_tolerance"]["heading_deg"]))
                    self.record["status"]="success"
                    self.record["completion_reason"]="nav2_goal_validated"
                    return
                raise RuntimeError(
                    "FollowPath failed (status %s, error %s): %s" %
                    (self.record["follow_path_status"],
                     self.record["follow_path_error_code"],
                     self.record["follow_path_error_msg"]))
            if not self.latest_gt:continue
            xy=distance_to_goal(self.latest_gt["x"],self.latest_gt["y"],self.job["goal"])
            if xy<=self.job["completion_tolerance"]["position_m"]:
                if not self.freeze_replans:
                    self.freeze_replans=True
                    self.events.append({"event":"replanning_frozen",
                                        "sim_s":self.clock(),"goal_distance_m":xy})
                self.record["replanning_frozen"]=True
            if (self.job["case"]=="dynamic" and not self.freeze_replans and
                    self.clock()>=self.next_replan):
                self.next_replan=self.clock()+self.job["replan_interval_s"]
                try:
                    new_path=self.plan()
                    # A planning request may cross into the goal tolerance.
                    if self.latest_gt and distance_to_goal(
                            self.latest_gt["x"],self.latest_gt["y"],self.job["goal"]
                        )<=self.job["completion_tolerance"]["position_m"]:
                        self.freeze_replans=True
                        self.record["replanning_frozen"]=True
                        continue
                    if self.result_future is not None and self.result_future.done():
                        # Do not preempt an already-completed FollowPath goal.
                        continue
                    self.follow(new_path)
                except SteadyStateFailure:
                    raise
                except GoalToleranceReached:
                    raise
                except RuntimeError as exc:
                    self.events.append({"event":"replan_failed","sim_s":self.clock(),
                                        "reason":str(exc)})
                    # The old accepted FollowPath remains active.
                    # A genuine global planner failure need not abort tracking.

    def execute(self):
        try:
            self.navigate()
        except GoalToleranceReached:
            self.record["status"]="success"
            self.record["completion_reason"]="goal_tolerance"
            self.events.append({"event":"goal_tolerance_reached",
                                "sim_s":self.clock()})
        except SteadyStateFailure as exc:
            self.record["status"]="failed"
            self.record["failure_reason"]="steady_state_timeout"
            self.record["error"]=str(exc)
            self.record.update(classify_failure(str(exc),stage="navigation"))
            self.record["steady_state_diagnostics"]=self.steady_failure
            self.events.append({"event":"steady_state_failed",
                                "sim_s":self.clock(),
                                "details":self.steady_failure})
        except Exception as exc:
            self.record["status"]="cancelled" if STOP else "error"
            self.record["error"]=str(exc)
            self.record.update(classify_failure(
                exc, stage=self.execution_stage, cancelled=STOP,
                nav2_status=self.record.get("follow_path_status"),
                nav2_error_code=self.record.get("follow_path_error_code")))
            if not STOP and self.record.get("follow_path_error_code")==100:
                # Jazzy returns UNKNOWN=100 for generic C++ exceptions
                # without putting e.what() in the FollowPath result.
                # Enrich the saved diagnosis from THIS trial's Nav2 log.
                cause=describe_follow_path(100,
                    self.record.get("follow_path_error_msg",""),
                    self.stack_log,self.controller_log_start)
                self.record.update(cause)
                if cause.get("controller_log_excerpt"):
                    self.record["failure_detail"]=(
                        str(exc)+"\nUnderlying controller_server ERROR log:\n"+
                        cause["controller_log_excerpt"])
                else:
                    self.record["failure_detail"]=(
                        str(exc)+"\nNav2 UNKNOWN=100; no controller_server ERROR "
                        "line captured for this run. Inspect stack.log.")
        finally:
            self.active=False
            if self.wrench_applied and not self.wrench_cleared:
                try:self.publish_wrench(clear=True);self.wrench_cleared=True
                except Exception as exc:
                    self.events.append({"event":"wrench_clear_failed",
                                        "reason":str(exc)})
                    if self.record["status"]=="success":
                        self.record["status"]="error"
                        self.record["error"]="Gazebo wrench clear failed: "+str(exc)
                        self.record.update(classify_failure(
                            self.record["error"],stage="navigation"))
            if (self.result_handle is not None and
                (self.record["status"]!="success" or
                 (self.result_future is not None and
                  not self.result_future.done()))):
                try:
                    cancel=self.result_handle.cancel_goal_async()
                    deadline=time.monotonic()+2.
                    while not cancel.done() and time.monotonic()<deadline:
                        rclpy.spin_once(self,timeout_sec=.05)
                except Exception:pass
            zero=TwistStamped()
            zero.header.stamp=self.get_clock().now().to_msg()
            self.cmd.publish(zero)
            for _ in range(3):rclpy.spin_once(self,timeout_sec=.03)
            elapsed=(max(0.,self.clock()-self.start_sim)
                     if self.start_sim is not None else None)
            self.record.update(self.metrics.summary(
                elapsed if self.record["status"]=="success" else None))
            self.record["elapsed_s"]=elapsed
            self.record["events"]=self.events
            self.record["ground_truth_samples"]=self.gt_count
            self.record.update(self.collisions.summary())
            self.record["smc_diag_samples"]=self.smc_diag_samples
            self.record["singularity_encountered"]=self.singularity_counts["events"]>0
            self.record["singularity_events"]=self.singularity_counts["events"]
            self.record["singularity_clamps"]=self.singularity_counts["clamps"]
            self.record["singularity_crossings"]=self.singularity_counts["crossings"]
            self.record["finished_wall_s"]=time.time()
            if self.record["status"]=="success" and self.metrics.samples<2:
                self.record["status"]="error"
                self.record["error"]="No valid ground-truth position samples"
                self.record.update(classify_failure(
                    self.record["error"],stage="navigation"))
            atomic_json(self.output/"series.json",self.metrics.series)
            atomic_json(self.output/"velocity_series.json",self.velocity_series)
            atomic_json(self.output/"contact_events.json",self.collisions.episodes)
            atomic_json(self.output/"path_history.json",self.metrics.path_history)
            atomic_json(self.output/"summary.json",self.record)
            self.write_progress(True)
        return self.record["status"]=="success"


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--job",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--stack-log",type=Path)
    args=parser.parse_args()
    signal.signal(signal.SIGINT,stop_signal)
    signal.signal(signal.SIGTERM,stop_signal)
    job=json.loads(args.job.read_text())
    rclpy.init()
    node=Trial(job,args.output,args.stack_log)
    try:
        status=node.execute()
        return 0 if status else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main())
