"""ROS 2 recorder and 100 Hz direct-drive test generator for Odometry Lab."""
from __future__ import annotations
from collections import defaultdict
from copy import deepcopy
from pathlib import Path
import math
import sys
import threading
import time

_LABS=Path(__file__).resolve().parents[1]
if str(_LABS) not in sys.path:
    sys.path.insert(0,str(_LABS))
from shared.drive_limits import WheelCommandLimiter,SIM_COMMAND_PERIOD_S

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState, MagneticField
from controller_manager_msgs.srv import ListControllers

from core import (
    SimulationClockGuard, StreamMeter, analyse, duration, interpolate_pose,
    pose_alignment, quaternion_yaw, reference_trajectory, relative_xy_path,
    sequence_command, validate
)


TOPICS = {
    "wheel_odom": "/diff_drive_controller/odom",
    "ekf": "/odometry/filtered",
    "ground_truth": "/evaluation/ground_truth_odom",
    "raw_imu": "/camera/camera/imu",
    "imu_transformed": "/imu/data_raw",
    "imu_orientation": "/imu/data",
    "magnetometer": "/imu/mag",
    "joints": "/joint_states",
}


def timestamp(msg, default):
    if not hasattr(msg, "header"):
        return default
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    return t if t > 0 else default


def yaw_of(orientation):
    return quaternion_yaw((orientation.x, orientation.y,
                           orientation.z, orientation.w))


class OdometryDriver(Node):
    def __init__(self, settings, command_topic="/diff_drive_controller/cmd_vel"):
        super().__init__(
            "odometry_lab_driver",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
            automatically_declare_parameters_from_overrides=True,
        )
        self.lock = threading.RLock()
        self.settings = validate(settings)
        self.command_topic = command_topic
        self.streams = {key: StreamMeter() for key in TOPICS}
        self.history = defaultdict(list)
        self.run_data = defaultdict(list)
        self.state = "idle"
        self.command = (0.0, 0.0)
        self.command_limiter=WheelCommandLimiter()
        self.clock_guard=SimulationClockGuard()
        self.start_at = None
        self.last_time = None
        self.finished = None
        self.run_settings = None
        self.problem = None
        self.latest_pose = None
        self.last_joint_wall = None
        self.pub = self.create_publisher(
            TwistStamped, command_topic, 10
        )
        # diff_drive_controller keeps a subscription while inactive and logs
        # every rejected command. Query lifecycle state before publishing;
        # topic subscriber count alone cannot distinguish inactive state.
        self.controller_client=self.create_client(
            ListControllers,"/controller_manager/list_controllers"
        )
        self.controller_active=False
        self.controller_state="waiting for diff_drive_controller"
        self._controller_probe_future=None
        self._last_controller_probe_wall=0.0
        sensor_qos = QoSProfile(depth=20,
                                reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, cls, callback in (
            ("wheel_odom", Odometry, self.receive_odom),
            ("ekf", Odometry, self.receive_odom),
            ("ground_truth", Odometry, self.receive_odom),
            ("raw_imu", Imu, self.receive_imu),
            ("imu_transformed", Imu, self.receive_imu),
            ("imu_orientation", Imu, self.receive_imu),
            ("magnetometer", MagneticField, self.receive_mag),
            ("joints", JointState, self.receive_joints),
        ):
            self.create_subscription(
                cls, TOPICS[name], lambda msg, n=name, cb=callback: cb(n, msg),
                sensor_qos,
            )
        self.timer = self.create_timer(SIM_COMMAND_PERIOD_S, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def push(self, name, msg, data):
        t=timestamp(msg,self.now())
        if not math.isfinite(t):
            return False
        # A single malformed numeric field must not poison analysis or the
        # strict JSON status response with NaN/Infinity.
        for value in data.values():
            if isinstance(value,(int,float)) and not math.isfinite(float(value)):
                return False
        frame=getattr(getattr(msg,"header",None),"frame_id","")
        with self.lock:
            meter=self.streams[name]
            meter.add(t,frame)
            record={"t":round(t,6),**data}
            self.history[name].append(record)
            if len(self.history[name])>3000:
                del self.history[name][:-3000]
            if self.state in ("pre","running") and self.start_at is not None:
                row={**record,"t":round(t-self.start_at,6)}
                if len(self.run_data[name])<15000:
                    self.run_data[name].append(row)
        return True

    def receive_odom(self, name, msg):
        p=msg.pose.pose.position
        pose=msg.pose.pose
        linear=msg.twist.twist.linear
        angular=msg.twist.twist.angular
        data={
            "x":float(p.x), "y":float(p.y),
            "yaw":yaw_of(pose.orientation),
            "vx":float(linear.x), "vy":float(linear.y),
            "omega":float(angular.z),
            "pose_cov_x":float(msg.pose.covariance[0]),
            "pose_cov_y":float(msg.pose.covariance[7]),
            "pose_cov_yaw":float(msg.pose.covariance[35]),
            "child_frame":msg.child_frame_id,
        }
        accepted=self.push(name,msg,data)
        if accepted and name=="ground_truth":
            with self.lock:
                self.latest_pose=(data["x"],data["y"],data["yaw"])

    def receive_imu(self,name,msg):
        data={
            "gyro_z":float(msg.angular_velocity.z),
            "accel_x":float(msg.linear_acceleration.x),
            "accel_y":float(msg.linear_acceleration.y),
            "accel_z":float(msg.linear_acceleration.z),
            "gyro_cov_z":float(msg.angular_velocity_covariance[8]),
        }
        if name=="imu_orientation":
            if msg.orientation_covariance[0]>=0:
                data["yaw"]=yaw_of(msg.orientation)
                data["yaw_cov"]=float(msg.orientation_covariance[8])
        self.push(name,msg,data)

    def receive_mag(self,name,msg):
        x=float(msg.magnetic_field.x)
        y=float(msg.magnetic_field.y)
        z=float(msg.magnetic_field.z)
        data={
            "field_x_t":x, "field_y_t":y, "field_z_t":z,
            "field_strength_ut":1e6*math.sqrt(x*x+y*y+z*z),
            # A raw magnetic vector angle is NOT a compass heading until the
            # field orientation, declination, axes and hard/soft iron are
            # calibrated. Show the vector, not a false global yaw.
            "raw_field_xy_deg":math.degrees(math.atan2(y,x)),
        }
        self.push(name,msg,data)

    def receive_joints(self,name,msg):
        try:
            l=msg.name.index("left_wheel_joint")
            r=msg.name.index("right_wheel_joint")
            data={"left_rpm":float(msg.velocity[l])*60/(2*math.pi),
                  "right_rpm":float(msg.velocity[r])*60/(2*math.pi)}
        except (IndexError,ValueError,TypeError,OverflowError):
            return
        if not self.push(name,msg,data):
            return
        with self.lock:
            self.last_joint_wall=time.monotonic()

    def _refresh_controller_state(self):
        """Poll controller_manager without blocking the 100 Hz command timer."""
        wall_now=time.monotonic()
        future=self._controller_probe_future
        if future is not None and future.done():
            self._controller_probe_future=None
            try:
                response=future.result()
                active=next((
                    item for item in response.controller
                    if item.name=="diff_drive_controller"
                ),None)
                self.controller_active=(
                    active is not None and active.state.lower()=="active"
                )
                self.controller_state=(
                    active.state if active is not None else
                    "diff_drive_controller not loaded"
                )
            except Exception as exc:
                self.controller_active=False
                self.controller_state="controller state query failed: "+str(exc)

        if (
            self._controller_probe_future is None and
            wall_now-self._last_controller_probe_wall>=0.1
        ):
            self._last_controller_probe_wall=wall_now
            if self.controller_client.service_is_ready():
                try:
                    self._controller_probe_future=self.controller_client.call_async(
                        ListControllers.Request()
                    )
                except Exception as exc:
                    self.controller_active=False
                    self.controller_state="controller state query failed: "+str(exc)
            else:
                self.controller_active=False
                self.controller_state="controller_manager unavailable"
        return self.controller_active

    def send(self,v,omega):
        out=TwistStamped()
        out.header.stamp=self.get_clock().now().to_msg()
        out.header.frame_id="base_link"
        out.twist.linear.x=float(v)
        out.twist.angular.z=float(omega)
        self.pub.publish(out)

    def reset_epoch_streams(self):
        """Discard messages that may have arrived from the previous Gazebo epoch."""
        self.streams={key:StreamMeter() for key in TOPICS}
        self.history=defaultdict(list)
        self.run_data=defaultdict(list)
        self.latest_pose=None
        self.last_joint_wall=None
        self.controller_active=False
        self.controller_state="waiting for diff_drive_controller"
        # Ignore any outstanding response from the previous Gazebo process.
        self._controller_probe_future=None
        self._last_controller_probe_wall=0.0

    def tick(self):
        with self.lock:
            now=self.now()
            clock_event=self.clock_guard.observe(now)
            if clock_event=="waiting":
                # The old controller may already be inactive. Do not publish
                # even a zero command during the restart/clock handshake.
                self.command=(0.0,0.0)
                return
            if clock_event=="expected_reset":
                self.command_limiter.reset()
                # Old sensor callbacks can arrive between the initial batch
                # reset and Gazebo's /clock rewind. Clear them at the epoch
                # boundary so readiness requires samples from the new world.
                self.reset_epoch_streams()
            elif clock_event=="unexpected_reset":
                self.abort_locked("Gazebo clock reset")
                self.command_limiter.reset()
            self.last_time=now
            if not self._refresh_controller_state():
                # Lifecycle subscriptions remain discoverable while inactive;
                # publishing into them generates one warning per timer tick.
                # Hold the output closed until controller_manager reports active.
                self.command=(0.0,0.0)
                if self.state in ("pre","running"):
                    self.abort_locked(
                        "diff_drive_controller became inactive during the experiment"
                    )
                return
            desired_v=desired_omega=0.0
            if self.state in ("pre","running") and self.start_at is not None:
                desired_v,desired_omega,done=sequence_command(
                    self.run_settings,now-self.start_at
                )
                if done:
                    self.finish_locked()
                    desired_v=desired_omega=0.0
                elif now>=self.start_at:
                    self.state="running"
            # The same simulated-time, independent wheel ramp used by NAV2.
            # It also ramps cancelled/completed commands down instead of
            # bypassing the drivetrain acceleration envelope.
            self.command=self.command_limiter.step(desired_v,desired_omega,now)
            self.send(*self.command)

    def start(self,settings):
        clean=validate(settings)
        with self.lock:
            if not self.clock_guard.ready:
                raise RuntimeError("Waiting for Gazebo's new simulation clock after restart")
            if not self.controller_active:
                raise RuntimeError(
                    "diff_drive_controller is not active; wait for controller startup"
                )
            if self.state in ("pre","running"):
                raise RuntimeError("Experiment already running")
            if (self.last_joint_wall is None or
                    time.monotonic()-self.last_joint_wall>1.5):
                raise RuntimeError("No fresh /joint_states; wait for controller startup")
            if self.history["joints"]:
                last=self.history["joints"][-1]
                if max(abs(last["left_rpm"]),abs(last["right_rpm"]))>3:
                    raise RuntimeError("Robot wheels must stop before a new experiment")
            for name,label in (
                ("ground_truth","Gazebo independent ground truth"),
                ("ekf","filtered odometry from /odometry/filtered"),
            ):
                meter=self.streams[name]
                if (meter.count<5 or meter.last_wall is None or
                        time.monotonic()-meter.last_wall>1.5):
                    raise RuntimeError(
                        "Waiting for at least five fresh samples from "+label+
                        "; let the simulation and estimator finish starting."
                    )
            self.settings=clean
            self.run_settings=dict(clean)
            self.state="pre"
            self.problem=None
            self.finished=None
            self.run_data=defaultdict(list)
            self.command_limiter.reset()
            self.start_at=self.now()+clean["pre_s"]
            return {"started":True,"duration_s":round(duration(clean),2),
                    "profile":clean["profile"]}

    def finish_locked(self):
        dataset={key:list(self.run_data[key]) for key in TOPICS}
        # The reference is independent of the physical limiter. Align its
        # time origin to the first shared EKF/Gazebo sample so physical and
        # estimator error groups cover the same motion interval.
        alignment=pose_alignment(
            dataset["ekf"],dataset["ground_truth"],0.0
        )
        alignment_time=alignment["time"] if alignment is not None else 0.0
        reference=reference_trajectory(
            self.run_settings,start_time=alignment_time
        )
        dataset["reference"]=[
            {**row,"t":round(float(row["t"])+alignment_time,6)}
            for row in reference
        ]
        self.finished={
            "settings":dict(self.run_settings),
            "data":dataset,
            "metrics":analyse(dataset),
            "notes":[
                "Comparisons use initial-pose alignment and simulation timestamps.",
                "Wheel-only odometry is raw /diff_drive_controller/odom.",
                "EKF yaw is wheel x/y + IMU yaw and yaw rate; magnetometer is an optional Madgwick input.",
                "No AprilTag correction is active in Odometry Lab.",
            ],
        }
        self.state="complete"

    def abort_locked(self,reason="Operator stop"):
        self.state="aborted"
        self.problem=reason
        # tick() applies the zero target through the wheel acceleration
        # limiter; this is a controlled ramp-down, not an instant bypass.


    def abort(self):
        with self.lock:
            self.abort_locked()

    def reset_for_restart(self):
        with self.lock:
            # Capture the old /clock epoch before the simulator is stopped.
            # The timer remains alive and must not mistake the new world time
            # of zero for an unexpected backward jump.
            self.clock_guard.expect_restart(self.now())
            self.abort_locked("Gazebo restarting")
            self.state="idle"
            self.problem=None
            self.start_at=None
            self.last_time=self.clock_guard.last_time
            self.finished=None
            self.latest_pose=None
            self.last_joint_wall=None
            self.command_limiter.reset()
            self.reset_epoch_streams()

    def note_simulation_process_started(self):
        """Allow the clock guard to accept the new Gazebo epoch."""
        with self.lock:
            self.clock_guard.mark_process_started()

    def _trajectory_status(self):
        alignment=pose_alignment(
            self.run_data["ekf"],self.run_data["ground_truth"],0.0
        )
        if alignment is None:
            return {"ekf":[],"ground_truth":[],"alignment_time_s":None}
        paths={}
        # Both paths use the Gazebo start pose as their shared origin;
        # preserve any EKF initialization offset instead of re-zeroing it.
        for name,origin in (
            ("ekf",alignment["truth_origin"]),
            ("ground_truth",alignment["truth_origin"]),
        ):
            points=relative_xy_path(
                self.run_data[name],origin=origin,
                start_time=alignment["time"]
            )
            if len(points)>350:
                indices=sorted({
                    round(index*(len(points)-1)/349)
                    for index in range(350)
                })
                points=[points[index] for index in indices]
            paths[name]=points
        paths["alignment_time_s"]=round(alignment["time"],6)
        return paths

    def status(self):
        with self.lock:
            now_wall=time.monotonic()
            joints_ready=(
                self.last_joint_wall is not None and
                now_wall-self.last_joint_wall<1.5
            )
            required_streams={}
            for name in ("ground_truth","ekf"):
                meter=self.streams[name]
                fresh=(
                    meter.count>=5 and meter.last_wall is not None and
                    now_wall-meter.last_wall<1.5
                )
                required_streams[name]={
                    "ready":fresh,
                    "count":meter.count,
                    "age_wall_s":(
                        None if meter.last_wall is None
                        else round(now_wall-meter.last_wall,3)
                    ),
                }
            return {
                "state":self.state,"sim_time":round(self.now(),3),
                "ready":joints_ready and self.controller_active,
                "controller_active":self.controller_active,
                "controller_state":self.controller_state,
                "clock_ready":self.clock_guard.ready,
                "clock_restart_pending":not self.clock_guard.ready,
                "experiment_ready":(
                    joints_ready and self.controller_active and
                    self.clock_guard.ready and all(
                    item["ready"] for item in required_streams.values()
                )),
                "required_streams":required_streams,
                "command":{"linear":self.command[0],"angular":self.command[1]},
                "streams":{name:self.streams[name].status() for name in TOPICS},
                "latest":{name:(self.history[name][-1] if self.history[name] else None)
                          for name in TOPICS},
                "trajectory":self._trajectory_status(),
                "metrics":self.finished["metrics"] if self.finished else None,
                "settings":dict(self.settings),
                "command_topic":self.command_topic,
                "error":self.problem,
                "elapsed":None if self.start_at is None else round(self.now()-self.start_at,2),
            }

    def result(self):
        with self.lock:
            return deepcopy(self.finished)


class RosBridge:
    def __init__(self,settings,command_topic="/diff_drive_controller/cmd_vel"):
        rclpy.init()
        self.node=OdometryDriver(settings,command_topic)
        self.thread=threading.Thread(target=rclpy.spin,args=(self.node,),
                                     daemon=True,name="OdometryLabROS")
        self.thread.start()

    def close(self):
        self.node.abort()
        self.node.destroy_node()
        rclpy.shutdown()
        self.thread.join(timeout=2)
