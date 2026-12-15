#!/usr/bin/env python3
"""Case A ROS experiment worker. One fresh Gazebo/ROS stack per trial.

The worker observes independent Gazebo ground truth for scoring only. The
operational localizer and approach controller never receive it.
"""
from __future__ import annotations

import argparse
import base64
import math
import signal
import time
from pathlib import Path

import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None
from scrobot_interfaces.action import ApproachTag, Relocalize
from tf2_ros import Buffer, TransformListener

from core import atomic_json, time_weighted_metrics, wrap


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class Experiment(Node):
    def __init__(self, args):
        super().__init__("full_run_case_a_observer", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)], automatically_declare_parameters_from_overrides=True)
        self.args = args
        self.settings = args.settings
        self.t0 = None
        self.t = 0.0
        self.truth = None
        self.filtered = None
        self.estimate = None
        self.committed = False
        self.commit_time = None
        self.first_tag_time = None
        self.visible_tags = []
        self.samples = []
        self.last_sample_time = -1
        self.last_save_wall = 0.0
        self.state = "startup"
        self.detail = "Waiting for /clock and ground truth"
        self.feedback = {}
        self.abort = False
        self.result = None
        self.stable_since = None
        self.image_jpeg = None
        self.last_image_wall = 0.0
        self.distance = 0.0
        self.last_truth = None
        self.tf_buffer = Buffer()
        self.listener = TransformListener(self.tf_buffer, self)
        self.approach = ActionClient(self, ApproachTag, "/approach_tag")
        self.relocalize = ActionClient(self, Relocalize, "/relocalize")
        self.spin_pub = self.create_publisher(TwistStamped, "/cmd_vel_relocalization", 10)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/camera/color/image_raw",
                                 self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/evaluation/ground_truth_odom",
                                 self.on_truth, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/global_localization/tag_pose_committed",
                                 self.on_committed, 10)
        self.create_subscription(AprilTagDetectionArray, "/apriltag/detections",
                                 self.on_detection, qos_profile_sensor_data)

    def now(self):
        return self.t

    def on_image(self, msg):
        if cv2 is None or np is None or time.monotonic() - self.last_image_wall < .5:
            return
        channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
        count = channels.get(msg.encoding.lower())
        if count is None or msg.width < 1 or msg.height < 1 or msg.width > 4096 or msg.height > 4096:
            return
        try:
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            frame = raw.reshape(msg.height, msg.step)[:, :msg.width * count]
            if count == 1:
                image = frame.reshape(msg.height, msg.width)
            else:
                image = frame.reshape(msg.height, msg.width, count)
            conversion = {"rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR,
                          "bgra8": cv2.COLOR_BGRA2BGR}
            if msg.encoding.lower() in conversion:
                image = cv2.cvtColor(image, conversion[msg.encoding.lower()])
            if msg.width > 640:
                image = cv2.resize(image, (640, max(1, round(msg.height * 640 / msg.width))))
            ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 67])
            if ok:
                self.image_jpeg = base64.b64encode(jpeg.tobytes()).decode("ascii")
                self.last_image_wall = time.monotonic()
        except (ValueError, cv2.error):
            return

    def on_clock(self, msg):
        self.t = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.t0 is None and self.t > 0:
            self.t0 = self.t

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = [float(p.position.x), float(p.position.y),
                      yaw_of(p.orientation)]
        if self.last_truth is not None:
            dx = self.truth[0] - self.last_truth[0]
            dy = self.truth[1] - self.last_truth[1]
            if math.hypot(dx, dy) < 0.4:
                self.distance += math.hypot(dx, dy)
        self.last_truth = self.truth

    def on_odom(self, msg):
        p = msg.pose.pose
        self.filtered = [float(p.position.x), float(p.position.y),
                         yaw_of(p.orientation)]

    def on_committed(self, msg):
        # Receiving a committed pose only means the estimator made a global
        # correction; success still requires independently measured error.
        self.committed = True
        if self.commit_time is None:
            self.commit_time = self.t

    def on_detection(self, msg):
        ids = set()
        for detection in msg.detections:
            if hasattr(detection, "id"):
                raw = detection.id
                if isinstance(raw, (list, tuple)):
                    ids.update(int(v) for v in raw)
                else:
                    ids.add(int(raw))
        self.visible_tags = sorted(ids)
        if ids and self.first_tag_time is None:
            self.first_tag_time = self.t

    def sample(self):
        if self.t0 is None or self.t - self.last_sample_time < 0.10:
            return
        self.last_sample_time = self.t
        if self.committed:
            try:
                trans = self.tf_buffer.lookup_transform(
                    "map", "base_footprint", rclpy.time.Time())
                p = trans.transform.translation
                yaw = yaw_of(trans.transform.rotation)
                self.estimate = [float(p.x), float(p.y), yaw]
            except Exception:
                self.estimate = None
        xy = yawerr = None
        if self.truth and self.estimate and self.committed:
            xy = math.hypot(self.truth[0] - self.estimate[0],
                            self.truth[1] - self.estimate[1])
            yawerr = wrap(self.estimate[2] - self.truth[2])
        entry = {
            "t": round(self.t - self.t0, 4),
            "truth": self.truth, "estimated": self.estimate if self.committed else None,
            "odom": self.filtered, "xy_error": xy,
            "yaw_error_rad": yawerr, "localized": self.committed,
            "tags": list(self.visible_tags), "phase": self.state,
        }
        if len(self.samples) < 50000:
            self.samples.append(entry)
        if time.monotonic() - self.last_save_wall >= .4:
            self.save_progress()

    def save_progress(self, final=False):
        self.last_save_wall = time.monotonic()
        payload = {
            "status": "finished" if final else "running",
            "phase": self.state, "detail": self.detail,
            "sim_time": (self.t - self.t0) if self.t0 is not None else 0,
            "truth": self.truth, "estimate": self.estimate if self.committed else None,
            "odom": self.filtered, "committed": self.committed,
            "first_tag_time": None if self.first_tag_time is None or self.t0 is None
                else self.first_tag_time - self.t0,
            "commit_time": None if self.commit_time is None or self.t0 is None
                else self.commit_time - self.t0,
            "tags": self.visible_tags, "distance_m": self.distance,
            "feedback": self.feedback, "camera_jpeg": self.image_jpeg,
            "last": self.samples[-1] if self.samples else None,
            "samples": self.samples[-800:] if final else self.samples[-350:],
            "result": self.result,
        }
        atomic_json(self.args.output, payload)

    def step(self):
        rclpy.spin_once(self, timeout_sec=0.045)
        self.sample()

    def until(self, future, deadline_wall, deadline_sim=None):
        while rclpy.ok() and not self.abort and not future.done():
            self.step()
            if time.monotonic() > deadline_wall:
                raise TimeoutError("ROS action timed out (wall-clock watchdog)")
            if deadline_sim is not None and self.t0 is not None and self.t - self.t0 > deadline_sim:
                raise TimeoutError("Case A simulated-time timeout")
        if self.abort:
            raise InterruptedError("User canceled run")
        if not future.done():
            raise RuntimeError("Action ended before completion")
        return future.result()

    def action(self, client, goal, label, max_wall, deadline_sim):
        self.state = label
        self.detail = "Waiting for ROS action server"
        server_deadline = time.monotonic() + 35
        while rclpy.ok() and not client.server_is_ready():
            self.step()
            if time.monotonic() > server_deadline:
                raise TimeoutError(label + " action server not ready")
        self.detail = "Executing " + label
        sent = client.send_goal_async(goal,
            feedback_callback=lambda item: self.on_feedback(label, item.feedback))
        handle = self.until(sent, time.monotonic() + 10, deadline_sim)
        if not handle.accepted:
            raise RuntimeError(label + " action goal rejected")
        self.active_handle = handle
        try:
            outcome = self.until(handle.get_result_async(),
                                 time.monotonic() + max_wall, deadline_sim)
        except (TimeoutError, InterruptedError):
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
            raise
        finally:
            self.active_handle = None
        if not outcome.result.success:
            raise RuntimeError(label + ": " + outcome.result.message)
        return outcome.result

    def on_feedback(self, name, feedback):
        if name == "approaching":
            self.feedback = {"tag_id": int(feedback.tag_id), "phase": feedback.phase,
                             "distance": float(feedback.distance)}
            self.detail = "Approach: " + feedback.phase
        else:
            self.feedback = {"samples": int(feedback.samples_collected),
                             "stationary": bool(feedback.stationary),
                             "tags": list(feedback.visible_tag_ids)}
            self.detail = "Collecting stationary AprilTag samples"

    def rotation_search(self, deadline_sim):
        self.state = "searching"
        self.detail = "Rotating to acquire an AprilTag"
        start = None
        last = None
        accum = 0
        try:
            while rclpy.ok() and not self.abort:
                self.step()
                if self.t0 is not None and self.t - self.t0 > deadline_sim:
                    raise TimeoutError("Search exceeded simulated-time timeout")
                if self.truth is None or self.filtered is None:
                    continue
                # Rotation progress is measured from local EKF yaw, never GT.
                yaw = self.filtered[2]
                if start is None:
                    start = self.t
                    last = yaw
                else:
                    increment = abs(wrap(yaw - last))
                    if increment < 0.6:
                        accum += increment
                    last = yaw
                if self.visible_tags:
                    self.detail = "AprilTag detected; settling to acquire pose"
                    break
                if accum >= 2 * math.pi + .05:
                    raise RuntimeError("No tag visible after a complete search rotation")
                msg = TwistStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "base_link"
                msg.twist.angular.z = float(self.settings["search_omega"])
                self.spin_pub.publish(msg)
        finally:
            self.stop_robot()
            for _ in range(8):
                self.step()

    def stop_robot(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.spin_pub.publish(msg)

    def validate_pose(self, deadline_sim):
        self.state = "validating"
        self.detail = "Checking sustained pose accuracy against Gazebo ground truth"
        tolerance = self.settings["xy_tolerance_m"]
        yaw_tol = math.radians(self.settings["yaw_tolerance_deg"])
        stable_time = self.settings["stable_sec"]
        while rclpy.ok() and not self.abort:
            self.step()
            if self.t0 is not None and self.t - self.t0 > deadline_sim:
                raise TimeoutError("Localization accuracy did not converge in time")
            if not self.samples:
                continue
            last = self.samples[-1]
            xy, yaw = last["xy_error"], last["yaw_error_rad"]
            if xy is not None and yaw is not None and xy <= tolerance and abs(yaw) <= yaw_tol:
                if self.stable_since is None:
                    self.stable_since = self.t
                if self.t - self.stable_since >= stable_time:
                    return
            else:
                self.stable_since = None

    def run(self):
        sim_limit = self.settings["timeout_sim_sec"]
        self.active_handle = None
        try:
            self.state = "startup"
            start_wall = time.monotonic()
            while rclpy.ok() and (self.t0 is None or self.truth is None or self.filtered is None):
                self.step()
                if time.monotonic() - start_wall > 90:
                    raise TimeoutError("Startup: missing /clock, ground truth or EKF")
            # We do not publish /initialpose or truth to any estimator.
            mode = self.settings["search_strategy"]
            if mode == "rotate":
                self.rotation_search(sim_limit)
            elif mode == "approach":
                goal = ApproachTag.Goal()
                goal.preferred_tag_id = -1
                goal.target_distance = .9
                goal.timeout_sec = float(sim_limit)
                self.action(self.approach, goal, "approaching",
                            max(90, sim_limit / self.settings["rtf"] * 2),
                            sim_limit)
            goal = Relocalize.Goal()
            goal.preferred_tag_id = -1
            goal.sample_count = int(self.settings["sample_count"])
            goal.timeout_sec = 15.0
            result = self.action(self.relocalize, goal, "localizing",
                                 65, sim_limit)
            # Some ROS transports deliver the success before the pose event.
            self.committed = True
            if self.commit_time is None:
                self.commit_time = self.t
            self.feedback["used_tag_ids"] = list(result.used_tag_ids)
            self.validate_pose(sim_limit)
            self.state = "converged"
            self.detail = "Localization converged within tolerance"
            maintenance = self.settings["maintenance_sec"]
            if maintenance:
                self.state = "maintenance"
                end = self.t + maintenance
                while rclpy.ok() and not self.abort and self.t < end:
                    self.step()
                    if self.samples:
                        last = self.samples[-1]
                        if last["xy_error"] is None or last["xy_error"] > self.settings["xy_tolerance_m"] or abs(last["yaw_error_rad"]) > math.radians(self.settings["yaw_tolerance_deg"]):
                            raise RuntimeError("Localization lost during maintenance")
            status = "success"
        except (Exception, KeyboardInterrupt) as exc:
            status = "canceled" if self.abort or isinstance(exc, (InterruptedError, KeyboardInterrupt)) else "error"
            self.detail = str(exc)
        finally:
            self.stop_robot()
            self.state = status
            valid = [x for x in self.samples if x["xy_error"] is not None]
            last = valid[-1] if valid else {}
            self.result = {
                "status": status,
                "reason": self.detail,
                "localization_time_sim_sec": (self.commit_time - self.t0)
                    if self.commit_time is not None and self.t0 is not None else None,
                "first_detection_sim_sec": (self.first_tag_time - self.t0)
                    if self.first_tag_time is not None and self.t0 is not None else None,
                "final_xy_error_m": last.get("xy_error"),
                "final_yaw_error_deg": abs(math.degrees(last["yaw_error_rad"]))
                    if last.get("yaw_error_rad") is not None else None,
                "travel_m": self.distance,
                **time_weighted_metrics(self.samples),
            }
            self.save_progress(final=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--settings", required=True, type=str)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    import json
    args.settings = json.loads(args.settings)
    rclpy.init()
    node = Experiment(args)
    def stopping(_sig, _frame):
        node.abort = True
    signal.signal(signal.SIGTERM, stopping)
    signal.signal(signal.SIGINT, stopping)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
