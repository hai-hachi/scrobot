#!/usr/bin/env python3
"""One Case A trial against the production AprilTag action servers."""
from __future__ import annotations

from collections import deque
import argparse
import json
import math
import os
from pathlib import Path
import time
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from tf_transformations import (
    concatenate_matrices, euler_from_quaternion, inverse_matrix,
    quaternion_from_matrix, quaternion_matrix, translation_from_matrix,
    translation_matrix,
)

from scrobot_interfaces.action import ApproachTag, Relocalize


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def wait_future(node, future, timeout_s):
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        raise TimeoutError(f"ROS action future exceeded {timeout_s:.1f} wall seconds")
    return future.result()



def transform_matrix(transform):
    translation = transform.translation
    rotation = transform.rotation
    return concatenate_matrices(
        translation_matrix([translation.x, translation.y, translation.z]),
        quaternion_matrix([rotation.x, rotation.y, rotation.z, rotation.w]),
    )


def pose_from_matrix(matrix):
    translation = translation_from_matrix(matrix)
    quaternion = quaternion_from_matrix(matrix)
    yaw = euler_from_quaternion(quaternion)[2]
    return float(translation[0]), float(translation[1]), float(yaw)


def integrated_error(samples, field):
    ordered = sorted(
        (row for row in samples if isinstance(row.get(field), (int, float))
         and math.isfinite(row[field])),
        key=lambda row: row["stamp"],
    )
    if len(ordered) < 2:
        return {"rmse": None, "ise": None, "duration_s": 0.0}
    ise = 0.0
    first = ordered[0]["stamp"]
    previous = ordered[0]
    for current in ordered[1:]:
        dt = current["stamp"] - previous["stamp"]
        if dt > 0.0:
            ise += 0.5 * (previous[field] ** 2 + current[field] ** 2) * dt
        previous = current
    duration = max(0.0, ordered[-1]["stamp"] - first)
    return {
        "rmse": math.sqrt(ise / duration) if duration > 0.0 else None,
        "ise": ise,
        "duration_s": duration,
    }


def distance_to_path(x, y, path):
    if not path:
        return None
    if len(path) == 1:
        return math.hypot(x - path[0][0], y - path[0][1])
    best = math.inf
    for first, second in zip(path, path[1:]):
        dx = second[0] - first[0]
        dy = second[1] - first[1]
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            distance = math.hypot(x - first[0], y - first[1])
        else:
            t = max(0.0, min(1.0, ((x - first[0]) * dx + (y - first[1]) * dy) / length_sq))
            px = first[0] + t * dx
            py = first[1] + t * dy
            distance = math.hypot(x - px, y - py)
        best = min(best, distance)
    return best if math.isfinite(best) else None


def summarize_tag_distance_bins(samples, width=0.5):
    bins = {}
    for sample in samples:
        distance = sample.get("distance_m")
        if not isinstance(distance, (int, float)) or not math.isfinite(distance) or distance < 0.0:
            continue
        index = int(distance // width)
        group = bins.setdefault(index, {
            "lower_distance_m": index * width,
            "upper_distance_m": (index + 1) * width,
            "position_squared_sum": 0.0,
            "heading_squared_sum": 0.0,
            "decision_margin_sum": 0.0,
            "samples": 0,
        })
        group["position_squared_sum"] += float(sample["position_error_m"]) ** 2
        group["heading_squared_sum"] += float(sample["heading_error_deg"]) ** 2
        group["decision_margin_sum"] += float(sample.get("decision_margin") or 0.0)
        group["samples"] += 1
    output = []
    for index in sorted(bins):
        group = bins[index]
        count = group["samples"]
        output.append({
            "lower_distance_m": group["lower_distance_m"],
            "upper_distance_m": group["upper_distance_m"],
            "sample_count": count,
            "position_rmse_m": math.sqrt(group["position_squared_sum"] / count),
            "heading_rmse_deg": math.sqrt(group["heading_squared_sum"] / count),
            "mean_decision_margin": group["decision_margin_sum"] / count,
        })
    return output


class MissionTrial(Node):
    def __init__(self, settings):
        super().__init__(
            "mission_lab_case_a_trial",
            parameter_overrides=[
                Parameter("use_sim_time", Parameter.Type.BOOL, True)
            ],
            automatically_declare_parameters_from_overrides=True,
        )
        self.settings = settings
        self.localization = settings["localization"]
        self.approach = ActionClient(self, ApproachTag, "/approach_tag")
        self.relocalize = ActionClient(self, Relocalize, "/relocalize")
        self.navigate = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        production = settings.get("production_configuration", {})
        apriltags = production.get("apriltags", {})
        localizer = apriltags.get("localizer", {})
        approach = apriltags.get("approach", {})
        self.min_decision_margin = float(localizer.get("min_decision_margin") or 20.0)
        self.target_standoff_m = float(approach.get("target_standoff_m") or 0.90)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.gt = deque(maxlen=30000)
        self.feedback = {"approach": {}, "relocalization": {}, "navigation": {}}
        self.selected_tag_id = None
        self.tag_estimation_samples = []
        self.plan_path_xy = []
        self.plan_start_sim_s = None
        self.navigation_requested_sim_s = None
        self.navigation_goal = None
        self.navigation_active = False
        self.navigation_samples = []
        self.create_subscription(
            Odometry,
            "/evaluation/ground_truth_odom",
            self.on_ground_truth,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            AprilTagDetectionArray,
            "/apriltag/detections",
            self.on_apriltag_detections,
            qos_profile_sensor_data,
        )
        self.create_subscription(Path, "/plan", self.on_plan, 10)

    def on_ground_truth(self, msg):
        p = msg.pose.pose
        values = (p.position.x, p.position.y, yaw_of(p.orientation))
        if not all(math.isfinite(v) for v in values):
            return
        self.gt.append({
            "stamp": stamp_seconds(msg.header.stamp),
            "x": float(values[0]),
            "y": float(values[1]),
            "yaw": float(values[2]),
            "frame": msg.header.frame_id,
        })

    def _sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_plan(self, msg):
        if not msg.poses:
            return
        stamp = stamp_seconds(msg.header.stamp)
        if self.navigation_requested_sim_s is not None and stamp > 0.0:
            if stamp + 0.5 < self.navigation_requested_sim_s:
                return
        self.plan_path_xy = [
            (float(item.pose.position.x), float(item.pose.position.y))
            for item in msg.poses
        ]
        if self.plan_start_sim_s is None:
            self.plan_start_sim_s = stamp if stamp > 0.0 else self._sim_now()

    def on_apriltag_detections(self, msg):
        camera_frame = msg.header.frame_id
        if not camera_frame:
            return
        stamp = Time.from_msg(msg.header.stamp)
        stamp_s = stamp_seconds(msg.header.stamp)
        for detection in msg.detections:
            tag_id = int(detection.id)
            if tag_id not in (0, 1, 2, 3) or int(detection.hamming) != 0:
                continue
            if self.selected_tag_id is not None and tag_id != self.selected_tag_id:
                continue
            margin = float(detection.decision_margin)
            if not math.isfinite(margin) or margin < self.min_decision_margin:
                continue
            try:
                tf_camera_tag = self.tf_buffer.lookup_transform(
                    camera_frame, f"observed_tag_{tag_id}", stamp
                ).transform
                tf_camera_base = self.tf_buffer.lookup_transform(
                    camera_frame, "base_footprint", stamp
                ).transform
                tf_map_tag = self.tf_buffer.lookup_transform(
                    "map", f"court_tag_{tag_id}", stamp
                ).transform
            except Exception:
                continue

            camera_tag = transform_matrix(tf_camera_tag)
            camera_base = transform_matrix(tf_camera_base)
            map_tag = transform_matrix(tf_map_tag)
            map_base_estimate = map_tag @ inverse_matrix(camera_tag) @ camera_base
            est_x, est_y, est_yaw = pose_from_matrix(map_base_estimate)

            base_tag = inverse_matrix(camera_base) @ camera_tag
            tag_translation = translation_from_matrix(base_tag)
            distance = math.sqrt(sum(float(value) ** 2 for value in tag_translation))
            if not math.isfinite(distance):
                continue
            if not self.gt:
                continue
            truth = min(self.gt, key=lambda row: abs(row["stamp"] - stamp_s))
            if abs(truth["stamp"] - stamp_s) > 0.25:
                continue
            self.tag_estimation_samples.append({
                "stamp": stamp_s,
                "tag_id": tag_id,
                "distance_m": distance,
                "decision_margin": margin,
                "estimated": {"x": est_x, "y": est_y, "yaw": est_yaw},
                "ground_truth": truth,
                "position_error_m": math.hypot(est_x - truth["x"], est_y - truth["y"]),
                "heading_error_deg": abs(math.degrees(wrap(est_yaw - truth["yaw"]))),
            })

    def _navigation_sample(self, truth, stamp):
        if self.navigation_goal is None:
            return None
        gx, gy, gyaw = self.navigation_goal
        path_error = distance_to_path(truth["x"], truth["y"], self.plan_path_xy)
        return {
            "stamp": stamp,
            "ground_truth": truth,
            "goal": {"x": gx, "y": gy, "yaw": gyaw},
            "position_error_m": math.hypot(truth["x"] - gx, truth["y"] - gy),
            "heading_error_deg": abs(math.degrees(wrap(truth["yaw"] - gyaw))),
            "path_cross_track_error_m": path_error,
        }

    def on_ground_truth(self, msg):
        p = msg.pose.pose
        values = (p.position.x, p.position.y, yaw_of(p.orientation))
        if not all(math.isfinite(v) for v in values):
            return
        stamp = stamp_seconds(msg.header.stamp)
        truth = {
            "stamp": stamp,
            "x": float(values[0]),
            "y": float(values[1]),
            "yaw": float(values[2]),
            "frame": msg.header.frame_id,
        }
        self.gt.append(truth)
        if self.navigation_active and self.plan_start_sim_s is not None:
            sample = self._navigation_sample(truth, stamp)
            if sample is not None:
                self.navigation_samples.append(sample)

    def _cancel_approach_after_lock(self, handle, result_future):
        cancel_future = handle.cancel_goal_async()
        wait_future(self, cancel_future, 15.0)
        try:
            wait_future(self, result_future, 15.0)
        except Exception:
            pass

    def _search_and_lock_tag(self, timeout_s):
        if not self.approach.wait_for_server(timeout_sec=60.0):
            raise RuntimeError("AprilTag approach action server did not become available")
        goal = ApproachTag.Goal()
        goal.preferred_tag_id = -1
        goal.target_distance = 0.0
        goal.timeout_sec = float(timeout_s)
        locked = {}

        def on_feedback(message):
            feedback = message.feedback
            item = {
                "tag_id": int(feedback.tag_id),
                "distance_m": float(feedback.distance),
                "bearing_rad": float(feedback.bearing),
                "phase": str(feedback.phase),
            }
            self.feedback["approach"] = item
            if item["tag_id"] >= 0 and item["phase"] not in ("", "search", "observe", "idle"):
                locked.update(item)

        sent = self.approach.send_goal_async(goal, feedback_callback=on_feedback)
        handle = wait_future(self, sent, 15.0)
        if not handle.accepted:
            raise RuntimeError("AprilTag approach goal was rejected")
        result_future = handle.get_result_async()
        try:
            wall_factor = float(os.environ.get("SCROBOT_MISSION_RTF_WALL_FACTOR", "10.0"))
        except ValueError:
            wall_factor = 10.0
        deadline = time.monotonic() + float(timeout_s) * max(10.0, wall_factor) + 30.0
        while rclpy.ok() and not locked and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not locked:
            self._cancel_approach_after_lock(handle, result_future)
            raise TimeoutError("No AprilTag was locked before the approach search timed out")
        self.selected_tag_id = int(locked["tag_id"])
        self._cancel_approach_after_lock(handle, result_future)
        return {
            "success": True,
            "tag_id": self.selected_tag_id,
            "locked_phase": locked.get("phase"),
            "distance_at_lock_m": locked.get("distance_m"),
            "bearing_at_lock_rad": locked.get("bearing_rad"),
            "cancelled_before_approach_motion": True,
            "message": "Tag locked; custom tag-approach motion cancelled so Nav2 performs the measured path-following leg.",
        }

    def _goal_in_front_of_tag(self, tag_id):
        tf_map_mount = self.tf_buffer.lookup_transform(
            "map", f"tag_mount_{tag_id}", Time()
        ).transform
        map_mount = transform_matrix(tf_map_mount)
        mount_goal = concatenate_matrices(
            translation_matrix([self.target_standoff_m, 0.0, 0.0]),
            quaternion_matrix([0.0, 0.0, math.sin(math.pi / 2.0), math.cos(math.pi / 2.0)]),
        )
        map_goal = map_mount @ mount_goal
        x, y, yaw = pose_from_matrix(map_goal)
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.position.z = 0.0
        quaternion = quaternion_from_matrix(map_goal)
        message.pose.orientation.x = float(quaternion[0])
        message.pose.orientation.y = float(quaternion[1])
        message.pose.orientation.z = float(quaternion[2])
        message.pose.orientation.w = float(quaternion[3])
        return (x, y, yaw), message

    def _navigation_metrics(self, finish_sim_s):
        position = integrated_error(self.navigation_samples, "position_error_m")
        heading = integrated_error(self.navigation_samples, "heading_error_deg")
        cross_track = integrated_error(self.navigation_samples, "path_cross_track_error_m")
        final = self.navigation_samples[-1] if self.navigation_samples else None
        duration = (
            max(0.0, finish_sim_s - self.plan_start_sim_s)
            if self.plan_start_sim_s is not None else None
        )
        return {
            "navigation_position_rmse_m": position["rmse"],
            "navigation_position_ise_m2_s": position["ise"],
            "navigation_position_duration_sim_s": position["duration_s"],
            "navigation_heading_rmse_deg": heading["rmse"],
            "navigation_heading_ise_deg2_s": heading["ise"],
            "navigation_heading_duration_sim_s": heading["duration_s"],
            "navigation_path_cross_track_rmse_m": cross_track["rmse"],
            "navigation_path_cross_track_ise_m2_s": cross_track["ise"],
            "navigation_finishing_time_sim_s": duration,
            "navigation_final_position_error_m": final["position_error_m"] if final else None,
            "navigation_final_heading_error_deg": final["heading_error_deg"] if final else None,
            "navigation_path_samples": len(self.plan_path_xy),
            "navigation_ground_truth_samples": len(self.navigation_samples),
        }

    def _tag_estimation_metrics(self):
        samples = [
            row for row in self.tag_estimation_samples
            if self.selected_tag_id is None or row["tag_id"] == self.selected_tag_id
        ]
        positions = [row["position_error_m"] for row in samples]
        headings = [row["heading_error_deg"] for row in samples]
        return {
            "tag_estimation_position_rmse_m": (
                math.sqrt(sum(value * value for value in positions) / len(positions))
                if positions else None
            ),
            "tag_estimation_heading_rmse_deg": (
                math.sqrt(sum(value * value for value in headings) / len(headings))
                if headings else None
            ),
            "tag_estimation_samples": len(samples),
            "tag_estimation_mean_decision_margin": (
                sum(row["decision_margin"] for row in samples) / len(samples)
                if samples else None
            ),
            "tag_estimation_distance_bins": summarize_tag_distance_bins(samples),
        }

    def _action(self, client, goal, phase, timeout_s, feedback_callback):
        if not client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError(f"{phase} action server did not become available")
        sent = client.send_goal_async(goal, feedback_callback=feedback_callback)
        handle = wait_future(self, sent, 15.0)
        if not handle.accepted:
            raise RuntimeError(f"{phase} action goal was rejected")
        result_future = handle.get_result_async()
        try:
            try:
                rtf_factor = float(os.environ.get("SCROBOT_MISSION_RTF_WALL_FACTOR", "10.0"))
            except ValueError:
                rtf_factor = 10.0
            # ApproachTag uses ROS simulation time for its deadline, so a
            # 60 s action can require ~240 wall seconds at the 0.25 RTF cap.
            wrapped = wait_future(
                self, result_future, timeout_s * max(10.0, rtf_factor) + 30.0
            )
        except Exception:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
            raise
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"{phase} action finished with status {wrapped.status}")
        return wrapped.result

    def run(self):
        started_wall = time.monotonic()
        loc = self.localization
        result = {
            "status": "initializing",
            "spawn": dict(self.settings["spawn"]),
            "configuration": self.settings,
            "actions": {},
            "feedback": {},
            "metrics": {},
        }
        try:
            # Lock a production AprilTag, then cancel the custom approach
            # controller before it moves. The measured navigation leg below
            # is therefore executed by the production Nav2 stack.
            approach = self._search_and_lock_tag(float(loc["timeout_s"]))
            result["actions"]["approach"] = approach

            # Initialize map->odom from the selected tag while the robot is
            # stationary. Ground truth is never supplied to this action.
            relocalize_goal = Relocalize.Goal()
            relocalize_goal.preferred_tag_id = int(approach["tag_id"])
            relocalize_goal.sample_count = int(loc["stable_samples"])
            relocalize_goal.timeout_sec = float(loc["timeout_s"])
            relocalize_result = self._action(
                self.relocalize, relocalize_goal, "Global relocalization",
                float(loc["timeout_s"]),
                lambda feedback: self.feedback["relocalization"].update({
                    "samples_collected": int(feedback.feedback.samples_collected),
                    "stationary": bool(feedback.feedback.stationary),
                    "visible_tag_ids": list(feedback.feedback.visible_tag_ids),
                    "best_tag_distance_m": float(feedback.feedback.best_tag_distance),
                    "best_decision_margin": float(feedback.feedback.best_decision_margin),
                }),
            )
            result["actions"]["relocalization"] = {
                "success": bool(relocalize_result.success),
                "used_tag_ids": list(relocalize_result.used_tag_ids),
                "map_to_odom": {
                    "x": float(relocalize_result.map_to_odom_x),
                    "y": float(relocalize_result.map_to_odom_y),
                    "yaw_rad": float(relocalize_result.map_to_odom_yaw),
                },
                "correction": {
                    "x": float(relocalize_result.delta_x),
                    "y": float(relocalize_result.delta_y),
                    "yaw_rad": float(relocalize_result.delta_yaw),
                },
                "spread": {
                    "x_std_m": float(relocalize_result.std_x),
                    "y_std_m": float(relocalize_result.std_y),
                    "yaw_std_deg": math.degrees(float(relocalize_result.std_yaw)),
                },
                "message": str(relocalize_result.message),
                "feedback": dict(self.feedback["relocalization"]),
            }
            if not relocalize_result.success:
                raise RuntimeError("Global relocalization failed: " + str(relocalize_result.message))

            # Preserve the existing stationary localization acceptance
            # window before measuring the separate Nav2 navigation leg.
            observations = []
            last_tf_stamp = None
            first_observation_stamp = None
            target_duration = float(loc["stable_duration_s"])
            try:
                rtf_factor = float(os.environ.get("SCROBOT_MISSION_RTF_WALL_FACTOR", "4.0"))
            except ValueError:
                rtf_factor = 4.0
            wall_deadline = time.monotonic() + max(
                30.0, target_duration * max(10.0, rtf_factor) * 3.0 + 10.0
            )
            while rclpy.ok() and time.monotonic() < wall_deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                try:
                    tf = self.tf_buffer.lookup_transform(
                        "map", "base_footprint", Time()
                    )
                except Exception:
                    continue
                tf_stamp = stamp_seconds(tf.header.stamp)
                if last_tf_stamp is not None and tf_stamp <= last_tf_stamp:
                    continue
                estimate = tf.transform
                est = {
                    "stamp": tf_stamp,
                    "x": float(estimate.translation.x),
                    "y": float(estimate.translation.y),
                    "yaw": yaw_of(estimate.rotation),
                }
                if not self.gt:
                    continue
                truth = min(self.gt, key=lambda row: abs(row["stamp"] - tf_stamp))
                if abs(truth["stamp"] - tf_stamp) > 0.25:
                    continue
                if first_observation_stamp is None:
                    first_observation_stamp = tf_stamp
                observations.append({
                    "stamp": tf_stamp,
                    "estimated": est,
                    "ground_truth": truth,
                    "position_error_m": math.hypot(est["x"] - truth["x"], est["y"] - truth["y"]),
                    "heading_error_deg": abs(math.degrees(wrap(est["yaw"] - truth["yaw"]))),
                })
                last_tf_stamp = tf_stamp
                if len(observations) >= 2 and tf_stamp - first_observation_stamp >= target_duration:
                    break

            if len(observations) < 2 or (
                first_observation_stamp is not None
                and observations[-1]["stamp"] - first_observation_stamp < target_duration
            ):
                raise RuntimeError(
                    "No time-aligned map->base_footprint TF and Gazebo ground-truth samples "
                    "were available after relocalization"
                )

            position_errors = [item["position_error_m"] for item in observations]
            heading_errors = [item["heading_error_deg"] for item in observations]
            position_rmse = math.sqrt(sum(value * value for value in position_errors) / len(position_errors))
            heading_rmse = math.sqrt(sum(value * value for value in heading_errors) / len(heading_errors))
            final = observations[-1]
            loc_metrics = {
                "position_error_m": final["position_error_m"],
                "heading_error_deg": final["heading_error_deg"],
                "position_rmse_m": position_rmse,
                "heading_rmse_deg": heading_rmse,
                "position_error_max_m": max(position_errors),
                "heading_error_max_deg": max(heading_errors),
                "ground_truth_samples": len(observations),
                "observation_duration_sim_s": max(
                    0.0, observations[-1]["stamp"] - observations[0]["stamp"]
                ),
                "position_tolerance_m": float(loc["position_tolerance_m"]),
                "heading_tolerance_deg": float(loc["heading_tolerance_deg"]),
            }
            result["metrics"].update(loc_metrics)
            result["trajectory"] = observations
            localization_ok = (
                position_rmse <= loc["position_tolerance_m"]
                and heading_rmse <= loc["heading_tolerance_deg"]
                and final["position_error_m"] <= loc["position_tolerance_m"]
                and final["heading_error_deg"] <= loc["heading_tolerance_deg"]
            )
            result["localization"] = {
                "status": "accepted" if localization_ok else "outside_tolerance",
                "metrics": loc_metrics,
            }
            result["final_estimate"] = final["estimated"]
            result["final_ground_truth"] = final["ground_truth"]

            # Construct the same stand-off goal used by ApproachTag, but in
            # map coordinates. Nav2 is now responsible for planning/following.
            goal_pose, goal_message = self._goal_in_front_of_tag(self.selected_tag_id)
            self.navigation_goal = goal_pose
            self.plan_path_xy = []
            self.plan_start_sim_s = None
            self.navigation_samples = []
            self.navigation_requested_sim_s = self._sim_now()
            self.navigation_active = True
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = goal_message
            nav_result = self._action(
                self.navigate, nav_goal, "Nav2 NavigateToPose",
                float(loc["timeout_s"]), None,
            )
            self.navigation_active = False
            navigation_finish = self._sim_now()
            nav_metrics = self._navigation_metrics(navigation_finish)
            nav_metrics["navigation_goal"] = {
                "x": goal_pose[0], "y": goal_pose[1], "yaw_rad": goal_pose[2],
                "tag_id": self.selected_tag_id,
                "tag_standoff_m": self.target_standoff_m,
            }
            navigation_ok = (
                self.plan_start_sim_s is not None
                and nav_metrics["navigation_ground_truth_samples"] >= 2
                and nav_result is not None
            )
            result["navigation"] = {
                "status": "success" if navigation_ok else "incomplete",
                "message": (
                    "Nav2 reached the final tag stand-off goal."
                    if navigation_ok else
                    "Nav2 returned without a time-aligned plan and ground-truth trajectory."
                ),
                "goal": nav_metrics["navigation_goal"],
                "metrics": {
                    key: value for key, value in nav_metrics.items()
                    if key != "navigation_goal"
                },
            }
            result["metrics"].update(nav_metrics)
            result["navigation_trajectory"] = list(self.navigation_samples)

            tag_metrics = self._tag_estimation_metrics()
            result["tag_estimation"] = {
                "status": "measured" if tag_metrics["tag_estimation_samples"] else "insufficient_samples",
                "selected_tag_id": self.selected_tag_id,
                "method": "Single-frame map pose reconstructed from production AprilTag detection TF and known court-tag TF; compared with independent Gazebo ground truth.",
                "metrics": tag_metrics,
            }
            result["metrics"].update(tag_metrics)
            result["tag_estimation_trajectory"] = [
                row for row in self.tag_estimation_samples
                if row["tag_id"] == self.selected_tag_id
            ]

            result["status"] = (
                "success" if localization_ok and navigation_ok else "failed"
            )
            if result["status"] != "success":
                result["error"] = (
                    "Localization acceptance or Nav2 path-following acceptance was not met."
                )
        except Exception as exc:
            self.navigation_active = False
            result["status"] = "error"
            result["error"] = str(exc)
            result["traceback"] = traceback.format_exc(limit=12)
            tag_metrics = self._tag_estimation_metrics()
            result["tag_estimation"] = {
                "status": "measured" if tag_metrics["tag_estimation_samples"] else "insufficient_samples",
                "selected_tag_id": self.selected_tag_id,
                "method": "Single-frame map pose reconstructed from production AprilTag detection TF and known court-tag TF; compared with independent Gazebo ground truth.",
                "metrics": tag_metrics,
            }
            result["metrics"].update(tag_metrics)
            result["tag_estimation_trajectory"] = [
                row for row in self.tag_estimation_samples
                if self.selected_tag_id is None or row["tag_id"] == self.selected_tag_id
            ]
            if self.navigation_samples:
                result["navigation_trajectory"] = list(self.navigation_samples)
                nav_metrics = self._navigation_metrics(self._sim_now())
                result["metrics"].update(nav_metrics)
        result["feedback"].update(self.feedback)
        result["duration_wall_s"] = time.monotonic() - started_wall
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    settings = json.loads(args.config.read_text(encoding="utf-8"))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = None
    try:
        node = MissionTrial(settings)
        result = node.run()
    except Exception as exc:
        result = {"status": "error", "error": str(exc), "traceback": traceback.format_exc(limit=12)}
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    temporary = args.output.with_suffix(".tmp")
    temporary.write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
    temporary.replace(args.output)


if __name__ == "__main__":
    main()
