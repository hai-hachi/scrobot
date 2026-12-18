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
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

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
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.gt = deque(maxlen=6000)
        self.feedback = {"approach": {}, "relocalization": {}}
        self.create_subscription(
            Odometry,
            "/evaluation/ground_truth_odom",
            self.on_ground_truth,
            qos_profile_sensor_data,
        )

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
            "metrics": {},
        }
        try:
            # The production approach action performs the measured 2π tag
            # search, stationary tag selection, and base-link stand-off.
            approach_goal = ApproachTag.Goal()
            approach_goal.preferred_tag_id = -1
            approach_goal.target_distance = 0.0
            approach_goal.timeout_sec = float(loc["timeout_s"])
            approach_result = self._action(
                self.approach, approach_goal, "AprilTag approach",
                float(loc["timeout_s"]),
                lambda feedback: self.feedback["approach"].update({
                    "tag_id": int(feedback.feedback.tag_id),
                    "distance_m": float(feedback.feedback.distance),
                    "bearing_rad": float(feedback.feedback.bearing),
                    "phase": str(feedback.feedback.phase),
                }),
            )
            result["actions"]["approach"] = {
                "success": bool(approach_result.success),
                "tag_id": int(approach_result.tag_id),
                "final_distance_m": float(approach_result.final_distance),
                "final_bearing_rad": float(approach_result.final_bearing),
                "message": str(approach_result.message),
                "feedback": dict(self.feedback["approach"]),
            }
            if not approach_result.success:
                raise RuntimeError("Tag approach failed: " + str(approach_result.message))

            # The same selected tag is then used for the production
            # stationary multi-sample global localization acquisition.
            relocalize_goal = Relocalize.Goal()
            relocalize_goal.preferred_tag_id = int(approach_result.tag_id)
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

            # Observe map->base against world-frame Gazebo truth over the
            # configured simulated-time stability window. Truth never enters
            # the estimator or either production action request.
            observations = []
            last_tf_stamp = None
            first_observation_stamp = None
            target_duration = float(loc["stable_duration_s"])
            try:
                rtf_factor = float(os.environ.get("SCROBOT_MISSION_RTF_WALL_FACTOR", "4.0"))
            except ValueError:
                rtf_factor = 4.0
            wall_deadline = time.monotonic() + max(30.0, target_duration * max(10.0, rtf_factor) * 3.0 + 10.0)
            while rclpy.ok() and time.monotonic() < wall_deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                now_sim = self.get_clock().now().nanoseconds * 1e-9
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
                # Require new, time-aligned samples spanning the entire
                # configured stability interval; one late TF sample is not
                # enough to claim a stable observation window.
                if (
                    len(observations) >= 2
                    and tf_stamp - first_observation_stamp >= target_duration
                ):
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
            position_rmse = math.sqrt(sum(v * v for v in position_errors) / len(position_errors))
            heading_rmse = math.sqrt(sum(v * v for v in heading_errors) / len(heading_errors))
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
            result["metrics"] = loc_metrics
            # Retain the full time-aligned estimate/truth/error series so each
            # trial can be replayed and independently audited after the batch.
            result["trajectory"] = observations
            result["status"] = (
                "success"
                if position_rmse <= loc["position_tolerance_m"]
                and heading_rmse <= loc["heading_tolerance_deg"]
                and final["position_error_m"] <= loc["position_tolerance_m"]
                and final["heading_error_deg"] <= loc["heading_tolerance_deg"]
                else "failed"
            )
            if result["status"] != "success":
                result["error"] = "Localization action succeeded, but ground-truth acceptance tolerances were not met."
            result["final_estimate"] = final["estimated"]
            result["final_ground_truth"] = final["ground_truth"]
        except Exception as exc:
            result["status"] = "error"
            result["error"] = str(exc)
            result["traceback"] = traceback.format_exc(limit=12)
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
