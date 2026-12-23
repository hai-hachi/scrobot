#!/usr/bin/env python3
"""Read-only Mission Lab clock, topic, map and TF diagnostics observer."""
from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import os
import time


def realtime_factor(marks, now, window_s=3.0, stale_after_s=1.5):
    """Return sim seconds / wall seconds using recent /clock receptions."""
    if not marks:
        return None
    if now - marks[-1][0] > stale_after_s:
        return 0.0
    recent = [mark for mark in marks if mark[0] >= now - window_s]
    if len(recent) < 2:
        return None
    wall = recent[-1][0] - recent[0][0]
    if wall <= 0.1:
        return None
    sim = max(0.0, recent[-1][1] - recent[0][1])
    return round(sim / wall, 2)


def topic_frequency(stamps, now, window_s=5.0):
    """Return observed wall-time arrival frequency, not configured ROS rate."""
    recent = [stamp for stamp in stamps if stamp >= now - window_s]
    if len(recent) < 2:
        return None
    span = recent[-1] - recent[0]
    return round((len(recent) - 1) / span, 1) if span > 0.04 else None


def write_status(path, sim_time_s, rtf, diagnostics=None):
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".tmp")
    payload = {
        "sim_time_s": sim_time_s,
        "real_time_factor": rtf,
        "updated_at": time.time(),
        "diagnostics": diagnostics or {},
    }
    temporary.write_text(json.dumps(payload, allow_nan=False), encoding="utf-8")
    os.replace(temporary, target)


def main():
    parser_description = __doc__
    import argparse
    parser = argparse.ArgumentParser(description=parser_description)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    # Keep ROS imports lazy so pure telemetry helpers remain testable offline.
    import rclpy
    from apriltag_msgs.msg import AprilTagDetectionArray
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.clock import Clock as TimerClock, ClockType
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from rclpy.qos import (
        QoSProfile, ReliabilityPolicy, DurabilityPolicy,
        qos_profile_sensor_data,
    )
    from rosgraph_msgs.msg import Clock
    from tf2_ros import Buffer, TransformListener

    class ClockObserver(Node):
        def __init__(self):
            super().__init__(
                "mission_lab_diagnostics_observer",
                parameter_overrides=[
                    Parameter("use_sim_time", Parameter.Type.BOOL, True)
                ],
                automatically_declare_parameters_from_overrides=True,
            )
            self.output = args.output
            self.marks = deque(maxlen=2048)
            self.sim_time_s = None
            self.topic_times = {}
            self.topic_sim_times = {}
            self.records = {}
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)

            qos_map = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            qos_live = QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            subscriptions = (
                ("/clock", Clock, QoSProfile(
                    depth=30, reliability=ReliabilityPolicy.BEST_EFFORT,
                )),
                ("/map", OccupancyGrid, qos_map),
                ("/global_costmap/costmap", OccupancyGrid, qos_live),
                ("/local_costmap/costmap", OccupancyGrid, qos_live),
                ("/apriltag/detections", AprilTagDetectionArray, qos_profile_sensor_data),
                ("/odometry/filtered", Odometry, qos_profile_sensor_data),
                ("/evaluation/ground_truth_odom", Odometry, qos_profile_sensor_data),
                ("/plan", NavPath, qos_live),
                ("/local_plan", NavPath, qos_live),
                ("/global_localization/tag_pose_raw", PoseStamped, qos_live),
            )
            self.topics = tuple(item[0] for item in subscriptions)
            for topic, message_type, qos in subscriptions:
                self.topic_times[topic] = deque(maxlen=256)
                self.topic_sim_times[topic] = deque(maxlen=256)
                callback = self.on_clock if topic == "/clock" else (
                    lambda message, name=topic: self.on_topic(name, message)
                )
                self.create_subscription(message_type, topic, callback, qos)
            self.create_timer(
                0.5,
                self.flush,
                clock=TimerClock(clock_type=ClockType.STEADY_TIME),
            )

        @staticmethod
        def stamp_seconds(stamp):
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9

        def on_clock(self, message):
            now = time.monotonic()
            self.sim_time_s = self.stamp_seconds(message.clock)
            self.marks.append((now, self.sim_time_s))
            self.topic_times["/clock"].append(now)
            self.topic_sim_times["/clock"].append(self.sim_time_s)

        def on_topic(self, topic, message):
            now = time.monotonic()
            self.topic_times[topic].append(now)
            self.topic_sim_times[topic].append(self.sim_time_s)
            record = {"received": True, "frame": getattr(message.header, "frame_id", "")}
            if isinstance(message, OccupancyGrid):
                record.update({
                    "width": int(message.info.width),
                    "height": int(message.info.height),
                    "resolution_m": float(message.info.resolution),
                    "occupied_cells": sum(1 for value in message.data if value >= 99),
                })
            elif isinstance(message, AprilTagDetectionArray):
                record["detection_count"] = len(message.detections)
                record["tag_ids"] = [int(item.id) for item in message.detections]
            elif isinstance(message, NavPath):
                record["pose_count"] = len(message.poses)
            self.records[topic] = record

        def diagnostics_snapshot(self, now):
            labels = {
                "static_map": "/map",
                "global_costmap": "/global_costmap/costmap",
                "local_costmap": "/local_costmap/costmap",
            }
            status = {}
            for label, topic in labels.items():
                record = dict(self.records.get(topic) or {"received": False})
                stamps = self.topic_times[topic]
                record["last_wall_age_s"] = (
                    round(now - stamps[-1], 2) if stamps else None
                )
                status[label] = record

            transforms = {}
            for target, source in (
                ("map", "odom"),
                ("map", "base_footprint"),
                ("odom", "base_footprint"),
            ):
                key = target + "_to_" + source
                try:
                    transforms[key] = bool(self.buffer.can_transform(
                        target, source, Time()
                    ))
                except Exception:
                    transforms[key] = False
            status["tf"] = transforms
            status["ready"] = bool(
                status["static_map"]["received"]
                and status["global_costmap"]["received"]
                and status["local_costmap"]["received"]
                and transforms["map_to_base_footprint"]
            )
            if not status["static_map"]["received"]:
                status["hint"] = "Waiting for the production /map topic."
            elif not status["global_costmap"]["received"] or not status["local_costmap"]["received"]:
                status["hint"] = "Map received; waiting for Nav2 global and local costmaps."
            elif not transforms["map_to_base_footprint"]:
                status["hint"] = "Maps received; waiting for map → odom → base_footprint TF."
            else:
                status["hint"] = "Production map, both costmaps and the robot TF chain are receiving."

            topic_hz = {}
            event_topics = {"/map", "/global_costmap/costmap", "/local_costmap/costmap"}
            for topic in self.topics:
                samples = self.topic_times[topic]
                age = round(now - samples[-1], 2) if samples else None
                sim_samples = [
                    (wall, sim)
                    for wall, sim in zip(samples, self.topic_sim_times[topic])
                    if wall >= now - 5.0 and sim is not None
                ]
                sim_span = (
                    sim_samples[-1][1] - sim_samples[0][1]
                    if len(sim_samples) >= 2 else 0.0
                )
                latched = topic in event_topics
                topic_hz[topic] = {
                    "wall_hz": None if latched else topic_frequency(samples, now),
                    "sim_hz": (
                        round((len(sim_samples) - 1) / sim_span, 1)
                        if not latched and len(sim_samples) >= 2 and sim_span > 1e-6
                        else None
                    ),
                    "age_s": age,
                    "received": bool(samples),
                    "samples": len(samples),
                    "latched": latched,
                }
            status["topic_hz"] = topic_hz
            status["uptime_wall_s"] = round(now - self.marks[0][0], 1) if self.marks else 0.0
            return status

        def flush(self):
            now = time.monotonic()
            write_status(
                self.output,
                self.sim_time_s,
                realtime_factor(self.marks, now),
                diagnostics=self.diagnostics_snapshot(now),
            )

    rclpy.init(args=None)
    node = ClockObserver()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
