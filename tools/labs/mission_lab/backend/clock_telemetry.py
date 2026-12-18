#!/usr/bin/env python3
"""Measure Gazebo's live RTF and simulated clock for Mission Lab.

This is a lightweight ROS 2 observer. It never publishes commands or writes
simulation state; its timer uses wall time while /clock supplies sim time.
"""
from __future__ import annotations

import argparse
from collections import deque
import json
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


def write_status(path, sim_time_s, rtf):
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".tmp")
    payload = {
        "sim_time_s": sim_time_s,
        "real_time_factor": rtf,
        "updated_at": time.time(),
    }
    temporary.write_text(json.dumps(payload, allow_nan=False), encoding="utf-8")
    os.replace(temporary, target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    # Imported lazily so the pure RTF helper remains testable outside ROS.
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock

    class ClockObserver(Node):
        def __init__(self):
            super().__init__("mission_lab_clock_observer")
            self.output = args.output
            self.marks = deque(maxlen=2048)
            self.sim_time_s = None
            qos = QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Clock, "/clock", self.on_clock, qos)
            self.create_timer(0.5, self.flush)

        def on_clock(self, message):
            now = time.monotonic()
            self.sim_time_s = (
                float(message.clock.sec) + float(message.clock.nanosec) * 1e-9
            )
            self.marks.append((now, self.sim_time_s))

        def flush(self):
            now = time.monotonic()
            write_status(
                self.output,
                self.sim_time_s,
                realtime_factor(self.marks, now),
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
