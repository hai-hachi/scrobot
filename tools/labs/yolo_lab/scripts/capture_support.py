"""Pure helpers for deterministic YOLO dataset capture tests.

This module deliberately has no ROS or Gazebo imports so synchronization,
pose-verification and timing contracts can be tested offline.
"""
from __future__ import annotations

import math


class RenderSyncGate:
    """Require changed pixels, followed by a stable confirmation render."""

    def __init__(self, max_attempts: int = 8):
        self.max_attempts = max(2, int(max_attempts))
        self.phase = "idle"
        self.baseline_crc = None
        self.candidate_crc = None
        self.attempts = 0

    def begin(self, baseline_crc):
        self.phase = "wait_change"
        self.baseline_crc = baseline_crc
        self.candidate_crc = None
        self.attempts = 0

    def observe(self, image_crc):
        if self.phase == "idle":
            raise RuntimeError("Render synchronization has not been started")

        self.attempts += 1
        if self.phase == "wait_change":
            if image_crc == self.baseline_crc:
                if self.attempts >= self.max_attempts:
                    self.phase = "idle"
                    return "stale"
                return "trigger_change"

            self.candidate_crc = image_crc
            self.phase = "wait_stable"
            return "trigger_stable"

        if self.phase == "wait_stable":
            if image_crc == self.candidate_crc:
                self.phase = "idle"
                return "accepted"

            if self.attempts >= self.max_attempts:
                self.phase = "idle"
                return "unstable"

            self.candidate_crc = image_crc
            return "trigger_stable"

        self.phase = "idle"
        return "invalid_phase"


def pose_error(requested_position, requested_quaternion,
               observed_position, observed_quaternion):
    """Return translation error (m) and shortest quaternion angle error (rad)."""
    if len(requested_position) != 3 or len(observed_position) != 3:
        raise ValueError("Camera positions must contain x, y and z")
    if len(requested_quaternion) != 4 or len(observed_quaternion) != 4:
        raise ValueError("Camera quaternions must contain x, y, z and w")

    if not all(math.isfinite(float(v)) for v in
               (*requested_position, *observed_position,
                *requested_quaternion, *observed_quaternion)):
        raise ValueError("Camera pose values must be finite")

    translation = math.sqrt(sum(
        (float(a) - float(b)) ** 2
        for a, b in zip(requested_position, observed_position)
    ))

    def normalized(q):
        norm = math.sqrt(sum(float(v) ** 2 for v in q))
        if norm <= 1e-12:
            raise ValueError("Camera quaternion must have non-zero magnitude")
        return tuple(float(v) / norm for v in q)

    a = normalized(requested_quaternion)
    b = normalized(observed_quaternion)
    # q and -q encode the same rotation, hence the absolute dot product.
    dot = min(1.0, max(0.0, abs(sum(x * y for x, y in zip(a, b)))))
    angle = 2.0 * math.acos(dot)
    return translation, angle


def summarize_timings(samples):
    """Summarize timing samples in milliseconds using a nearest-rank P95."""
    result = {}
    for name, raw_values in samples.items():
        values = sorted(
            float(value) for value in raw_values
            if value is not None and math.isfinite(float(value))
        )
        if not values:
            result[name] = {"count": 0, "mean": 0.0, "p50": 0.0,
                            "p95": 0.0, "max": 0.0}
            continue
        result[name] = {
            "count": len(values),
            "mean": sum(values) / len(values),
            "p50": values[(len(values) - 1) // 2],
            "p95": values[max(0, math.ceil(0.95 * len(values)) - 1)],
            "max": values[-1],
        }
    return result
