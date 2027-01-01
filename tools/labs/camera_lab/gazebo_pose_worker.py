#!/usr/bin/env python3
"""Isolated native Gazebo Transport worker for CAMERA AprilTag pose commands.

The HTTP server communicates with this process over newline-delimited JSON.
Only this process imports Gazebo's native Python bindings, so a native crash
cannot terminate the CAMERA dashboard server.
"""
from __future__ import annotations

import json
import math
import sys
import threading
import time


class PoseController:
    SERVICE = "/world/camera_lab/set_pose/blocking"
    POSE_TOPIC = "/world/camera_lab/pose/info"
    REQUEST_TIMEOUT_MS = 6000
    POSE_VERIFY_TIMEOUT_S = 2.0
    MAX_ATTEMPTS = 2
    POSITION_TOLERANCE_M = 0.02
    YAW_TOLERANCE_RAD = math.radians(1.0)

    def __init__(self):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node

        self._Pose = Pose
        self._Boolean = Boolean
        self._request_lock = threading.Lock()
        self._condition = threading.Condition()
        self._pose_sequence = 0
        self._latest_pose = None
        self._node = Node()
        if not self._node.subscribe(Pose_V, self.POSE_TOPIC, self._on_pose_info):
            raise RuntimeError(
                "Could not subscribe to Gazebo pose verification topic "
                + self.POSE_TOPIC
            )

    def _on_pose_info(self, message):
        observed = None
        try:
            for pose in message.pose:
                name = str(pose.name).strip()
                if not (
                    name == "camera_rig"
                    or name.endswith("::camera_rig")
                    or name.startswith("camera_rig::")
                ):
                    continue
                q = pose.orientation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                observed = (
                    float(pose.position.x), float(pose.position.y),
                    float(pose.position.z), yaw,
                )
                break
        except (AttributeError, TypeError, ValueError):
            return
        if observed is None:
            return
        with self._condition:
            self._latest_pose = observed
            self._pose_sequence += 1
            self._condition.notify_all()

    @staticmethod
    def _angle_error(actual, target):
        return (actual - target + math.pi) % (2.0 * math.pi) - math.pi

    def _pose_matches(self, expected):
        actual = self._latest_pose
        if actual is None:
            return False
        return (
            math.dist(actual[:3], expected[:3]) <= self.POSITION_TOLERANCE_M
            and abs(self._angle_error(actual[3], expected[3]))
            <= self.YAW_TOLERANCE_RAD
        )

    def _wait_for_pose(self, expected, after_sequence, timeout_s):
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while True:
                if (
                    self._pose_sequence > after_sequence
                    and self._pose_matches(expected)
                ):
                    return True
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._condition.wait(remaining)

    def invalidate(self):
        with self._condition:
            self._latest_pose = None
            self._pose_sequence += 1
            self._condition.notify_all()

    def set_pose(self, x, y, yaw):
        x, y, yaw = float(x), float(y), float(yaw)
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Pose coordinates and yaw must be finite")
        expected = (x, y, 0.0, yaw)
        request = self._Pose()
        request.name = "camera_rig"
        request.position.x = x
        request.position.y = y
        request.position.z = 0.0
        request.orientation.x = 0.0
        request.orientation.y = 0.0
        request.orientation.z = math.sin(yaw / 2.0)
        request.orientation.w = math.cos(yaw / 2.0)

        with self._request_lock:
            last_error = "No Gazebo response."
            for attempt in range(1, self.MAX_ATTEMPTS + 1):
                with self._condition:
                    baseline = self._pose_sequence
                completed = False
                explicitly_rejected = False
                try:
                    completed, reply = self._node.request(
                        self.SERVICE, request, self._Pose, self._Boolean,
                        self.REQUEST_TIMEOUT_MS,
                    )
                    explicitly_rejected = bool(completed and not reply.data)
                    if explicitly_rejected:
                        last_error = (
                            "Gazebo explicitly rejected the camera_rig pose "
                            "request (Boolean.data=false)."
                        )
                    elif completed:
                        last_error = (
                            "Gazebo acknowledged the request, but pose/info "
                            "did not confirm the requested camera_rig pose."
                        )
                    else:
                        last_error = (
                            "Gazebo Transport timed out waiting for the "
                            "blocking set_pose response."
                        )
                except Exception as exc:
                    last_error = (
                        f"Gazebo Transport request failed: {type(exc).__name__}: {exc}"
                    )

                if explicitly_rejected:
                    raise RuntimeError(last_error)
                if self._wait_for_pose(
                    expected, baseline, self.POSE_VERIFY_TIMEOUT_S
                ):
                    return {
                        "verified": True,
                        "attempts": attempt,
                        "service_acknowledged": bool(completed),
                    }
                if attempt < self.MAX_ATTEMPTS:
                    time.sleep(0.25)

            raise RuntimeError(
                "Could not verify camera_rig at "
                f"x={x:.3f} m, y={y:.3f} m, "
                f"yaw={math.degrees(yaw):.1f}° after "
                f"{self.MAX_ATTEMPTS} Gazebo Transport attempts. {last_error} "
                f"The pose/info topic {self.POSE_TOPIC} did not confirm the "
                "requested pose."
            )


def emit(payload):
    sys.stdout.write(json.dumps(payload, allow_nan=False) + "\n")
    sys.stdout.flush()


def main():
    try:
        controller = PoseController()
    except Exception as exc:
        emit({
            "ready": False,
            "error": f"{type(exc).__name__}: {exc}",
        })
        return 2

    emit({"ready": True})
    for line in sys.stdin:
        try:
            command = json.loads(line)
            if not isinstance(command, dict):
                raise ValueError("Worker command must be a JSON object")
            action = command.get("action")
            if action == "shutdown":
                emit({"ok": True})
                return 0
            if action == "invalidate":
                controller.invalidate()
                emit({"ok": True})
                continue
            if action == "set_pose":
                result = controller.set_pose(
                    command["x"], command["y"], command["yaw"]
                )
                emit({"ok": True, "result": result})
                continue
            raise ValueError(f"Unknown Gazebo pose helper action: {action}")
        except Exception as exc:
            emit({"ok": False, "error": f"{type(exc).__name__}: {exc}"})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
