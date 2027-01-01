#!/usr/bin/env python3
"""AprilTags Lab: RGB noise, all-tag TF localization, metrics and JPEG overlay.

Never invents detections or poses. The production apriltag_ros node receives
the actual noisy RGB image and paired camera_info. Same-image TF estimates
from every visible configured tag are fused into one robot pose. No physical
camera driver, localization EKF, or existing Perception Labs is launched.
"""
from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from sensor_msgs.msg import Image, CameraInfo
from tf2_msgs.msg import TFMessage
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from tag_math import (comparison, expected_translation, optical_frame_matches,
                      estimate_robot_pose, combine_robot_pose_estimates,
                      recent_robot_pose_samples, robot_pose_error,
                      interpolate_robot_pose, true_camera_tag_range)


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def stamp_key(header):
    """Exact sensor timestamp, avoiding float-rounding between image and TF."""
    return (int(header.stamp.sec), int(header.stamp.nanosec))


def summarize(values):
    if not values:
        return None
    return round(math.sqrt(sum(float(x)**2 for x in values)/len(values)), 5)


class TagMonitor(Node):
    def __init__(self, folder):
        super().__init__("apriltag_lab_monitor")
        self.folder = Path(folder)
        self.control_file = self.folder / "tag_control.json"
        self.status_file = self.folder / "tag_status.json"
        self.preview_file = self.folder / "tag_preview.jpg"
        self.trajectory_file = self.folder / "tag_trajectory.json"
        self.trajectory_cache = None
        self.trajectory_mtime = None
        self.control = None
        self.epoch = -1
        self.last_preview = 0.0
        self.camera_info = None
        self.rng = np.random.default_rng(42)
        self.rgb = deque(maxlen=5)
        self.detected = {}
        self.latest_tfs = {}
        self._reset()
        # CameraSubscriber in apriltag_ros expects a camera namespace with
        # sibling image + CameraInfo topics. Publish both together here,
        # with IDENTICAL header stamps. Do not feed independently-stamped
        # Gazebo CameraInfo directly to the detector.
        self.pub = self.create_publisher(
            Image, "/camera_lab/tag/image_rect", qos_profile_sensor_data)
        self.pub_info = self.create_publisher(
            CameraInfo, "/camera_lab/tag/camera_info", qos_profile_sensor_data)
        self.create_subscription(Image, "/camera_lab/color", self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera_lab/color/camera_info",
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray,
                                 "/camera_lab/detections", self.on_detections,
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 10)
        self.create_timer(0.02, self.flush_pending_pose_frames)
        self.create_timer(0.12, self.read_control)
        self.create_timer(0.40, self.write_status)
        self.read_control()

    def _reset(self):
        self.reset_wall = time.monotonic()
        self.rgb_count = 0
        self.paired_frames = 0
        self.rejected_info_frames = 0
        self.tag_frames = 0
        self.hits = 0
        self.pose_count = 0
        self.errors = []
        self.margins = deque(maxlen=5000)
        self.det_times = deque(maxlen=150)
        self.rgb_times = deque(maxlen=150)
        self.preview_times = deque(maxlen=50)
        self.rgb_resolution = None
        self.preview_resolution = None
        self.latencies_ms = deque(maxlen=300)
        # Only data derived from RGB frames received AFTER a pose-change
        # epoch and the short settling period may contribute to accuracy.
        # This prevents in-flight pre-relocation detections/TF from leaking
        # into the freshly reset RMSE.
        self.fresh_image_stamps = deque(maxlen=250)
        self.latest_observed = None
        self.latest_detected_tag_ids = []
        self.image_wall_times = {}
        self.image_frame_ids = {}
        self.image_wall_order = deque()
        self.robot_pose_samples = deque(maxlen=1000)
        self.pending_pose_frames = {}
        self.processed_pose_stamps = deque(maxlen=500)
        self.processed_pose_stamp_set = set()
        self.robot_pose_seq = 0
        self.latest_robot_pose = None
        self.trajectory_cache = None
        self.trajectory_mtime = None
        self.tf_tag_messages = 0
        self.tf_parent_rejected = 0
        self.tf_last_parent = None
        self.tf_last_child = None
        self.tf_last_stamp = None
        self.last_image_frame = None
        self.last_stamp = 0.0
        self.rgb.clear()
        self.detected.clear()
        self.latest_tfs.clear()
        self.last_preview = 0.0

    def read_trajectory(self):
        """Load the runtime's atomic, monotonic-time ground-truth path snapshot."""
        try:
            modified = self.trajectory_file.stat().st_mtime_ns
            if modified != self.trajectory_mtime:
                data = json.loads(self.trajectory_file.read_text())
                if isinstance(data.get("poses"), list) and data["poses"]:
                    self.trajectory_cache = data
                    self.trajectory_mtime = modified
            return self.trajectory_cache
        except (OSError, ValueError, TypeError):
            return self.trajectory_cache

    def read_control(self):
        try:
            data = json.loads(self.control_file.read_text())
            epoch = data.get("epoch")
            if type(epoch) is not int:
                return
            if epoch != self.epoch:
                self.control = data
                self.epoch = epoch
                self._reset()
            else:
                self.control = data
        except (OSError, ValueError, KeyError):
            return

    def on_info(self, msg):
        # Gazebo can publish a CameraInfo at a different tick from the RGB
        # frame. Cache intrinsics, then stamp a copy using the RGB frame.
        if (len(msg.k) == 9 and msg.k[0] > 0 and msg.k[4] > 0
                and msg.width > 0 and msg.height > 0):
            self.camera_info = msg

    def paired_info(self, image):
        """Build rectified camera intrinsics with an exact image stamp.

        Gazebo RGB images are unrectified pinhole simulations (no lens
        distortion). Fill ROS P from K if bridge leaves projection unset.
        """
        if self.camera_info is None:
            return None
        info = self.camera_info
        if info.width != image.width or info.height != image.height:
            return None
        result = CameraInfo()
        result.header = image.header
        result.height = info.height
        result.width = info.width
        result.distortion_model = info.distortion_model
        result.d = list(info.d)
        result.k = list(info.k)
        result.r = list(info.r)
        result.p = list(info.p)
        if not all(abs(result.p[i]) > 1e-9 for i in (0, 2, 5, 6)):
            # Single Gazebo pinhole camera, no rectification or stereo shift.
            fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
            result.p = [float(fx), 0.0, float(cx), 0.0,
                        0.0, float(fy), float(cy), 0.0,
                        0.0, 0.0, 1.0, 0.0]
        result.binning_x = info.binning_x
        result.binning_y = info.binning_y
        result.roi = info.roi
        return result

    def on_image(self, msg):
        cfg = self.control
        if cfg is None:
            return
        sigma = float(cfg["tag"]["noise_sigma"])
        if sigma > 0 and msg.encoding.lower() in ("rgb8", "bgr8"):
            # RGB camera bytes are not decoded/encoded for the detector,
            # only one noise copy; preview JPEG is separately throttled.
            a = np.frombuffer(msg.data, np.uint8)
            if a.size < msg.step * msg.height or msg.step < msg.width * 3:
                return
            raw = a[:msg.step*msg.height].reshape(msg.height,msg.step)
            arr = raw[:,:msg.width*3].reshape(
                msg.height,msg.width,3).copy()
            noise = self.rng.normal(0.0,sigma,arr.shape)
            arr = np.clip(arr.astype(np.float32)+noise,0,255).astype(np.uint8)
            out = Image()
            out.header = msg.header
            out.height = msg.height
            out.width = msg.width
            out.encoding = msg.encoding
            out.is_bigendian = msg.is_bigendian
            out.step = msg.width * 3
            out.data = arr.tobytes()
        else:
            out = msg
        info = self.paired_info(out)
        if info is not None:
            # Match by sequence timestamp; BEST_EFFORT, depth=5 for
            # both streams, with a single producer ordering their writes.
            self.pub_info.publish(info)
            self.pub.publish(out)
            self.paired_frames += 1
        else:
            self.rejected_info_frames += 1
        if time.monotonic() - self.reset_wall > .35:
            self.rgb_count += 1
        received_wall = time.monotonic()
        image_key = stamp_key(out.header)
        if image_key not in self.image_wall_times:
            if len(self.image_wall_order) >= 500:
                expired = self.image_wall_order.popleft()
                self.image_wall_times.pop(expired, None)
                self.image_frame_ids.pop(expired, None)
            self.image_wall_order.append(image_key)
        self.image_wall_times[image_key] = received_wall
        self.image_frame_ids[image_key] = str(out.header.frame_id)
        self.rgb.append((stamp(out.header), out, received_wall))
        if info is not None and received_wall - self.reset_wall >= .35:
            self.fresh_image_stamps.append(stamp_key(out.header))
        self.rgb_times.append(received_wall)
        self.rgb_resolution = [int(out.width), int(out.height)]
        self.last_image_frame = out.header.frame_id
        # Before apriltag_ros starts publishing, still show a live frame.
        # Once it runs, draw from the matching detections/TF timestamps
        # instead of overwriting the overlay with an undecorated image.
        if self.tag_frames == 0 and time.monotonic() - self.last_preview > .75:
            self.preview(out, [])

    def _pending_pose_frame(self, image_key, now):
        frame = self.pending_pose_frames.get(image_key)
        if frame is None:
            frame = {
                "first_seen": now,
                "detection_seen": None,
                "detected_ids": None,
                "candidates": {},
                "weights": {},
            }
            self.pending_pose_frames[image_key] = frame
        return frame

    def _mark_pose_stamp_processed(self, image_key):
        if image_key in self.processed_pose_stamp_set:
            return
        if self.processed_pose_stamps.maxlen and (
                len(self.processed_pose_stamps) >= self.processed_pose_stamps.maxlen):
            expired = self.processed_pose_stamps.popleft()
            self.processed_pose_stamp_set.discard(expired)
        self.processed_pose_stamps.append(image_key)
        self.processed_pose_stamp_set.add(image_key)

    def flush_pending_pose_frames(self):
        """Finalize same-image multi-tag fusion after detector/TF messages arrive."""
        self._flush_pending_pose_frames(time.monotonic())

    def _flush_pending_pose_frames(self, now):
        # Detection arrays and TFMessage callbacks are separate ROS deliveries.
        # Wait briefly for all visible tag transforms, then use every valid TF
        # available for that exact image timestamp.
        for image_key, frame in list(self.pending_pose_frames.items()):
            expected = frame["detected_ids"]
            candidates = frame["candidates"]
            if expected is None:
                if now - frame["first_seen"] >= 0.25:
                    self.pending_pose_frames.pop(image_key, None)
                    self._mark_pose_stamp_processed(image_key)
                continue
            if not expected:
                self.pending_pose_frames.pop(image_key, None)
                self._mark_pose_stamp_processed(image_key)
                continue
            # Do not let an unrelated TF child contribute if it was not in
            # the detector's result for this image.
            candidates = {
                tag_id: pose for tag_id, pose in candidates.items()
                if tag_id in expected
            }
            frame["candidates"] = candidates
            complete = expected.issubset(candidates)
            expired = (
                frame["detection_seen"] is not None
                and now - frame["detection_seen"] >= 0.08
            )
            if not complete and not expired:
                continue
            if candidates:
                self._record_robot_pose(image_key, frame)
            self.pending_pose_frames.pop(image_key, None)
            self._mark_pose_stamp_processed(image_key)

        # A healthy stream should never accumulate pending frames. Keep a
        # hard bound in case a malformed timestamp stream bypasses freshness.
        if len(self.pending_pose_frames) > 256:
            oldest = sorted(
                self.pending_pose_frames.items(),
                key=lambda item: item[1]["first_seen"],
            )[:-128]
            for image_key, _ in oldest:
                self.pending_pose_frames.pop(image_key, None)
                self._mark_pose_stamp_processed(image_key)

    @staticmethod
    def _detection_quality_weight(detection):
        """Convert AprilTag detector confidence into a positive fusion weight."""
        try:
            margin = float(detection.get("margin", 0.0))
            hamming = max(0, int(detection.get("hamming", 0)))
        except (TypeError, ValueError):
            return 0.05
        if not math.isfinite(margin):
            margin = 0.0
        return max(0.05, max(0.0, margin) / 100.0) / (1 + hamming)

    def _record_robot_pose(self, image_key, frame):
        arrival = self.image_wall_times.get(image_key)
        candidate_ids = list(frame["candidates"])
        estimates = [frame["candidates"][tag_id] for tag_id in candidate_ids]
        weights = [
            frame.get("weights", {}).get(tag_id, 1.0)
            for tag_id in candidate_ids
        ]
        if arrival is None or not estimates:
            return
        try:
            estimate = combine_robot_pose_estimates(estimates, weights=weights)
            trajectory = self.read_trajectory()
            if trajectory and trajectory.get("active", True):
                truth = interpolate_robot_pose(
                    trajectory.get("poses", []), arrival)
                elapsed = arrival - float(trajectory["start_monotonic"])
                if truth is None:
                    return
            else:
                truth = {
                    "x": float(self.control["tag"]["robot_x"]),
                    "y": float(self.control["tag"]["robot_y"]),
                    "yaw": float(self.control["tag"]["robot_yaw"]),
                }
                elapsed = arrival - self.reset_wall
            error = robot_pose_error(estimate, truth)
            self.robot_pose_seq += 1
            sample = {
                "seq": self.robot_pose_seq,
                "elapsed_s": max(0.0, float(elapsed)),
                "robot_x": float(estimate["x"]),
                "robot_y": float(estimate["y"]),
                "robot_yaw": float(estimate["yaw"]),
                "truth_x": float(truth["x"]),
                "truth_y": float(truth["y"]),
                "truth_yaw": float(truth["yaw"]),
                "true_range_m": true_camera_tag_range(self.control["tag"], truth),
                "true_heading_deg": float(truth["yaw"]),
                "tag_ids": sorted(frame["candidates"]),
                "tag_count": len(estimates),
                "_sample_monotonic": float(arrival),
                **error,
            }
            self.robot_pose_samples.append(sample)
            self.latest_robot_pose = sample
        except (KeyError, TypeError, ValueError, OverflowError):
            return

    def on_detections(self, msg):
        if self.control is None:
            return
        now = time.monotonic()
        if now - self.reset_wall < .35:
            return
        image_key = stamp_key(msg.header)
        if image_key not in self.fresh_image_stamps:
            return
        self.tag_frames += 1
        self.det_times.append(now)
        ds = []
        for detection in msg.detections:
            if detection.id not in (0, 1, 2, 3):
                continue
            item = {
                "id": int(detection.id),
                "margin": float(detection.decision_margin),
                "hamming": int(detection.hamming),
                "corners": [
                    (float(point.x), float(point.y))
                    for point in detection.corners
                ],
            }
            ds.append(item)
            self.margins.append(float(detection.decision_margin))

        detected_ids = sorted({item["id"] for item in ds})
        self.latest_detected_tag_ids = detected_ids
        if detected_ids:
            self.hits += 1
            if image_key not in self.processed_pose_stamp_set:
                frame = self._pending_pose_frame(image_key, now)
                frame["detected_ids"] = set(detected_ids)
                frame["weights"] = {
                    item["id"]: self._detection_quality_weight(item) for item in ds
                }
                frame["detection_seen"] = now
        else:
            self.pending_pose_frames.pop(image_key, None)
            self._mark_pose_stamp_processed(image_key)

        self.detected[round(stamp(msg.header), 4)] = ds
        if len(self.detected) > 8:
            self.detected.pop(next(iter(self.detected)))
        image_arrival = self.image_wall_times.get(image_key)
        if image_arrival is not None:
            # Use the exact source image timestamp rather than a nearest-frame
            # guess. This remains correct when detector latency exceeds the
            # small preview deque's retention window.
            self.latencies_ms.append(
                max(0.0, (now - image_arrival) * 1000.0)
            )
        nearest = min(
            self.rgb,
            key=lambda item: abs(item[0] - stamp(msg.header)),
            default=None,
        )
        if nearest and abs(nearest[0] - stamp(msg.header)) < .03:
            have_tf = any(
                key in self.latest_tfs
                and abs(self.latest_tfs[key]["stamp"] - stamp(msg.header)) < .06
                for key in detected_ids
            )
            if not ds or have_tf or now - self.last_preview > .85:
                self.preview(nearest[1], ds)
        self.last_stamp = stamp(msg.header)
        self._flush_pending_pose_frames(now)

    def on_tf(self, msg):
        cfg = self.control
        if cfg is None or time.monotonic() - self.reset_wall < .35:
            return
        now = time.monotonic()
        stamp_for_preview = None
        for transform in msg.transforms:
            child = transform.child_frame_id
            if child not in {f"observed_tag_{i}" for i in range(4)}:
                continue
            image_key = stamp_key(transform.header)
            if image_key not in self.fresh_image_stamps:
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            tag_id = int(child.rsplit("_", 1)[-1])
            observed = {
                "x": float(translation.x),
                "y": float(translation.y),
                "z": float(translation.z),
                "quaternion": (
                    float(rotation.x), float(rotation.y),
                    float(rotation.z), float(rotation.w),
                ),
                "stamp": stamp(transform.header),
            }
            self.latest_tfs[tag_id] = observed
            stamp_for_preview = observed["stamp"]
            self.tf_tag_messages += 1
            self.tf_last_parent = transform.header.frame_id
            self.tf_last_child = child
            self.tf_last_stamp = observed["stamp"]

            image_frame = self.image_frame_ids.get(image_key)
            if not optical_frame_matches(
                    transform.header.frame_id, image_frame):
                self.tf_parent_rejected += 1
                continue
            if image_key in self.processed_pose_stamp_set:
                continue

            tag_config = {**cfg["tag"], "tag_id": tag_id}
            try:
                tag_error = comparison(
                    tag_config,
                    (observed["x"], observed["y"], observed["z"]),
                    observed["quaternion"],
                )
                estimate = estimate_robot_pose(
                    tag_config,
                    (observed["x"], observed["y"], observed["z"]),
                    observed["quaternion"],
                )
            except (KeyError, TypeError, ValueError, OverflowError):
                continue
            if tag_error is None:
                continue

            self.errors.append(tag_error)
            self.pose_count += 1
            self.latest_observed = observed

            frame = self._pending_pose_frame(image_key, now)
            if frame["detected_ids"] is not None and tag_id not in frame["detected_ids"]:
                continue
            frame["candidates"][tag_id] = estimate

        self._flush_pending_pose_frames(now)

        if stamp_for_preview is not None:
            preview_key = round(stamp_for_preview, 4)
            detections = self.detected.get(preview_key)
            if detections:
                nearest = min(
                    self.rgb,
                    key=lambda item: abs(item[0] - stamp_for_preview),
                    default=None,
                )
                if nearest and abs(nearest[0] - stamp_for_preview) < .03:
                    self.preview(nearest[1], detections)
        if len(self.errors) > 5000:
            self.errors = self.errors[-5000:]

    def preview(self, msg, detections):
        now = time.monotonic()
        # Do not re-display an old camera frame immediately after moving.
        if now - self.reset_wall < 0.35:
            return
        if now - self.last_preview < 0.35:
            return
        if msg.encoding.lower() not in ("rgb8", "bgr8"):
            return
        a=np.frombuffer(msg.data,np.uint8)
        if a.size<msg.step*msg.height or msg.step<msg.width*3:
            return
        image=a[:msg.step*msg.height].reshape(
            msg.height,msg.step)[:,:msg.width*3].reshape(
                msg.height,msg.width,3).copy()
        if msg.encoding.lower()=="rgb8":
            image=cv2.cvtColor(image,cv2.COLOR_RGB2BGR)
        scale=min(1.0,960.0/max(1,msg.width))
        if scale<1.0:
            image=cv2.resize(image,None,fx=scale,fy=scale,
                             interpolation=cv2.INTER_AREA)
        for d in detections:
            points=np.array(d["corners"],np.float32)*scale
            poly=np.round(points).astype(np.int32).reshape(-1,1,2)
            cv2.polylines(image,[poly],True,(0,235,255),2,cv2.LINE_AA)
            mx,my=np.mean(points,axis=0)
            cv2.putText(image,f'Tag {d["id"]}, margin {d["margin"]:.1f}',
                        (max(5,int(mx)+8),max(18,int(my)-12)),
                        cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,230),2)
            pose=self.latest_tfs.get(d["id"])
            if pose and abs(pose["stamp"]-stamp(msg.header)) < .09 and self.camera_info:
                self.draw_axes(image,pose,scale)
        sigma=self.control["tag"]["noise_sigma"] if self.control else 0
        cv2.putText(image,f'AprilTag 16h5 | RGB noise sigma={sigma:.1f}/255',
                    (10,25),cv2.FONT_HERSHEY_SIMPLEX,.62,(220,255,220),2)
        ok,jpg=cv2.imencode(".jpg",image,[cv2.IMWRITE_JPEG_QUALITY,75])
        if ok:
            tmp=self.preview_file.with_suffix(".tmp")
            tmp.write_bytes(jpg.tobytes())
            tmp.replace(self.preview_file)
            self.last_preview=now
            self.preview_times.append(now)
            self.preview_resolution = [int(image.shape[1]), int(image.shape[0])]

    def draw_axes(self,image,pose,scale):
        # Project TF coordinate axes (not a simulated or fabricated overlay).
        from tag_math import rotate_quaternion
        v=np.array([pose["x"],pose["y"],pose["z"]],float)
        if v[2]<.01:
            return
        K=self.camera_info.k
        def project(point):
            if point[2]<=.01:
                return None
            return (int(round((K[0]*point[0]/point[2]+K[2])*scale)),
                    int(round((K[4]*point[1]/point[2]+K[5])*scale)))
        base=project(v)
        if base is None:
            return
        length=min(.10,float(self.control["tag"]["size"]))
        for axis,color in (((1,0,0),(0,0,255)),
                           ((0,1,0),(0,255,0)),
                           ((0,0,1),(255,0,0))):
            target=v+np.array(rotate_quaternion(pose["quaternion"],axis))*length
            p=project(target)
            if p is not None:
                cv2.arrowedLine(image,base,p,color,2,cv2.LINE_AA,tipLength=.2)

    def write_status(self):
        now=time.monotonic()
        window=[t for t in self.det_times if now-t<=3]
        rgb_window=[t for t in self.rgb_times if now-t<=3]
        preview_window=[t for t in self.preview_times if now-t<=5]
        def observed_fps(samples):
            if len(samples) < 2:
                return None
            seconds = samples[-1] - samples[0]
            return round((len(samples)-1)/seconds, 2) if seconds > 0 else None
        det_fps=((len(window)-1)/(window[-1]-window[0])
                 if len(window)>1 and window[-1]>window[0] else None)
        latencies=sorted(self.latencies_ms)
        p50=latencies[len(latencies)//2] if latencies else None
        p95=latencies[min(len(latencies)-1,
                          math.ceil(.95*len(latencies))-1)] if latencies else None
        robot_samples = recent_robot_pose_samples(
            self.robot_pose_samples, now, window_s=5.0
        )
        self.robot_pose_samples = deque(robot_samples, maxlen=1000)
        latest_pose = robot_samples[-1] if robot_samples else None
        self.latest_robot_pose = latest_pose
        visible_robot_samples = [
            {key: value for key, value in sample.items()
             if key != "_sample_monotonic"}
            for sample in robot_samples
        ]
        summary = {"updated_wall":time.time(),"epoch":self.epoch,
                   "tag_id":self.control["tag"]["tag_id"] if self.control else None,
                   "rgb_frames":self.rgb_count,
                   "rgb_resolution":self.rgb_resolution,
                   "rgb_received_fps":observed_fps(rgb_window),
                   "preview_resolution":self.preview_resolution,
                   "preview_fps":observed_fps(preview_window),
                   "paired_frames":self.paired_frames,
                   "unpaired_frames":self.rejected_info_frames,
                   "image_subscribers":self.pub.get_subscription_count(),
                   "info_subscribers":self.pub_info.get_subscription_count(),
                   "detector_frames":self.tag_frames,
                   "detected_frames":self.hits,"pose_frames":self.pose_count,
                   "latest_detected_tag_ids":self.latest_detected_tag_ids,
                   "tf_tag_messages":self.tf_tag_messages,
                   "tf_parent_rejected":self.tf_parent_rejected,
                   "tf_last_parent":self.tf_last_parent,
                   "tf_last_child":self.tf_last_child,
                   "tf_last_stamp":self.tf_last_stamp,
                   "last_image_frame":self.last_image_frame,
                   "detection_pct":round(100*self.hits/self.tag_frames,2)
                       if self.tag_frames else None,
                   "detector_fps":round(det_fps,2) if det_fps else None,
                   "image_to_detection_p50_ms":round(p50,2) if p50 is not None else None,
                   "image_to_detection_p95_ms":round(p95,2) if p95 is not None else None,
                   "position_rmse_m":summarize(
                       [e["position_error_m"] for e in self.errors]),
                   "range_rmse_m":summarize(
                       [e["range_error_m"] for e in self.errors]),
                   "bearing_rmse_deg":summarize(
                       [e["bearing_error_deg"] for e in self.errors]),
                   "normal_axis_rmse_deg":summarize(
                       [e["normal_axis_error_deg"] for e in self.errors
                        if "normal_axis_error_deg" in e]),
                   "robot_x_rmse_m":summarize([s["dx"] for s in robot_samples]),
                   "robot_y_rmse_m":summarize([s["dy"] for s in robot_samples]),
                   "robot_position_rmse_m":summarize(
                       [s["position_error_m"] for s in robot_samples]),
                   "robot_heading_rmse_deg":summarize(
                       [s["heading_error_deg"] for s in robot_samples]),
                   "robot_pose_window_s":5.0,
                   "robot_pose_sample_count":len(robot_samples),
                   "robot_pose_estimate":(
                       {key: value for key, value in latest_pose.items()
                        if key != "_sample_monotonic"}
                       if latest_pose else None
                   ),
                   "robot_pose_samples":visible_robot_samples,
                   "decision_margin_mean":round(sum(self.margins)/len(self.margins),2)
                        if self.margins else None,
                   "true_translation":list(expected_translation(self.control["tag"]))
                        if self.control else None,
                   "observed_translation":self.latest_observed,
                   "camera_info_valid":self.camera_info is not None,
                   "camera_info_focal_px":round(float(self.camera_info.k[0]),2)
                       if self.camera_info is not None else None,
                   "noise_sigma":self.control["tag"]["noise_sigma"]
                       if self.control else 0,
                   "preview_age_s":round(now-self.last_preview,2)
                        if self.last_preview else None,
                  }
        tmp=self.status_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(summary,allow_nan=False))
        tmp.replace(self.status_file)


def main():
    if len(sys.argv)!=2:
        raise SystemExit("Usage: tag_monitor.py result_folder")
    rclpy.init()
    node = None
    try:
        node = TagMonitor(sys.argv[1])
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # A lab stop/restart intentionally sends a shutdown signal.
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__=="__main__":
    main()
