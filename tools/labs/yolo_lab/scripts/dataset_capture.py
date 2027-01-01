#!/usr/bin/env python3

import csv
import hashlib
import json
import math
import os
import random
import struct
import time
import zlib
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from shared.experiment_results import run_metadata, write_result

import cv2
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

from capture_support import RenderSyncGate, pose_error, summarize_timings


def quat_normalize(q):
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w)
    if n <= 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (x/n, y/n, z/n, w/n)


def quat_conjugate(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz,
    )


def quat_rotate(q, v):
    qn = quat_normalize(q)
    vx, vy, vz = v
    rq = quat_multiply(
        quat_multiply(qn, (vx, vy, vz, 0.0)),
        quat_conjugate(qn),
    )
    return np.array([rq[0], rq[1], rq[2]], dtype=np.float64)


def quat_from_rpy(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return quat_normalize((
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ))


def world_to_frame(frame_t, frame_q, point_world):
    return quat_rotate(quat_conjugate(frame_q), point_world - frame_t)


def quat_to_rotmat(q):
    x, y, z, w = quat_normalize(q)
    return np.array([
        [1.0 - 2.0*(y*y + z*z), 2.0*(x*y - z*w), 2.0*(x*z + y*w)],
        [2.0*(x*y + z*w), 1.0 - 2.0*(x*x + z*z), 2.0*(y*z - x*w)],
        [2.0*(x*z - y*w), 2.0*(y*z + x*w), 1.0 - 2.0*(x*x + y*y)],
    ], dtype=np.float64)


def load_stl_vertices(path):
    path = Path(path)
    raw = path.read_bytes()

    if len(raw) >= 84:
        tri_count = struct.unpack_from('<I', raw, 80)[0]
        if 84 + tri_count * 50 == len(raw):
            vertices = []
            offset = 84
            for _ in range(tri_count):
                offset += 12
                for _ in range(3):
                    vertices.append(struct.unpack_from('<fff', raw, offset))
                    offset += 12
                offset += 2
            return np.asarray(vertices, dtype=np.float64)

    vertices = []
    for line in raw.decode('utf-8', errors='ignore').splitlines():
        parts = line.strip().split()
        if len(parts) == 4 and parts[0].lower() == 'vertex':
            vertices.append(tuple(float(x) for x in parts[1:]))

    if not vertices:
        raise RuntimeError(f'Could not parse STL vertices: {path}')

    return np.asarray(vertices, dtype=np.float64)


def image_to_bgr(msg):
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise RuntimeError(f'Unsupported image encoding: {msg.encoding}')

    row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = row[:, :msg.width * 3].reshape(msg.height, msg.width, 3)

    if msg.encoding == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img.copy()


def write_labeled_preview(bgr, boxes, directory, split, stem, number):
    """Publish a small annotated image only after JPEG, labels and CSV are saved.

    This preview is separate from inspector previews and never participates in
    train/val/test. Atomic writes make dashboard polling safe.
    """
    height, width = bgr.shape[:2]
    target_width = min(width, 960)
    if target_width < width:
        target_height = max(1, int(round(height * target_width / width)))
        display = cv2.resize(bgr, (target_width, target_height),
                             interpolation=cv2.INTER_AREA)
    else:
        display = bgr.copy()
    out_h, out_w = display.shape[:2]
    for xc, yc, bw, bh, _depth in boxes:
        x0 = max(0, min(out_w-1, round((xc-bw/2)*out_w)))
        x1 = max(0, min(out_w-1, round((xc+bw/2)*out_w)))
        y0 = max(0, min(out_h-1, round((yc-bh/2)*out_h)))
        y1 = max(0, min(out_h-1, round((yc+bh/2)*out_h)))
        cv2.rectangle(display, (x0, y0), (x1, y1), (0, 220, 120), 2)
    caption = (f"#{number}  {split}  {len(boxes)} shuttle boxes" if boxes
               else f"#{number}  {split}  NEGATIVE - no shuttle boxes")
    cv2.putText(display, caption, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(display, caption, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (240, 250, 245), 1, cv2.LINE_AA)
    good, encoded = cv2.imencode(".jpg", display,
                                 [int(cv2.IMWRITE_JPEG_QUALITY), 75])
    if not good:
        raise OSError("Unable to encode live labelled preview")
    folder = directory / "capture_preview"
    folder.mkdir(parents=True, exist_ok=True)
    filename = folder / "latest.jpg"
    temp = folder / "latest.jpg.tmp"
    temp.write_bytes(encoded.tobytes())
    temp.replace(filename)
    doc = {
        "updated_wall": time.time(), "saved_images": number,
        "split": split, "boxes": len(boxes), "frame": stem,
        "original_resolution": [width, height],
    }
    meta = folder / "latest.json"
    pending = folder / "latest.json.tmp"
    pending.write_text(json.dumps(doc) + "\n", encoding="utf-8")
    pending.replace(meta)
    return doc


class FastYoloDatasetCapture(Node):
    def __init__(self):
        super().__init__('yolo_dataset_fast_capture')

        self.declare_parameter(
            'output_dir',
            str(Path.home() / 'Desktop' / 'yoloshuttle' / 'dataset' / 'gazebo_scrobot'),
        )
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('status_topic', '/debug/yolo_dataset_status')

        self.declare_parameter('world_name', 'yolo_dataset')
        self.declare_parameter('camera_entity', 'yolo_camera_rig')
        self.declare_parameter('camera_trigger_topic', '/yolo/camera/color/trigger')
        self.declare_parameter('camera_pose_topic', '/yolo/camera/pose')
        self.declare_parameter('pose_service_timeout_s', 3.0)
        self.declare_parameter('pose_service_wait_timeout_s', 8.0)
        self.declare_parameter('pose_verification_timeout_s', 1.5)
        self.declare_parameter('pose_position_tolerance_m', 0.01)
        self.declare_parameter('pose_orientation_tolerance_deg', 1.0)
        self.declare_parameter('trigger_retry_timeout_s', 2.0)
        self.declare_parameter('camera_startup_trigger_interval_s', 0.75)
        self.declare_parameter('max_trigger_retries', 3)
        self.declare_parameter('max_render_sync_attempts', 8)
        self.declare_parameter('simulation_rtf_cap', 0.25)
        self.declare_parameter('target_images', 1200)
        self.declare_parameter('capture_preview_every_n', 5)
        self.declare_parameter('shuttle_count', 40)
        self.declare_parameter('spawn_workers', 8)

        self.declare_parameter('random_seed', 42)
        self.declare_parameter('positive_pose_fraction', 0.85)
        self.declare_parameter('negative_keep_probability', 0.35)
        self.declare_parameter('min_focus_range', 0.50)
        self.declare_parameter('max_focus_range', 1.68)
        self.declare_parameter('yaw_jitter_deg', 25.0)

        self.declare_parameter('camera_height', 0.28683059)
        self.declare_parameter('camera_pitch_deg', 15.0)
        self.declare_parameter('shuttle_z', 0.050)

        self.declare_parameter('court_length', 13.40)
        self.declare_parameter('court_width', 6.10)
        self.declare_parameter('court_margin_x', 0.45)
        self.declare_parameter('court_margin_y', 0.35)
        self.declare_parameter('net_exclusion_x', 0.45)

        self.declare_parameter('min_box_pixels', 3.0)
        self.declare_parameter('jpeg_quality', 95)
        self.declare_parameter('position_group_m', 0.50)
        self.declare_parameter('yaw_group_deg', 30.0)
        self.declare_parameter('session_name', '')
        self.declare_parameter('status_json', '')
        self.declare_parameter('scene_manifest', '')

        self.output_dir = Path(
            str(self.get_parameter('output_dir').value)
        ).expanduser().resolve()
        manifest_value = str(self.get_parameter('scene_manifest').value).strip()
        self.scene_manifest_path = (
            Path(manifest_value).expanduser().resolve() if manifest_value else None
        )

        self.world_name = str(self.get_parameter('world_name').value)
        self.camera_entity = str(self.get_parameter('camera_entity').value)
        self.camera_trigger_topic = str(self.get_parameter('camera_trigger_topic').value)
        self.camera_pose_topic = str(self.get_parameter('camera_pose_topic').value)
        self.pose_service_timeout_s = max(0.2, float(self.get_parameter('pose_service_timeout_s').value))
        self.pose_service_wait_timeout_s = max(self.pose_service_timeout_s, float(self.get_parameter('pose_service_wait_timeout_s').value))
        self.pose_verification_timeout_s = max(0.2, float(self.get_parameter('pose_verification_timeout_s').value))
        self.pose_position_tolerance_m = max(0.001, float(self.get_parameter('pose_position_tolerance_m').value))
        self.pose_orientation_tolerance_rad = math.radians(max(0.1, float(self.get_parameter('pose_orientation_tolerance_deg').value)))
        self.simulation_rtf_cap = min(1.0, max(0.1, float(self.get_parameter('simulation_rtf_cap').value)))
        self.trigger_retry_timeout_s = max(0.2, float(self.get_parameter('trigger_retry_timeout_s').value))
        self.camera_startup_trigger_interval_s = max(
            0.25, float(self.get_parameter('camera_startup_trigger_interval_s').value))
        self.max_trigger_retries = max(0, int(self.get_parameter('max_trigger_retries').value))
        self.max_render_sync_attempts = max(2, int(self.get_parameter('max_render_sync_attempts').value))
        self.target_images = max(1, int(self.get_parameter('target_images').value))
        self.capture_preview_every_n = max(
            1, int(self.get_parameter('capture_preview_every_n').value))
        self.shuttle_count = max(1, int(self.get_parameter('shuttle_count').value))

        self.rng = random.Random(int(self.get_parameter('random_seed').value))
        self.positive_pose_fraction = min(
            1.0, max(0.0, float(self.get_parameter('positive_pose_fraction').value))
        )
        self.negative_keep_probability = min(
            1.0, max(0.0, float(self.get_parameter('negative_keep_probability').value))
        )
        self.min_focus_range = float(self.get_parameter('min_focus_range').value)
        self.max_focus_range = float(self.get_parameter('max_focus_range').value)
        self.yaw_jitter_rad = math.radians(
            max(0.0, float(self.get_parameter('yaw_jitter_deg').value))
        )

        self.camera_height = float(self.get_parameter('camera_height').value)
        self.camera_pitch = math.radians(
            float(self.get_parameter('camera_pitch_deg').value)
        )
        self.shuttle_z = float(self.get_parameter('shuttle_z').value)

        self.court_length = float(self.get_parameter('court_length').value)
        self.court_width = float(self.get_parameter('court_width').value)
        self.court_margin_x = max(
            0.0, float(self.get_parameter('court_margin_x').value)
        )
        self.court_margin_y = max(
            0.0, float(self.get_parameter('court_margin_y').value)
        )
        self.net_exclusion_x = max(
            0.0, float(self.get_parameter('net_exclusion_x').value)
        )

        self.min_box_pixels = max(
            1.0, float(self.get_parameter('min_box_pixels').value)
        )
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self.position_group_m = max(
            0.05, float(self.get_parameter('position_group_m').value)
        )
        self.yaw_group_rad = math.radians(
            max(1.0, float(self.get_parameter('yaw_group_deg').value))
        )

        requested_session = str(self.get_parameter('session_name').value).strip()
        self.session_name = requested_session or time.strftime('s%Y%m%d_%H%M%S')

        # Source-of-truth for YOLO resources now lives in tools/labs/yolo_lab,
        # rather than relying on installed legacy scrobot_debug resources.
        repo_root = Path(__file__).resolve().parents[4]
        sim_share = repo_root / 'src/scrobot_simulation'

        # Use the exact visual mesh for labels, but deduplicate its triangle
        # vertices and keep all projection math vectorized. We first reject
        # shuttles whose centers are outside the RGB FOV, so only potentially
        # visible shuttles pay the detailed projection cost.
        visual_vertices = load_stl_vertices(
            sim_share / 'models' / 'shuttle' / 'meshes' / 'shuttle.STL'
        )
        self.label_mesh_vertices = np.unique(visual_vertices, axis=0)
        self.get_logger().info(
            f'Exact visual-label vertices: {len(self.label_mesh_vertices)} '
            '(deduplicated shuttle.STL)'
        )
        self.latest_image = None
        self.latest_image_crc = None
        self.image_seq = 0
        self.camera_info = None
        self.latest_camera_pose = None
        self.camera_pose_seq = 0
        self.shuttles = []
        self.scene_spawned = False
        self.scene_manifest_data = {}
        self.shuttle_layout_sha256 = None

        self.camera_position = np.array(
            [2.0, 0.0, self.camera_height], dtype=np.float64
        )
        self.camera_yaw = 0.0
        self.camera_color_q = quat_from_rpy(0.0, self.camera_pitch, 0.0)

        # camera_color_frame -> camera_color_optical_frame
        self.color_to_optical_q = quat_from_rpy(-math.pi / 2.0, 0.0, -math.pi / 2.0)

        self.waiting_for_fresh_frame = False
        self.waiting_for_pose_command = False
        self.waiting_for_pose_verification = False
        self.pose_future = None
        self.pending_camera_pose = None
        self.pose_command_started_wall = None
        self.pose_service_wait_started_wall = None
        self.pose_verify_wall_start = None
        self.pose_seq_before_command = 0
        self.last_pose_error = None
        self.pose_verification = None
        self.capture_started_wall = time.time()
        self.attempt_started_wall = None
        self.attempt_active = False
        self.trigger_calls = 0
        self.capture_outcomes = {name: 0 for name in (
            'saved', 'target_view_rejected', 'negative_view_skipped',
            'rgb_timeout', 'stale_render', 'unstable_render',
            'pose_service_unavailable', 'pose_service_timeout',
            'pose_service_rejected', 'pose_mismatch', 'trigger_failed',
            'capture_interrupted', 'image_decode_failed', 'image_write_failed',
            'label_write_failed', 'metadata_write_failed')}
        self.timing_samples = {name: [] for name in (
            'pose_service_ms', 'pose_verify_ms', 'trigger_ms',
            'wait_rgb_ms', 'label_ms', 'write_ms', 'preview_ms', 'attempt_ms')}
        self.last_outcome = None
        self.last_observed_pose = None
        self.teleport_stamp_ns = 0
        self.frame_index = 0
        self.saved_images = 0
        self.pose_attempts = 0
        self.pose_kind = 'waiting'
        self.finished = False
        self.state = 'WAITING_FOR_CAMERA'
        self.camera_startup_ready = False
        self.camera_startup_trigger_attempts = 0
        self.camera_startup_trigger_publishes = 0
        self.camera_startup_last_status_wall = 0.0
        self.camera_startup_last_log_wall = 0.0
        self.camera_startup_timer = None
        self.finalized = False
        self.stop_request = self.output_dir / ".finish_early.request"

        self.last_saved_split = ''
        self.last_saved_boxes = 0
        self.last_saved_focus_boxes = 0
        self.last_reported_state = None
        requested_status = str(self.get_parameter('status_json').value).strip()
        self.status_json = Path(requested_status).expanduser() if requested_status else None
        self.last_timings = {
            'teleport_ms': 0.0, 'pose_service_ms': 0.0,
            'pose_verify_ms': 0.0, 'trigger_ms': 0.0,
            'wait_rgb_ms': 0.0, 'label_ms': 0.0,
            'write_ms': 0.0, 'preview_ms': 0.0, 'attempt_ms': 0.0,
        }
        self.wait_rgb_wall_start = None
        self.last_trigger_wall_time = None
        self.trigger_retry_count = 0
        self.trigger_phase = 'idle'
        self.trigger_image_seq = 0
        self.pre_teleport_crc = None
        self.candidate_render_crc = None
        self.render_sync_attempts = 0
        self.render_sync_gate = RenderSyncGate(self.max_render_sync_attempts)

        self._prepare_output()

        self.status_pub = self.create_publisher(
            String,
            str(self.get_parameter('status_topic').value),
            10,
        )
        self.trigger_pub = self.create_publisher(Bool, self.camera_trigger_topic, 10)
        self.set_pose_client = self.create_client(
            SetEntityPose, f'/world/{self.world_name}/set_pose')

        self.create_subscription(
            Image,
            str(self.get_parameter('image_topic').value),
            self.image_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter('camera_info_topic').value),
            self.camera_info_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            TFMessage, self.camera_pose_topic, self.camera_pose_cb,
            qos_profile_sensor_data)

        # Startup camera probing must not depend on /clock. Gazebo can be
        # running while simulated time or the first rendered sensor frame is
        # still initializing, so retry the trigger on a steady wall clock.
        self.camera_startup_timer = self.create_timer(
            self.camera_startup_trigger_interval_s,
            self._camera_startup_step,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

        # Dataset work remains driven by simulation time for reproducibility.
        self.create_timer(0.01, self.capture_step)

        self.get_logger().info(
            f'FAST YOLO dataset capture target={self.target_images}, '
            f'shuttles={self.shuttle_count}, output={self.output_dir}'
        )
        # Publish WAITING_FOR_CAMERA at process startup instead of waiting for
        # the first state transition (which may never occur on a failed boot).
        self.publish_status(force=True)

    def _camera_readiness(self):
        """Return explicit camera input and trigger-bridge startup diagnostics."""
        trigger_subscribers = (
            self.trigger_pub.get_subscription_count()
            if hasattr(self, 'trigger_pub') else 0
        )
        return {
            'rgb_received': self.latest_image is not None,
            'camera_info_received': self.camera_info is not None,
            'trigger_bridge_subscribers': trigger_subscribers,
            'startup_trigger_attempts': self.camera_startup_trigger_attempts,
            'startup_trigger_publishes': self.camera_startup_trigger_publishes,
            'ready': self.camera_startup_ready,
        }

    def _camera_startup_step(self):
        """Retry camera triggers on steady time until RGB and CameraInfo arrive."""
        if self.finished or self.camera_startup_ready:
            if self.camera_startup_timer is not None:
                self.camera_startup_timer.cancel()
            return

        rgb_ready = self.latest_image is not None
        info_ready = self.camera_info is not None
        if rgb_ready and info_ready:
            self.camera_startup_ready = True
            if self.camera_startup_timer is not None:
                self.camera_startup_timer.cancel()
            self._set_state('CAMERA_READY')
            self.get_logger().info(
                'Camera startup ready: RGB and CameraInfo received after '
                f'{self.camera_startup_trigger_publishes} trigger publish(es).'
            )
            return

        self.camera_startup_trigger_attempts += 1
        published = self._trigger_camera()
        if published:
            self.camera_startup_trigger_publishes += 1
            self._set_state('WAITING_FOR_CAMERA')

        now = time.monotonic()
        if now - self.camera_startup_last_status_wall >= 2.0:
            self.camera_startup_last_status_wall = now
            self.publish_status(force=True, log=False)

        if now - self.camera_startup_last_log_wall >= 5.0:
            self.camera_startup_last_log_wall = now
            trigger_subscribers = self.trigger_pub.get_subscription_count()
            self.get_logger().warning(
                'Camera startup still waiting: '
                f'RGB={"ready" if rgb_ready else "missing"}, '
                f'CameraInfo={"ready" if info_ready else "missing"}, '
                f'trigger_bridge_subscribers={trigger_subscribers}, '
                f'trigger_attempts={self.camera_startup_trigger_attempts}, '
                f'trigger_publishes={self.camera_startup_trigger_publishes}.'
            )

    def _prepare_output(self):
        for split in ('train', 'val', 'test'):
            (self.output_dir / 'images' / split).mkdir(parents=True, exist_ok=True)
            (self.output_dir / 'labels' / split).mkdir(parents=True, exist_ok=True)

        (self.output_dir / 'data.yaml').write_text(
            f'path: {self.output_dir}\n'
            'train: images/train\n'
            'val: images/val\n'
            'test: images/test\n\n'
            'names:\n'
            '  0: Shuttlecock\n'
        )

        self.metadata_path = self.output_dir / 'metadata.csv'
        if not self.metadata_path.exists():
            with self.metadata_path.open('w', newline='') as f:
                csv.writer(f).writerow([
                    'frame', 'session', 'split', 'camera_x', 'camera_y',
                    'camera_yaw_rad', 'boxes', 'focus_boxes', 'group_key',
                    'image_seq', 'image_crc32',
                ])
        self.attempts_path = self.output_dir / 'capture_attempts.csv'
        if not self.attempts_path.exists():
            with self.attempts_path.open('w', newline='') as f:
                csv.writer(f).writerow([
                    'attempt', 'outcome', 'pose_kind', 'requested_x', 'requested_y',
                    'requested_z', 'requested_yaw_rad', 'observed_x', 'observed_y',
                    'observed_z', 'position_error_m', 'orientation_error_rad',
                    'trigger_calls', 'render_sync_frames', 'image_seq', 'image_crc32',
                    'pose_service_ms', 'pose_verify_ms', 'trigger_ms', 'wait_rgb_ms',
                    'label_ms', 'write_ms', 'preview_ms', 'attempt_ms',
                ])

    def image_cb(self, msg):
        self.latest_image = msg
        self.latest_image_crc = zlib.crc32(msg.data)
        self.image_seq += 1

    def camera_info_cb(self, msg):
        if msg.width > 0 and msg.height > 0 and len(msg.k) >= 9:
            self.camera_info = msg

    def camera_pose_cb(self, msg):
        for transform in msg.transforms:
            child = str(transform.child_frame_id).strip('/').split('/')[-1]
            if child != self.camera_entity:
                continue
            t = transform.transform.translation
            q = transform.transform.rotation
            self.latest_camera_pose = {
                'position': (float(t.x), float(t.y), float(t.z)),
                'quaternion': (float(q.x), float(q.y), float(q.z), float(q.w)),
                'received_wall': time.perf_counter(),
            }
            self.camera_pose_seq += 1
            break

    @staticmethod
    def _image_stamp_ns(msg):
        return (
            int(msg.header.stamp.sec) * 1_000_000_000
            + int(msg.header.stamp.nanosec)
        )

    def _court_limits(self):
        return (
            self.court_length * 0.5 - self.court_margin_x,
            self.court_width * 0.5 - self.court_margin_y,
        )

    def _camera_pose_safe(self, x, y):
        half_l, half_w = self._court_limits()
        if not (-half_l <= x <= half_l and -half_w <= y <= half_w):
            return False
        return abs(x) >= self.net_exclusion_x

    def _load_scene_shuttles(self):
        """Load label geometry for static shuttles already present in the SDF."""
        self._set_state('LOADING_STATIC_SHUTTLES')
        if self.scene_manifest_path is None or not self.scene_manifest_path.is_file():
            raise RuntimeError(
                'Dataset scene manifest is missing; rebuild the dataset world before capture.'
            )
        try:
            manifest = json.loads(
                self.scene_manifest_path.read_text(encoding='utf-8'))
        except (OSError, ValueError) as exc:
            raise RuntimeError('Dataset scene manifest is invalid: ' + str(exc)) from exc
        if (not isinstance(manifest, dict)
                or manifest.get('world') != self.world_name
                or manifest.get('camera_entity') != self.camera_entity):
            raise RuntimeError('Dataset scene manifest does not match the active Gazebo world')

        self.scene_manifest_data = manifest
        entries = manifest.get('shuttles')
        if not isinstance(entries, list) or len(entries) != self.shuttle_count:
            raise RuntimeError(
                'Dataset scene manifest shuttle count does not match capture settings'
            )

        layout_bytes = json.dumps(entries, sort_keys=True, separators=(',', ':')).encode('utf-8')
        self.shuttle_layout_sha256 = hashlib.sha256(layout_bytes).hexdigest()
        loaded = []
        for index, entry in enumerate(entries):
            expected_name = f'yolo_shuttle_{index:03d}'
            if not isinstance(entry, dict) or entry.get('name') != expected_name:
                raise RuntimeError('Dataset scene manifest has invalid shuttle names')
            try:
                position = np.array([
                    float(entry['x']), float(entry['y']), float(entry['z'])
                ], dtype=np.float64)
                roll = float(entry['roll_rad'])
                pitch = float(entry['pitch_rad'])
                yaw = float(entry['yaw_rad'])
            except (KeyError, TypeError, ValueError) as exc:
                raise RuntimeError(
                    f'Invalid pose for {expected_name} in dataset scene manifest'
                ) from exc
            if not (np.isfinite(position).all()
                    and math.isfinite(roll) and math.isfinite(pitch)
                    and math.isfinite(yaw)):
                raise RuntimeError(
                    f'Non-finite pose for {expected_name} in dataset scene manifest'
                )
            q = quat_from_rpy(roll, pitch, yaw)
            world_vertices = (
                (quat_to_rotmat(q) @ self.label_mesh_vertices.T).T + position
            )
            loaded.append({
                'name': expected_name, 't': position, 'q': q,
                'world_vertices': world_vertices,
                'roll': roll, 'pitch': pitch, 'yaw': yaw,
            })

        self.shuttles = loaded
        self.scene_spawned = True
        self._set_state('STATIC_SCENE_READY')
        self.get_logger().info(
            f'Loaded {len(self.shuttles)} static visual-only shuttles '
            'from the dataset world manifest.'
        )

    def _sample_random_camera_pose(self):
        half_l, half_w = self._court_limits()
        for _ in range(64):
            x = self.rng.uniform(-half_l, half_l)
            y = self.rng.uniform(-half_w, half_w)
            if self._camera_pose_safe(x, y):
                return (
                    np.array([x, y, self.camera_height], dtype=np.float64),
                    self.rng.uniform(-math.pi, math.pi),
                    'random',
                )
        return (
            np.array([2.0, 0.0, self.camera_height], dtype=np.float64),
            self.rng.uniform(-math.pi, math.pi),
            'random',
        )

    def _sample_target_camera_pose(self):
        if not self.shuttles:
            return None

        dz = self.camera_height - self.shuttle_z

        for _ in range(96):
            shuttle = self.rng.choice(self.shuttles)
            desired_range = self.rng.uniform(
                self.min_focus_range,
                self.max_focus_range,
            )

            horizontal = math.sqrt(
                max(0.05 * 0.05, desired_range * desired_range - dz * dz)
            )
            bearing = self.rng.uniform(-math.pi, math.pi)
            direction = np.array(
                [math.cos(bearing), math.sin(bearing)],
                dtype=np.float64,
            )

            camera_xy = shuttle['t'][:2] - horizontal * direction
            yaw = bearing + self.rng.uniform(
                -self.yaw_jitter_rad,
                self.yaw_jitter_rad,
            )

            if self._camera_pose_safe(camera_xy[0], camera_xy[1]):
                return (
                    np.array(
                        [camera_xy[0], camera_xy[1], self.camera_height],
                        dtype=np.float64,
                    ),
                    yaw,
                    'target',
                )

        return None

    def _trigger_camera(self):
        """Trigger one RGB render over the persistent ROS-Gazebo bridge."""
        t0 = time.perf_counter()
        if self.trigger_pub.get_subscription_count() < 1:
            self.last_timings['trigger_ms'] += (
                time.perf_counter() - t0) * 1000.0
            self._set_state('WAITING_FOR_TRIGGER_BRIDGE')
            return False
        message = Bool()
        message.data = True
        self.trigger_pub.publish(message)
        self.last_timings['trigger_ms'] += (
            time.perf_counter() - t0) * 1000.0
        self.trigger_calls += 1
        self.last_trigger_wall_time = time.perf_counter()
        return True

    def _teleport_camera(self, position, yaw):
        """Queue a persistent ROS SetEntityPose service request."""
        q = quat_from_rpy(0.0, self.camera_pitch, yaw)
        self.pending_camera_pose = (
            np.asarray(position, dtype=np.float64), float(yaw), q)
        self.pose_seq_before_command = self.camera_pose_seq
        self.pose_service_wait_started_wall = time.perf_counter()
        self.pose_command_started_wall = None
        self.pose_future = None
        self.waiting_for_pose_command = True
        self.waiting_for_pose_verification = False
        self.waiting_for_fresh_frame = True
        self.trigger_retry_count = 0
        self._set_state('WAITING_FOR_POSE_SERVICE')
        self._send_pose_request_if_ready()
        return True

    def _send_pose_request_if_ready(self):
        if not self.waiting_for_pose_command or self.pose_future is not None:
            return
        if not self.set_pose_client.service_is_ready():
            return
        position, _yaw, q = self.pending_camera_pose
        request = SetEntityPose.Request()
        request.entity.type = Entity.MODEL
        request.entity.name = self.camera_entity
        request.pose.position.x = float(position[0])
        request.pose.position.y = float(position[1])
        request.pose.position.z = float(position[2])
        (request.pose.orientation.x,
         request.pose.orientation.y,
         request.pose.orientation.z,
         request.pose.orientation.w) = q
        self.pose_command_started_wall = time.perf_counter()
        self.pose_future = self.set_pose_client.call_async(request)
        self._set_state('SETTING_CAMERA_POSE')

    def _handle_pose_command(self):
        if not self.waiting_for_pose_command:
            return False
        if self.pose_future is None:
            self._send_pose_request_if_ready()
            if (time.perf_counter() - self.pose_service_wait_started_wall
                    >= self.pose_service_wait_timeout_s):
                self._finish_attempt('pose_service_unavailable')
                self._set_state('POSE_SERVICE_UNAVAILABLE')
            return True
        if not self.pose_future.done():
            if (time.perf_counter() - self.pose_command_started_wall
                    >= self.pose_service_timeout_s):
                self.pose_future.cancel()
                self._finish_attempt('pose_service_timeout')
                self._set_state('POSE_SERVICE_TIMEOUT')
            return True
        try:
            response = self.pose_future.result()
        except Exception as exc:
            self.get_logger().error(f'Camera set_pose service failed: {exc}')
            self._finish_attempt('pose_service_rejected')
            self._set_state('CAMERA_TELEPORT_FAILED')
            return True

        elapsed = (time.perf_counter() - self.pose_command_started_wall) * 1000.0
        self.last_timings['pose_service_ms'] = elapsed
        self.last_timings['teleport_ms'] = elapsed
        if response is None or not response.success:
            self.get_logger().error('Gazebo rejected the camera set_pose request')
            self._finish_attempt('pose_service_rejected')
            self._set_state('CAMERA_TELEPORT_FAILED')
            return True

        position, yaw, q = self.pending_camera_pose
        self.camera_position = position
        self.camera_yaw = yaw
        self.camera_color_q = q
        self.teleport_stamp_ns = self.get_clock().now().nanoseconds
        self.waiting_for_pose_command = False
        self.waiting_for_pose_verification = True
        self.pose_verify_wall_start = time.perf_counter()
        self._set_state('WAITING_FOR_POSE_CONFIRMATION')
        return True

    def _handle_pose_verification(self):
        if not self.waiting_for_pose_verification:
            return False
        elapsed = time.perf_counter() - self.pose_verify_wall_start
        if self.camera_pose_seq > self.pose_seq_before_command and self.latest_camera_pose:
            observed = self.latest_camera_pose
            try:
                position_error, angle_error = pose_error(
                    self.camera_position, self.camera_color_q,
                    observed['position'], observed['quaternion'])
            except ValueError as exc:
                self.get_logger().warning(f'Invalid Gazebo camera pose: {exc}')
                position_error, angle_error = math.inf, math.inf
            self.last_pose_error = {
                'position_m': position_error, 'orientation_rad': angle_error}
            self.last_observed_pose = observed
            if (position_error <= self.pose_position_tolerance_m
                    and angle_error <= self.pose_orientation_tolerance_rad):
                self.last_timings['pose_verify_ms'] = elapsed * 1000.0
                self.pose_verification = {
                    'position_error_m': position_error,
                    'orientation_error_rad': angle_error,
                    'passed': True,
                }
                self.waiting_for_pose_verification = False
                self.pre_teleport_crc = self.latest_image_crc
                self.candidate_render_crc = None
                self.render_sync_gate.begin(self.pre_teleport_crc)
                self.render_sync_attempts = 0
                self.trigger_phase = 'wait_change'
                self.trigger_image_seq = self.image_seq
                if not self._trigger_camera():
                    self._finish_attempt('trigger_failed')
                    self._set_state('CAMERA_TRIGGER_FAILED')
                    return True
                self.wait_rgb_wall_start = time.perf_counter()
                self._set_state('WAITING_FOR_RENDER_CHANGE')
                return True

        if elapsed >= self.pose_verification_timeout_s:
            self.last_timings['pose_verify_ms'] = elapsed * 1000.0
            self.pose_verification = {
                **(self.last_pose_error or {}), 'passed': False}
            self.get_logger().warning(
                'Gazebo camera pose did not match the requested pose before timeout')
            self._finish_attempt('pose_mismatch')
            self._set_state('CAMERA_POSE_MISMATCH')
        return True

    def _next_view(self):
        self.pose_attempts += 1
        self.attempt_active = True
        self.attempt_started_wall = time.perf_counter()
        self.trigger_calls = 0
        for key in self.last_timings:
            self.last_timings[key] = 0.0
        self.last_trigger_wall_time = None
        self.pose_verification = None
        self.last_pose_error = None
        self.last_observed_pose = None

        if self.rng.random() < self.positive_pose_fraction:
            sampled = self._sample_target_camera_pose()
        else:
            sampled = None

        if sampled is None:
            sampled = self._sample_random_camera_pose()

        position, yaw, kind = sampled
        self.pose_kind = kind
        self._set_state('TELEPORTING_RGB_RIG')
        self._teleport_camera(position, yaw)

    def _camera_optical_pose(self):
        optical_q = quat_normalize(
            quat_multiply(self.camera_color_q, self.color_to_optical_q)
        )
        return self.camera_position, optical_q

    def _project_shuttle(self, shuttle, camera_t, world_to_camera_r):
        info = self.camera_info
        fx = float(info.k[0])
        fy = float(info.k[4])
        cx = float(info.k[2])
        cy = float(info.k[5])

        center_delta = shuttle['t'] - camera_t
        center_cam = world_to_camera_r @ center_delta
        center_range = float(np.linalg.norm(center_cam))

        # Fast center/FOV rejection before touching the detailed visual mesh.
        # Keep a generous margin so partially visible shuttles are not culled.
        if center_cam[2] <= 0.02:
            return None
        u_center = fx * center_cam[0] / center_cam[2] + cx
        v_center = fy * center_cam[1] / center_cam[2] + cy
        margin_px = 180.0
        if (
            u_center < -margin_px
            or u_center > float(info.width) + margin_px
            or v_center < -margin_px
            or v_center > float(info.height) + margin_px
        ):
            return None

        points_cam = (
            world_to_camera_r
            @ (shuttle['world_vertices'] - camera_t).T
        ).T
        points_cam = points_cam[points_cam[:, 2] > 1e-4]

        if len(points_cam) < 3:
            return None

        u = fx * points_cam[:, 0] / points_cam[:, 2] + cx
        v = fy * points_cam[:, 1] / points_cam[:, 2] + cy

        u0 = float(np.min(u))
        u1 = float(np.max(u))
        v0 = float(np.min(v))
        v1 = float(np.max(v))

        if u1 < 0 or v1 < 0 or u0 >= info.width or v0 >= info.height:
            return None

        u0 = max(0.0, min(float(info.width - 1), u0))
        u1 = max(0.0, min(float(info.width - 1), u1))
        v0 = max(0.0, min(float(info.height - 1), v0))
        v1 = max(0.0, min(float(info.height - 1), v1))

        bw = u1 - u0
        bh = v1 - v0
        if bw < self.min_box_pixels or bh < self.min_box_pixels:
            return None

        return (
            (u0 + u1) * 0.5 / info.width,
            (v0 + v1) * 0.5 / info.height,
            bw / info.width,
            bh / info.height,
            center_range,
        )

    def _split_for_camera_pose(self):
        x = float(self.camera_position[0])
        y = float(self.camera_position[1])
        yaw = self.camera_yaw

        gx = int(round(x / self.position_group_m))
        gy = int(round(y / self.position_group_m))
        gyaw = int(round(yaw / self.yaw_group_rad))
        key = f'{gx}:{gy}:{gyaw}'

        bucket = int(
            hashlib.sha1(key.encode()).hexdigest()[:8],
            16,
        ) % 100

        if bucket < 70:
            split = 'train'
        elif bucket < 85:
            split = 'val'
        else:
            split = 'test'

        return split, key

    def _atomic_write(self, path, payload):
        path = Path(path)
        temporary = path.with_name(path.name + '.tmp')
        try:
            temporary.write_bytes(payload)
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)

    def _finish_attempt(self, outcome):
        if not self.attempt_active:
            return
        elapsed = ((time.perf_counter() - self.attempt_started_wall) * 1000.0
                   if self.attempt_started_wall is not None else 0.0)
        self.last_timings['attempt_ms'] = elapsed
        self.last_outcome = outcome
        self.capture_outcomes.setdefault(outcome, 0)
        self.capture_outcomes[outcome] += 1
        for key, values in self.timing_samples.items():
            value = float(self.last_timings.get(key, 0.0))
            if key == 'attempt_ms' or value > 0.0:
                values.append(value)

        requested = self.pending_camera_pose
        requested_xyz = requested[0] if requested else self.camera_position
        requested_yaw = requested[1] if requested else self.camera_yaw
        observed_xyz = (self.last_observed_pose or {}).get('position', ('', '', ''))
        pose_error_data = self.last_pose_error or {}
        row = [
            self.pose_attempts, outcome, self.pose_kind,
            *[f'{float(v):.8f}' for v in requested_xyz],
            f'{float(requested_yaw):.8f}',
            *[f'{float(v):.8f}' if v != '' else '' for v in observed_xyz],
            pose_error_data.get('position_m', ''),
            pose_error_data.get('orientation_rad', ''),
            self.trigger_calls, self.render_sync_attempts, self.image_seq,
            f'{self.latest_image_crc:08x}' if self.latest_image_crc is not None else '',
            self.last_timings.get('pose_service_ms', 0.0),
            self.last_timings.get('pose_verify_ms', 0.0),
            self.last_timings.get('trigger_ms', 0.0),
            self.last_timings.get('wait_rgb_ms', 0.0),
            self.last_timings.get('label_ms', 0.0),
            self.last_timings.get('write_ms', 0.0),
            self.last_timings.get('preview_ms', 0.0), elapsed,
        ]
        try:
            with self.attempts_path.open('a', newline='') as stream:
                csv.writer(stream).writerow(row)
        except OSError as exc:
            self.get_logger().error(
                f'Unable to append capture attempt telemetry: {exc}')

        self.attempt_active = False
        self.attempt_started_wall = None
        self.waiting_for_fresh_frame = False
        self.waiting_for_pose_command = False
        self.waiting_for_pose_verification = False
        self.pose_future = None
        self.pending_camera_pose = None
        self.pose_command_started_wall = None
        self.pose_service_wait_started_wall = None
        self.pose_verify_wall_start = None
        self.wait_rgb_wall_start = None
        self.last_trigger_wall_time = None
        self.trigger_retry_count = 0
        self.trigger_phase = 'idle'
        self.render_sync_gate.phase = 'idle'
        self.publish_status(force=True)

    def _save_current_frame(self):
        label_t0 = time.perf_counter()
        camera_t, camera_q = self._camera_optical_pose()
        world_to_camera_r = quat_to_rotmat(camera_q).T

        boxes = []
        focus_boxes = 0
        for shuttle in self.shuttles:
            projected = self._project_shuttle(
                shuttle,
                camera_t,
                world_to_camera_r,
            )
            if projected is None:
                continue

            boxes.append(projected)
            if self.min_focus_range <= projected[4] <= self.max_focus_range:
                focus_boxes += 1

        self.last_timings['label_ms'] = (
            time.perf_counter() - label_t0
        ) * 1000.0

        if self.pose_kind == 'target' and focus_boxes <= 0:
            self._finish_attempt('target_view_rejected')
            self._set_state('TARGET_VIEW_REJECTED')
            return

        if not boxes and self.rng.random() >= self.negative_keep_probability:
            self._finish_attempt('negative_view_skipped')
            self._set_state('NEGATIVE_VIEW_SKIPPED')
            return

        write_t0 = time.perf_counter()
        split, group_key = self._split_for_camera_pose()
        stem = f'{self.session_name}_gazebo_{self.frame_index:07d}'

        img_path = self.output_dir / 'images' / split / f'{stem}.jpg'
        label_path = self.output_dir / 'labels' / split / f'{stem}.txt'

        try:
            bgr = image_to_bgr(self.latest_image)
        except (RuntimeError, ValueError, cv2.error) as exc:
            self.get_logger().error(f'Unable to decode camera RGB frame: {exc}')
            self._finish_attempt('image_decode_failed')
            return

        encoded_ok, encoded = cv2.imencode(
            '.jpg', bgr,
            [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if not encoded_ok:
            self.get_logger().error(f'Failed to encode {img_path}')
            self._finish_attempt('image_write_failed')
            return

        label_text = ''.join(
            f'0 {xc:.8f} {yc:.8f} {w:.8f} {h:.8f}\n'
            for xc, yc, w, h, _ in boxes)

        try:
            self._atomic_write(img_path, encoded.tobytes())
        except OSError as exc:
            self.get_logger().error(f'Failed to commit image {img_path}: {exc}')
            self._finish_attempt('image_write_failed')
            return

        try:
            self._atomic_write(label_path, label_text.encode('utf-8'))
        except OSError as exc:
            img_path.unlink(missing_ok=True)
            label_path.unlink(missing_ok=True)
            self.get_logger().error(f'Failed to commit label {label_path}: {exc}')
            self._finish_attempt('label_write_failed')
            return

        try:
            with self.metadata_path.open('a', newline='') as f:
                csv.writer(f).writerow([
                    stem, self.session_name, split,
                    f'{self.camera_position[0]:.6f}',
                    f'{self.camera_position[1]:.6f}',
                    f'{self.camera_yaw:.6f}', len(boxes), focus_boxes,
                    group_key, self.image_seq,
                    f'{self.latest_image_crc:08x}' if self.latest_image_crc is not None else '',
                ])
        except OSError as exc:
            img_path.unlink(missing_ok=True)
            label_path.unlink(missing_ok=True)
            self.get_logger().error(f'Failed to append frame metadata: {exc}')
            self._finish_attempt('metadata_write_failed')
            return

        self.last_timings['write_ms'] = (
            time.perf_counter() - write_t0
        ) * 1000.0
        self.frame_index += 1
        self.saved_images += 1
        self.last_saved_split = split
        self.last_saved_boxes = len(boxes)
        self.last_saved_focus_boxes = focus_boxes
        should_refresh_preview = (
            self.saved_images % self.capture_preview_every_n == 0
            or self.saved_images >= self.target_images)
        if should_refresh_preview:
            preview_t0 = time.perf_counter()
            try:
                write_labeled_preview(bgr, boxes, self.output_dir, split, stem,
                                      self.saved_images)
            except (OSError, ValueError, cv2.error) as exc:
                # Never lose a committed training image/label pair because its
                # lower-resolution dashboard preview failed.
                self.get_logger().warning(f"Live label preview failed: {exc}")
            finally:
                self.last_timings['preview_ms'] = (
                    time.perf_counter() - preview_t0) * 1000.0
        else:
            self.last_timings['preview_ms'] = 0.0
        self.pre_teleport_crc = None
        self.candidate_render_crc = None
        self.render_sync_attempts = 0
        self._set_state('FRAME_SAVED')
        self._finish_attempt('saved')

        self.get_logger().info(
            'FRAME '
            f'{self.saved_images}/{self.target_images} '
            f'[{100.0*self.saved_images/max(1,self.target_images):.1f}%] '
            f'split={split} boxes={len(boxes)} focus={focus_boxes} | '
            f"set_pose={self.last_timings['teleport_ms']:.0f}ms "
            f"trigger={self.last_timings['trigger_ms']:.0f}ms "
            f"wait_rgb={self.last_timings['wait_rgb_ms']:.0f}ms "
            f"label={self.last_timings['label_ms']:.1f}ms "
            f"write={self.last_timings['write_ms']:.1f}ms"
        )

        if self.saved_images >= self.target_images:
            self.finished = True
            self._set_state('COMPLETE')
            self.get_logger().info(
                f'Fast dataset complete: {self.saved_images} images in {self.output_dir}'
            )
            self.finalize_partial_dataset(reason='complete')
            self.create_timer(0.10, lambda: rclpy.shutdown())

    def _set_state(self, state):
        if state == self.state:
            return
        self.state = state
        self.publish_status(force=True)

    def _trigger_for_render_sync(self, state):
        self.trigger_image_seq = self.image_seq
        if not self._trigger_camera():
            self._finish_attempt('trigger_failed')
            self._set_state('CAMERA_TRIGGER_FAILED')
            return False
        self._set_state(state)
        return True

    def _recover_missing_triggered_frame(self):
        if self.last_trigger_wall_time is None:
            return False

        elapsed = time.perf_counter() - self.last_trigger_wall_time
        if elapsed < self.trigger_retry_timeout_s:
            return False

        if self.trigger_retry_count < self.max_trigger_retries:
            self.trigger_retry_count += 1
            self.get_logger().warning(
                f'No RGB callback after {elapsed:.2f}s; '
                f'retrigger {self.trigger_retry_count}/{self.max_trigger_retries}'
            )
            state = (
                'WAITING_FOR_RENDER_CHANGE'
                if self.trigger_phase == 'wait_change'
                else 'WAITING_FOR_RENDER_STABLE'
            )
            self._trigger_for_render_sync(state)
            return True

        self.get_logger().warning(
            f'No RGB callback after {self.max_trigger_retries} retriggers; '
            'skipping this viewpoint.'
        )
        self.waiting_for_fresh_frame = False
        self.wait_rgb_wall_start = None
        self.last_trigger_wall_time = None
        self.trigger_retry_count = 0
        self.trigger_phase = 'idle'
        self._finish_attempt('rgb_timeout')
        self._set_state('RGB_TIMEOUT_SKIP_VIEW')
        return True

    def _handle_render_sync_frame(self):
        self.trigger_retry_count = 0
        decision = self.render_sync_gate.observe(self.latest_image_crc)
        self.render_sync_attempts = self.render_sync_gate.attempts
        self.trigger_phase = self.render_sync_gate.phase

        if decision == 'trigger_change':
            self._trigger_for_render_sync('WAITING_FOR_RENDER_CHANGE')
            return False
        if decision == 'trigger_stable':
            self.candidate_render_crc = self.render_sync_gate.candidate_crc
            self._trigger_for_render_sync('WAITING_FOR_RENDER_STABLE')
            return False
        if decision == 'accepted':
            self.last_trigger_wall_time = None
            self.trigger_phase = 'idle'
            if self.wait_rgb_wall_start is not None:
                self.last_timings['wait_rgb_ms'] = (
                    time.perf_counter() - self.wait_rgb_wall_start) * 1000.0
                self.wait_rgb_wall_start = None
            return True
        if decision == 'stale':
            self.get_logger().warning(
                'Camera pixels never changed after the verified set_pose; skipping view.')
            self._finish_attempt('stale_render')
            self._set_state('STALE_RENDER_SKIP_VIEW')
            return False
        if decision == 'unstable':
            self.get_logger().warning(
                'Rendered RGB never stabilized after set_pose; skipping view.')
            self._finish_attempt('unstable_render')
            self._set_state('UNSTABLE_RENDER_SKIP_VIEW')
            return False

        self.get_logger().warning(
            f'Unexpected render-sync phase {self.trigger_phase}; skipping view.')
        self._finish_attempt('unstable_render')
        self._set_state('UNEXPECTED_RENDER_SYNC_PHASE')
        return False

    def capture_step(self):
        if self.finished:
            return
        if self.stop_request.is_file():
            # Finish at the next timer step, without interrupting a write.
            self.finished = True
            self.finalize_partial_dataset(reason="early_stop")
            rclpy.try_shutdown()
            return

        if not self.camera_startup_ready:
            return

        if not self.scene_spawned:
            try:
                self._load_scene_shuttles()
            except Exception as exc:
                self._set_state('STATIC_SCENE_SPAWN_FAILED')
                self.get_logger().error(str(exc))
            return

        if not self.waiting_for_fresh_frame:
            self._next_view()
            return

        if self.waiting_for_pose_command:
            self._handle_pose_command()
            return
        if self.waiting_for_pose_verification:
            self._handle_pose_verification()
            return

        if self.image_seq <= self.trigger_image_seq:
            if self.trigger_phase == 'wait_change':
                self._set_state('WAITING_FOR_RENDER_CHANGE')
            else:
                self._set_state('WAITING_FOR_RENDER_STABLE')
            self._recover_missing_triggered_frame()
            return

        if not self._handle_render_sync_frame():
            return

        # The pixels changed from the pre-teleport image and then repeated
        # identically on a second trigger. Only now are they paired with labels.
        self._set_state('SAVING_FRAME')
        self._save_current_frame()

    def finalize_partial_dataset(self, reason='stopped'):
        if self.finalized:
            return

        if self.attempt_active:
            self._finish_attempt('capture_interrupted')
        self.finalized = True

        counts = {}
        total = 0
        for split in ('train', 'val', 'test'):
            image_dir = self.output_dir / 'images' / split
            label_dir = self.output_dir / 'labels' / split

            image_count = len(list(image_dir.glob('*.jpg'))) if image_dir.exists() else 0
            label_count = len(list(label_dir.glob('*.txt'))) if label_dir.exists() else 0

            counts[split] = {
                'images': image_count,
                'labels': label_count,
            }
            total += image_count

        usable = (
            counts['train']['images'] > 0
            and counts['val']['images'] > 0
            and all(c['images'] == c['labels'] for c in counts.values())
        )

        finished_wall = time.time()
        wall_duration_s = max(0.0, finished_wall - self.capture_started_wall)
        capture_attempts = sum(self.capture_outcomes.values())
        capture_yield_rate = (self.capture_outcomes.get('saved', 0) / capture_attempts if capture_attempts else 0.0)
        manifest = self.scene_manifest_data if isinstance(self.scene_manifest_data, dict) else {}
        summary = {
            'status': reason,
            'session': self.session_name,
            'saved_this_run': self.saved_images,
            'dataset_total_images': total,
            'target_images': self.target_images,
            'counts': counts,
            'training_ready': usable,
            'output_dir': str(self.output_dir),
            'capture_attempts': capture_attempts,
            'pose_attempts': self.pose_attempts,
            'capture_outcomes': dict(self.capture_outcomes),
            'capture_yield_rate': capture_yield_rate,
            'timing_summary_ms': summarize_timings(self.timing_samples),
            'last_timings_ms': dict(self.last_timings),
            'wall_duration_s': wall_duration_s,
            'images_per_wall_second': self.saved_images / wall_duration_s if wall_duration_s > 0 else 0.0,
            'started_wall': self.capture_started_wall,
            'finished_wall': finished_wall,
            'run_config': {
                'simulation_rtf_cap': self.simulation_rtf_cap,
                'capture_preview_every_n': self.capture_preview_every_n,
                'camera': manifest.get('camera'),
                'scene_yolo': manifest.get('scene_yolo'),
                'shuttle_layout_sha256': self.shuttle_layout_sha256,
            },
            'attempt_log': str(self.attempts_path),
        }

        summary["run_metadata"] = run_metadata("yolo", "dataset_capture", self.output_dir.name, outcome="completed" if reason == "complete" else "stopped")
        write_result(self.output_dir / "dataset_summary.json", summary)
        if self.status_json is not None:
            self.state = 'COMPLETE' if reason == 'complete' else 'STOPPED'
            self.publish_status(force=True)

        self.get_logger().info(
            'DATASET_FINALIZED '
            f"reason={reason} "
            f"saved_this_run={self.saved_images} "
            f"total={total} "
            f"train={counts['train']['images']} "
            f"val={counts['val']['images']} "
            f"test={counts['test']['images']} "
            f"training_ready={usable}"
        )

    def publish_status(self, force=False, log=True):
        if not force and self.state == self.last_reported_state:
            return

        self.last_reported_state = self.state
        progress = 100.0 * self.saved_images / max(1, self.target_images)

        attempts = sum(self.capture_outcomes.values())
        successes = self.capture_outcomes.get('saved', 0)
        yield_pct = 100.0 * successes / max(1, attempts)
        camera = self._camera_readiness()
        line = (
            f'{self.state} | '
            f'{self.saved_images}/{self.target_images} ({progress:.1f}%) | '
            f'attempt={self.pose_attempts} yield={yield_pct:.1f}% | '
            f'camera_rgb={"ready" if camera["rgb_received"] else "waiting"} '
            f'camera_info={"ready" if camera["camera_info_received"] else "waiting"} '
            f'trigger_subs={camera["trigger_bridge_subscribers"]} | '
            f'view={self.pose_kind} last={self.last_saved_split or "-"} '
            f'boxes={self.last_saved_boxes} focus={self.last_saved_focus_boxes}'
        )

        msg = String()
        msg.data = line
        self.status_pub.publish(msg)
        if self.status_json is not None:
            payload = {
                'updated_wall': time.time(),
                'state': self.state, 'saved_images': self.saved_images,
                'target_images': self.target_images,
                'pose_attempts': self.pose_attempts,
                'capture_attempts': attempts,
                'capture_yield_rate': successes / max(1, attempts),
                'capture_outcomes': dict(self.capture_outcomes),
                'timing_summary_ms': summarize_timings(self.timing_samples),
                'pose_verification': self.pose_verification,
                'last_pose_error': self.last_pose_error,
                'last_observed_pose': self.last_observed_pose,
                'last_outcome': self.last_outcome,
                'last_split': self.last_saved_split,
                'last_boxes': self.last_saved_boxes,
                'last_focus_boxes': self.last_saved_focus_boxes,
                'last_timings_ms': dict(self.last_timings),
                'camera_readiness': camera,
                'output_dir': str(self.output_dir),
            }
            self.status_json.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.status_json.with_suffix('.tmp')
            tmp.write_text(json.dumps(payload) + '\n')
            tmp.replace(self.status_json)

        # Console logging remains transition-based. Steady-clock startup
        # refreshes may update JSON without flooding the capture log.
        if log:
            self.get_logger().info(f'DATASET {line}')


def main(args=None):
    rclpy.init(args=args)
    node = FastYoloDatasetCapture()
    stop_reason = 'stopped'
    try:
        rclpy.spin(node)
        if node.finished:
            stop_reason = 'complete'
    except (KeyboardInterrupt, ExternalShutdownException):
        stop_reason = 'early_stop' if node.stop_request.is_file() else 'interrupted'
    finally:
        try:
            node.finalize_partial_dataset(reason=stop_reason)
        except Exception as exc:
            node.get_logger().error(f'Failed to finalize partial dataset: {exc}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
