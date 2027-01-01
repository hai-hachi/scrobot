"""Offline tests for YOLO dataset capture synchronization and benchmarking."""
from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[4]
LAB = ROOT / "tools/labs/yolo_lab"
sys.path.insert(0, str(LAB / "scripts"))

from capture_support import RenderSyncGate, pose_error, summarize_timings
from benchmark_capture import compare_runs


class RenderSyncGateTests(unittest.TestCase):
    def test_requires_changed_frame_then_identical_confirmation(self):
        gate = RenderSyncGate(max_attempts=8)
        gate.begin(100)

        self.assertEqual(gate.observe(100), "trigger_change")
        self.assertEqual(gate.observe(101), "trigger_stable")
        self.assertEqual(gate.observe(101), "accepted")
        self.assertEqual(gate.phase, "idle")

    def test_stale_frames_exhaust_attempt_budget(self):
        gate = RenderSyncGate(max_attempts=2)
        gate.begin(100)

        self.assertEqual(gate.observe(100), "trigger_change")
        self.assertEqual(gate.observe(100), "stale")

    def test_continuously_changing_frames_exhaust_attempt_budget(self):
        gate = RenderSyncGate(max_attempts=3)
        gate.begin(100)

        self.assertEqual(gate.observe(101), "trigger_stable")
        self.assertEqual(gate.observe(102), "trigger_stable")
        self.assertEqual(gate.observe(103), "unstable")


class CameraPoseVerificationTests(unittest.TestCase):
    def test_equivalent_quaternion_signs_are_accepted(self):
        requested = (0.0, 0.0, 0.0, 1.0)
        observed = (0.0, 0.0, 0.0, -1.0)
        translation, angle = pose_error(
            (1.0, 2.0, 0.3), requested,
            (1.0, 2.0, 0.3), observed)
        self.assertAlmostEqual(translation, 0.0)
        self.assertAlmostEqual(angle, 0.0)

    def test_pose_error_detects_translation_and_rotation(self):
        translation, angle = pose_error(
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0),
            (0.02, 0.0, 0.0),
            (0.0, 0.0, 0.0, 1.0))
        self.assertAlmostEqual(translation, 0.02)
        self.assertAlmostEqual(angle, 0.0)

        _, angle = pose_error(
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0871557427, 0.9961946981))
        self.assertAlmostEqual(angle, 0.1745329, places=5)

    def test_pose_error_rejects_non_finite_and_zero_quaternion(self):
        with self.assertRaises(ValueError):
            pose_error((0, 0, 0), (0, 0, 0, 0),
                       (0, 0, 0), (0, 0, 0, 1))
        with self.assertRaises(ValueError):
            pose_error((0, 0, float("nan")), (0, 0, 0, 1),
                       (0, 0, 0), (0, 0, 0, 1))


class TimingSummaryTests(unittest.TestCase):
    def test_reports_count_mean_percentiles_and_max(self):
        result = summarize_timings({"render_ms": [1, 2, 3, 4, 100]})
        self.assertEqual(result["render_ms"]["count"], 5)
        self.assertEqual(result["render_ms"]["p50"], 3)
        self.assertEqual(result["render_ms"]["p95"], 100)
        self.assertEqual(result["render_ms"]["max"], 100)

    def test_empty_timing_stage_is_safe(self):
        result = summarize_timings({"render_ms": []})
        self.assertEqual(result["render_ms"]["count"], 0)
        self.assertEqual(result["render_ms"]["p95"], 0.0)


class CaptureBenchmarkTests(unittest.TestCase):
    def _write_run(self, root, rtf, rate, layout="same-layout"):
        root.mkdir(parents=True)
        summary = {
            "saved_this_run": 100,
            "capture_attempts": 105,
            "capture_yield_rate": 100 / 105,
            "wall_duration_s": 40.0 / rtf,
            "images_per_wall_second": rate,
            "capture_outcomes": {"saved": 100, "rgb_timeout": 5},
            "timing_summary_ms": {
                "wait_rgb_ms": {"mean": 10.0 / rtf, "p50": 9.0, "p95": 20.0}
            },
            "run_config": {
                "simulation_rtf_cap": rtf,
                "camera": {"color": "1280x720", "color_fps": 15},
                "scene_yolo": {"seed": 42, "shuttle_count": 12},
                "shuttle_layout_sha256": layout,
            },
        }
        (root / "dataset_summary.json").write_text(json.dumps(summary))
        return root

    def test_compare_requires_same_scene_and_reports_throughput(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            low = self._write_run(root / "rtf025", 0.25, 1.0)
            high = self._write_run(root / "rtf100", 1.0, 3.4)
            result = compare_runs(low, high)
            self.assertEqual(result["faster_rtf_cap"], 1.0)
            self.assertAlmostEqual(result["throughput_speedup"], 3.4)

    def test_compare_rejects_different_shuttle_layouts(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            low = self._write_run(root / "a", 0.25, 1.0, "layout-a")
            high = self._write_run(root / "b", 1.0, 3.4, "layout-b")
            with self.assertRaisesRegex(ValueError, "shuttle_layout_sha256"):
                compare_runs(low, high)


class IntegrationContractTests(unittest.TestCase):
    def test_capture_uses_persistent_ros_endpoints_and_pose_verification(self):
        source = (LAB / "scripts/dataset_capture.py").read_text()
        self.assertIn("create_publisher(Bool, self.camera_trigger_topic, 10)", source)
        self.assertIn("create_client(", source)
        self.assertIn("SetEntityPose", source)
        self.assertIn("call_async(request)", source)
        self.assertIn("camera_pose_cb", source)
        self.assertIn("_handle_pose_verification", source)
        self.assertIn("RenderSyncGate", source)
        self.assertNotIn("subprocess.run", source)
        self.assertNotIn("'gz', 'topic'", source)
        self.assertNotIn("'gz', 'service'", source)
        self.assertIn("capture_attempts.csv", source)
        self.assertIn("capture_preview_every_n", source)
        self.assertIn("self.saved_images % self.capture_preview_every_n == 0", source)
        self.assertIn("capture_yield_rate", source)
        self.assertIn("'last_pose_error': self.last_pose_error", source)
        self.assertIn("timing_summary_ms", source)
        dashboard = (LAB / "web/index.html").read_text()
        self.assertIn("Last camera pose error:", dashboard)
        self.assertIn("Attempt P95:", dashboard)

    def test_camera_startup_retries_on_steady_clock_and_reports_readiness(self):
        source = (LAB / "scripts/dataset_capture.py").read_text()
        self.assertIn("camera_startup_trigger_interval_s", source)
        self.assertIn("Clock(clock_type=ClockType.STEADY_TIME)", source)
        self.assertIn("self._camera_startup_step", source)
        self.assertIn("self.camera_startup_trigger_publishes += 1", source)
        self.assertIn("if rgb_ready and info_ready:", source)
        self.assertIn("self.publish_status(force=True)", source)
        self.assertIn("'camera_readiness': camera", source)
        self.assertNotIn("self.initial_trigger_sent", source)

    def test_bridge_and_world_publish_camera_pose_and_service(self):
        bridge = (LAB / "assets/yolo_dataset_bridge.yaml").read_text()
        rig = (LAB / "models/yolo_camera_rig/model.sdf").read_text()
        world_builder = (LAB / "dataset_world.py").read_text()
        self.assertIn('std_msgs/msg/Bool', bridge)
        self.assertIn('gz.msgs.Boolean', bridge)
        self.assertNotIn('service_name', bridge)
        self.assertIn('tf2_msgs/msg/TFMessage', bridge)
        self.assertIn('gz.msgs.Pose_V', bridge)
        workflow = (LAB / "workflow.py").read_text()
        self.assertIn('ros_gz_interfaces/srv/SetEntityPose', workflow)
        self.assertIn('/world/yolo_dataset/set_pose@ros_gz_interfaces/srv/SetEntityPose@gz.msgs.Pose@gz.msgs.Boolean', workflow)
        self.assertIn('gz-sim-pose-publisher-system', rig)
        self.assertIn('<update_frequency>30.0</update_frequency>', rig)
        self.assertIn('<publish_model_pose>true</publish_model_pose>', rig)
        self.assertIn('<topic>/yolo/camera/pose</topic>', rig)
        self.assertIn('"camera": camera', world_builder)

    def test_runtime_requires_and_logs_the_pose_service_bridge(self):
        runtime = (LAB / "backend/runtime.py").read_text()
        web = (LAB / "web/index.html").read_text()
        self.assertIn('pose_service_bridge_process = self.processes.get("pose_service_bridge")', runtime)
        self.assertIn('"pose_service_bridge": {', runtime)
        self.assertIn('"required": dataset_mode', runtime)
        self.assertIn('"pose_service_bridge", "meter"', runtime)
        self.assertIn('s.logs?.pose_service_bridge', web)

    def test_capture_dashboard_shows_pose_and_total_attempt_timing(self):
        web = (LAB / "web/index.html").read_text()
        self.assertIn('id="timingPoseVerify"', web)
        self.assertIn('id="timingAttempt"', web)
        self.assertIn('["pose_verify_ms","timingPoseVerify"]', web)
        self.assertIn('["attempt_ms","timingAttempt"]', web)

    def test_workflow_passes_the_effective_simulation_rtf_cap(self):
        source = (LAB / "workflow.py").read_text()
        self.assertIn('capture_rtf_cap = read_speed("yolo")', source)
        self.assertIn('"simulation_rtf_cap":float(capture_rtf_cap)', source)

    def test_each_attempt_has_persistent_failure_and_timing_telemetry(self):
        source = (LAB / "scripts/dataset_capture.py").read_text()
        for reason in (
            "stale_render", "unstable_render", "rgb_timeout",
            "pose_mismatch", "pose_service_timeout", "trigger_failed",
            "image_write_failed", "label_write_failed",
        ):
            self.assertIn(f"'{reason}'", source)
        self.assertIn("capture_attempts.csv", source)
        self.assertIn('"p95"', (LAB / "scripts/capture_support.py").read_text())


if __name__ == "__main__":
    unittest.main()
