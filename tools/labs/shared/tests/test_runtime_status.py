import time
import unittest
from types import SimpleNamespace

from tools.labs.shared.runtime_status import runtime_status


class RuntimeStatusTests(unittest.TestCase):
    def test_stopped_without_managed_process(self):
        status = runtime_status(None)
        self.assertEqual(status["state"], "stopped")
        self.assertIsNone(status["process"]["pid"])
        self.assertTrue(status["process"]["managed"])

    def test_process_exit_codes_are_normalized(self):
        failed = runtime_status(SimpleNamespace(pid=10, poll=lambda: 2))
        self.assertEqual(failed["state"], "failed")
        self.assertEqual(failed["process"]["exit_code"], 2)

        stopped = runtime_status(SimpleNamespace(pid=11, poll=lambda: 0))
        self.assertEqual(stopped["state"], "stopped")

    def test_live_process_without_domain_checks_is_ready(self):
        status = runtime_status(
            SimpleNamespace(pid=12, poll=lambda: None),
            started_at=time.time(),
        )
        self.assertEqual(status["state"], "ready")
        self.assertTrue(status["process"]["alive"])

    def test_required_check_transitions_from_starting_to_degraded(self):
        process = SimpleNamespace(pid=13, poll=lambda: None)
        starting = runtime_status(
            process,
            started_monotonic=100.0,
            checks={"world_stats": {"ready": False, "message": "Waiting for world stats"}},
            startup_timeout_s=45,
            now_monotonic=120.0,
        )
        self.assertEqual(starting["state"], "starting")
        self.assertEqual(starting["readiness"]["message"], "Waiting for world stats")

        degraded = runtime_status(
            process,
            started_monotonic=100.0,
            checks={"world_stats": {"ready": False, "message": "Waiting for world stats"}},
            startup_timeout_s=45,
            now_monotonic=150.0,
        )
        self.assertEqual(degraded["state"], "degraded")
        self.assertEqual(degraded["readiness"]["state"], "degraded")

    def test_optional_checks_do_not_block_readiness(self):
        status = runtime_status(
            SimpleNamespace(pid=14, poll=lambda: None),
            checks={
                "ros_process": True,
                "camera_preview": {
                    "ready": False, "required": False,
                    "message": "Camera preview not available",
                },
            },
        )
        self.assertEqual(status["state"], "ready")
        self.assertEqual(status["readiness"]["checks"]["camera_preview"]["state"], "waiting")
        self.assertFalse(status["readiness"]["checks"]["camera_preview"]["required"])

    def test_external_runtime_can_be_ready_without_owned_process(self):
        status = runtime_status(
            None,
            started_at=time.time(),
            managed=False,
            checks={"world_stats": True},
        )
        self.assertEqual(status["state"], "ready")
        self.assertIsNone(status["process"]["alive"])
        self.assertFalse(status["process"]["managed"])

    def test_unmanaged_runtime_without_probes_is_not_assumed_ready(self):
        status = runtime_status(
            None, started_monotonic=time.monotonic(), managed=False,
        )
        self.assertEqual(status["state"], "starting")
        self.assertIsNone(status["process"]["alive"])

    def test_error_and_log_reference_are_additive(self):
        status = runtime_status(
            SimpleNamespace(pid=15, poll=lambda: None),
            error="Last non-fatal warning",
            log_ref="logs/lab.log",
        )
        self.assertEqual(status["state"], "ready")
        self.assertEqual(status["error"], "Last non-fatal warning")
        self.assertEqual(status["log_ref"], "logs/lab.log")

    def test_invalid_readiness_values_are_rejected(self):
        with self.assertRaises(TypeError):
            runtime_status(checks={"bad": "yes"})
        with self.assertRaises(ValueError):
            runtime_status(startup_timeout_s=-1)


if __name__ == "__main__":
    unittest.main()
