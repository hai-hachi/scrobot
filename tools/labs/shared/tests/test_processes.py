import signal
import subprocess
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from tools.labs.shared.processes import (
    install_sigterm_handler, stop_process, stop_process_group,
)


ROOT = Path(__file__).resolve().parents[4]


class ProcessTests(unittest.TestCase):
    @patch("tools.labs.shared.processes.os.killpg")
    def test_stop_process_group_without_original_popen_handle(self, kill):
        kill.side_effect = [None, None, ProcessLookupError]
        self.assertTrue(stop_process_group(123, timeouts=(0, 0, 0)))
        self.assertEqual(
            kill.call_args_list,
            [unittest.mock.call(123, 0),
             unittest.mock.call(123, signal.SIGINT),
             unittest.mock.call(123, 0)],
        )

    @patch("tools.labs.shared.processes.os.killpg")
    def test_missing_or_fully_exited_process_group(self, kill):
        self.assertTrue(stop_process(None))
        proc = Mock(pid=123)
        proc.poll.return_value = 0
        kill.side_effect = ProcessLookupError
        self.assertTrue(stop_process(proc))
        kill.assert_called_once_with(123, 0)

    @patch("tools.labs.shared.processes.os.killpg")
    def test_graceful_shutdown_waits_for_the_entire_group(self, kill):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        kill.side_effect = [None, None, ProcessLookupError]
        self.assertTrue(stop_process(proc, timeouts=(0, 0, 0)))
        self.assertEqual(
            kill.call_args_list,
            [unittest.mock.call(123, 0),
             unittest.mock.call(123, signal.SIGINT),
             unittest.mock.call(123, 0)],
        )
        proc.wait.assert_called_once_with(timeout=0)

    @patch("tools.labs.shared.processes.os.killpg")
    def test_orphaned_group_is_stopped_even_after_its_leader_exits(self, kill):
        proc = Mock(pid=123)
        proc.poll.return_value = 0
        # The initial group probe succeeds even though poll() says the leader
        # exited; SIGINT is still sent to the surviving descendants.
        kill.side_effect = [None, None, ProcessLookupError]
        self.assertTrue(stop_process(proc, timeouts=(0, 0, 0)))
        self.assertEqual(
            kill.call_args_list,
            [unittest.mock.call(123, 0),
             unittest.mock.call(123, signal.SIGINT),
             unittest.mock.call(123, 0)],
        )

    @patch("tools.labs.shared.processes.os.killpg")
    def test_escalation(self, kill):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        sent = []

        def fake_killpg(pgid, sig):
            if sig:
                sent.append(sig)
            elif len(sent) >= 3:
                raise ProcessLookupError

        kill.side_effect = fake_killpg
        self.assertTrue(stop_process(proc, timeouts=(0, 0, 0)))
        self.assertEqual(
            sent, [signal.SIGINT, signal.SIGTERM, signal.SIGKILL])

    @patch("tools.labs.shared.processes.os.killpg")
    def test_exhausted_escalation_reports_remaining_group(self, kill):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        self.assertFalse(stop_process(proc, timeouts=(0, 0, 0)))
        self.assertEqual(
            [call.args[1] for call in kill.call_args_list
             if call.args[1] != 0],
            [signal.SIGINT, signal.SIGTERM, signal.SIGKILL],
        )

    @patch("tools.labs.shared.processes.signal.signal")
    def test_sigterm_uses_keyboardinterrupt_cleanup_path(self, register):
        install_sigterm_handler()
        register.assert_called_once()
        signum, handler = register.call_args.args
        self.assertEqual(signum, signal.SIGTERM)
        with self.assertRaisesRegex(KeyboardInterrupt, "SIGTERM"):
            handler(signal.SIGTERM, None)

    def test_all_runtime_server_entrypoints_install_sigterm_cleanup(self):
        entrypoints = (
            "tools/labs/camera_lab/server.py",
            "tools/labs/yolo_lab/server.py",
            "tools/labs/lighting_lab/server.py",
            "tools/labs/mobility_lab/server.py",
            "tools/labs/odometry_lab/web_server.py",
            "tools/labs/performance_lab/server.py",
            "tools/labs/mesh_lab/server.py",
            "tools/labs/mission_lab/server.py",
            "tools/labs/nav2_lab/planning/web_server.py",
            "tools/labs/lab_hub/server.py",
        )
        for relative in entrypoints:
            with self.subTest(entrypoint=relative):
                source = (ROOT / relative).read_text()
                self.assertIn("install_sigterm_handler()", source)


if __name__ == "__main__":
    unittest.main()
