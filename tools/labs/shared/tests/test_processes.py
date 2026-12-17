import signal
import subprocess
import unittest
from unittest.mock import Mock, patch

from tools.labs.shared.processes import stop_process


class ProcessTests(unittest.TestCase):
    @patch("tools.labs.shared.processes.os.killpg")
    def test_missing_or_exited(self, kill):
        self.assertTrue(stop_process(None))
        proc = Mock()
        proc.poll.return_value = 0
        self.assertTrue(stop_process(proc))
        kill.assert_not_called()

    @patch("tools.labs.shared.processes.os.killpg")
    def test_graceful(self, kill):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        self.assertTrue(stop_process(proc))
        kill.assert_called_once_with(123, signal.SIGINT)
        proc.wait.assert_called_once_with(timeout=15)

    @patch("tools.labs.shared.processes.os.killpg")
    def test_escalation(self, kill):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        proc.wait.side_effect = [subprocess.TimeoutExpired("test", 15),
                                 subprocess.TimeoutExpired("test", 5), 0]
        self.assertTrue(stop_process(proc))
        self.assertEqual([c.args[1] for c in kill.call_args_list],
                         [signal.SIGINT, signal.SIGTERM, signal.SIGKILL])
        self.assertEqual([c.kwargs["timeout"] for c in proc.wait.call_args_list],
                         [15, 5, 5])

    @patch("tools.labs.shared.processes.os.killpg")
    def test_exhausted(self, kill):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        proc.wait.side_effect = subprocess.TimeoutExpired("test", 1)
        self.assertFalse(stop_process(proc, timeouts=(1, 1, 1)))


if __name__ == "__main__":
    unittest.main()
