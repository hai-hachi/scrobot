"""Mesh benchmark recording must not depend on dashboard status polling."""
from __future__ import annotations
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from tools.labs.mesh_lab.server import Runtime


class MeshRecorderTests(unittest.TestCase):
    def test_benchmark_finishes_without_any_status_request(self):
        with tempfile.TemporaryDirectory() as folder:
            with patch('tools.labs.mesh_lab.server.RESULT_DIR', Path(folder)):
                runtime = Runtime(Path(folder), launch=False, subscribe_stats=False)
                runtime.proc = SimpleNamespace(poll=lambda: None)
                runtime.settings['benchmark_seconds'] = .8
                runtime.sample = lambda: {'rtf': .25, 'cpu_percent': 40.0,
                                          'rss_mib': 100.0, 'gpu': None,
                                          'at': time.monotonic()}
                runtime.begin_benchmark()
                deadline = time.monotonic() + 4
                while runtime.result is None and time.monotonic() < deadline:
                    time.sleep(.05)
                self.assertIsNotNone(runtime.result)
                self.assertGreaterEqual(runtime.result['sample_count'], 2)
                self.assertAlmostEqual(runtime.result['averages']['rtf'], .25)
                self.assertTrue(Path(runtime.result['file']).is_file())
                self.assertIsNone(runtime.benchmark)

    def test_stop_cancels_inflight_recorder_without_writing_result(self):
        with tempfile.TemporaryDirectory() as folder:
            with patch('tools.labs.mesh_lab.server.RESULT_DIR', Path(folder)):
                runtime = Runtime(Path(folder), launch=False, subscribe_stats=False)
                runtime.proc = SimpleNamespace(poll=lambda: None, pid=0)
                runtime.settings['benchmark_seconds'] = 10
                runtime.sample = lambda: {'rtf': .25, 'cpu_percent': 0,
                                          'rss_mib': 100, 'gpu': None, 'at': 0}
                runtime.begin_benchmark()
                with runtime.lock:
                    runtime.benchmark = None
                time.sleep(.3)
                self.assertIsNone(runtime.result)
                self.assertFalse(list(Path(folder).glob('mesh_benchmark_*.json')))

if __name__ == '__main__':
    unittest.main()
