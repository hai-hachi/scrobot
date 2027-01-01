"""Browser log cleanup must preserve raw runtime evidence."""
from __future__ import annotations

import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.labs.shared import lab_configs, log_text, sim_speed
from tools.labs.shared.lab_ui import log_tail

ROOT = Path(__file__).resolve().parents[3]


class LogIntegrityTests(unittest.TestCase):
    def test_log_sanitization_preserves_raw_file(self):
        raw = "start\x1b[31mred\x1b[0m\rend\x00\n"
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "stack.log"
            path.write_text(raw)
            self.assertEqual(log_tail(path), "startred\nend\n")
            self.assertEqual(log_text.clean(raw), "startred\nend\n")
            self.assertEqual(path.read_bytes(), raw.encode())


if __name__ == "__main__":
    unittest.main()
