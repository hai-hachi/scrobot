import unittest
from pathlib import Path

SOURCE = (Path(__file__).resolve().parents[1] / "lab_components.js").read_text()


class DiagnosticsContractTests(unittest.TestCase):
    def test_multiple_independent_log_groups(self):
        self.assertIn("forEach(installLogInspector)", SOURCE)
        self.assertIn("parentElement?.closest(logSelector)", SOURCE)
        self.assertIn("q('.sc-log-controls',panel)", SOURCE)

    def test_empty_initial_log_is_rendered(self):
        self.assertIn("previous=null", SOURCE)
        self.assertIn("No log output yet.", SOURCE)

    def test_telemetry_preserves_native_polling(self):
        self.assertIn("function telemetry()", SOURCE)
        self.assertIn("group.dataset.scComponent = 'telemetry'", SOURCE)
        self.assertNotIn("fetch(", SOURCE)
