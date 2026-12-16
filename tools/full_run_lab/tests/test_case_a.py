"""Offline regression tests (no ROS required)."""
import math
import unittest
from tools.full_run_lab.core import DEFAULT, scenarios, time_weighted_metrics, validate, wrap

class CaseATests(unittest.TestCase):
    def test_reproducible_safe_spawn(self):
        s=DEFAULT["settings"]
        self.assertEqual(scenarios(s),scenarios(s))
        self.assertEqual(len(scenarios(s)),10)
        for p in scenarios(s):
            self.assertLessEqual(abs(p["x"]),6.05)
            self.assertLessEqual(abs(p["y"]),2.4)
    def test_grid_and_fixed(self):
        s=DEFAULT["settings"]
        grid=scenarios({**s,"spawn_mode":"grid","count":20})
        self.assertEqual(len(set((p["x"],p["y"]) for p in grid)),20)
        fixed=scenarios({**s,"spawn_mode":"fixed","count":3})
        self.assertEqual(len(set((p["x"],p["y"]) for p in fixed)),1)
    def test_invalid_inputs(self):
        s=DEFAULT["settings"]
        for k,v in (("rtf",float("nan")),("seed",-1),("count",0),("stable_sec",-1)):
            with self.subTest(k=k),self.assertRaises(ValueError):
                validate({**s,k:v})
        with self.assertRaises(ValueError):
            validate({**s,"fixed_pose":{"x":12,"y":0,"yaw_deg":0}})
    def test_metrics_and_precommit(self):
        series=[{"localized":True,"t":i,"xy_error":1.0,"yaw_error_rad":.1} for i in range(3)]
        r=time_weighted_metrics(series)
        self.assertAlmostEqual(r["xy_ise_m2s"],2)
        self.assertAlmostEqual(r["xy_rmse_m"],1)
        self.assertIsNone(time_weighted_metrics([
            {"localized":False,"t":0,"xy_error":None,"yaw_error_rad":None}])["xy_rmse_m"])
    def test_wrap(self):
        self.assertAlmostEqual(abs(wrap(math.radians(359))), math.radians(1))
from html.parser import HTMLParser
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from tools.full_run_lab import server


class _Ids(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
    def handle_starttag(self, name, attributes):
        self.ids.update(v for k, v in attributes if k == "id")


class CaseAUiContractTests(unittest.TestCase):
    def test_nav2_assets_and_all_live_elements(self):
        root = Path(__file__).resolve().parents[3]
        html = (root / "tools/full_run_lab/web/index.html").read_text()
        script = (root / "tools/full_run_lab/web/app.js").read_text()
        css = (root / "tools/full_run_lab/web/style.css").read_text()
        ids = _Ids()
        ids.feed(html)
        required = {
            "run", "batch", "stop", "save", "reload", "gazebo", "notice",
            "state", "action-detail", "stack-dot", "stack-state", "phase",
            "progress", "time", "xy", "yaw", "tags", "rtf-metric",
            "court", "heatmap", "error-chart", "camera-preview", "camera-state",
            "live-state", "timeline", "telemetry", "provenance", "source-count",
            "batch-select", "runs", "trace-panel", "trajectory-plot",
            "run-error-plot", "successful", "failed", "success-rate", "mean-time",
            "inspected", "diag", "log-source", "refresh-logs", "log-lines",
            "logs-info", "analysis-batch-label", "trace-title",
        }
        self.assertFalse(required - ids.ids, sorted(required - ids.ids))
        self.assertIn('/nav2-base.css', html)
        self.assertIn('/plotly-basic.min.js', html)
        self.assertIn('window.Plotly.react', script)
        self.assertIn('/api/trace?', script)
        self.assertIn('/api/log?', script)
        self.assertIn('.full-run-lab .section-tabs', css)
        self.assertTrue((root / "tools/nav2_lab/planning/web/style.css").is_file())
        self.assertTrue((root / "tools/nav2_lab/tracking/web/plotly-basic-3.1.0.min.js").is_file())

    def test_saved_run_inspector_refuses_untrusted_paths(self):
        with TemporaryDirectory() as folder, patch.object(server, "RESULTS", Path(folder)):
            for query in (
                {"batch": ["../../etc"], "run": ["1"]},
                {"batch": ["20261216_120000_ab12cd"], "run": ["../1"]},
                {"batch": ["20261216_120000_ab12cd"], "run": ["0"]},
                {"batch": ["20261216_120000_ab12cd"], "run": ["201"]},
            ):
                with self.subTest(query=query), self.assertRaises(ValueError):
                    server.saved_run_directory(query)
            valid = Path(folder) / "20261216_120000_ab12cd"
            (valid / "run_001").mkdir(parents=True)
            (valid / "manifest.json").write_text("{}")
            self.assertEqual(server.saved_run_directory(
                {"batch": [valid.name], "run": ["1"]}), valid / "run_001")

if __name__ == "__main__":
    unittest.main()
