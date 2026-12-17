"""Offline Case A regression tests: no ROS/Gazebo required."""
import math
import unittest
from html.parser import HTMLParser
from http.server import ThreadingHTTPServer
from threading import Thread
from urllib.request import urlopen
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from tools.full_run_lab.core import DEFAULT, court_geometry, scenarios, single_scenario, time_weighted_metrics, validate, wrap
from tools.full_run_lab import server


class SettingsTests(unittest.TestCase):
    def test_checked_spawn_presets_in_order(self):
        s=DEFAULT["settings"]
        a=scenarios(s)
        self.assertEqual(len(a), 4)
        self.assertEqual([p["preset_id"] for p in a], ["a","b","c","d"])
        disabled={**s,"presets":[{**p,"enabled":p["id"] in ("a","c")} for p in s["presets"]]}
        self.assertEqual([p["preset_id"] for p in scenarios(disabled)], ["a","c"])
        self.assertEqual(single_scenario({**disabled,"selected_preset":"b"})["preset_id"], "b")
        self.assertEqual(scenarios({**s,"presets":[{**p,"enabled":False} for p in s["presets"]]}), [])

    def test_validation(self):
        s=DEFAULT["settings"]
        for key,value in (("rtf",float("nan")),("stable_sec",-1),("sample_count",0)):
            with self.subTest(key=key),self.assertRaises(ValueError):
                validate({**s,key:value})
        with self.assertRaises(ValueError):
            validate({**s,"selected_preset":"missing"})
        with self.assertRaises(ValueError):
            validate({**s,"presets":[{**s["presets"][0],"x":12}]})
        with self.assertRaises(ValueError):
            validate({**s,"presets":[s["presets"][0],s["presets"][0]]})
        with self.assertRaises(ValueError):
            validate({**s,"presets":[{**s["presets"][0],"enabled":1}]})
        self.assertNotIn("search_strategy",validate(s))
        self.assertNotIn("seed",validate(s))

    def test_court_and_apriltags_match_production_geometry(self):
        g=court_geometry()
        self.assertAlmostEqual(g["court_length_m"],13.40)
        self.assertAlmostEqual(g["court_width_m"],6.10)
        self.assertAlmostEqual(g["mat_length_m"],15.4)
        self.assertAlmostEqual(g["mat_width_m"],7.2)
        self.assertAlmostEqual(g["short_service_x_m"],1.98)
        self.assertAlmostEqual(g["long_service_x_m"],5.94)
        self.assertAlmostEqual(g["singles_half_width_m"],2.59)
        self.assertEqual([t["id"] for t in g["tag_plates"]],[0,1,2,3])
        for tag in g["tag_plates"]:
            self.assertAlmostEqual(tag["marker_edge_m"],0.15)
            self.assertAlmostEqual(tag["plate_edge_m"],0.20)
            self.assertAlmostEqual(tag["height_m"],0.20)
            self.assertAlmostEqual(math.hypot(tag["x2"]-tag["x1"],
                                              tag["y2"]-tag["y1"]),0.20)
        self.assertAlmostEqual(g["tag_plates"][0]["y"],3.05-.11/math.sqrt(2))

    def test_metrics_and_heading_wrap(self):
        rows=[{"localized":True,"t":i,"xy_error":1,"yaw_error_rad":.1} for i in range(3)]
        result=time_weighted_metrics(rows)
        self.assertAlmostEqual(result["xy_ise_m2s"],2)
        self.assertAlmostEqual(result["xy_rmse_m"],1)
        self.assertAlmostEqual(abs(wrap(math.radians(359))),math.radians(1))


class _Ids(HTMLParser):
    def __init__(self):
        super().__init__();self.ids=set()
    def handle_starttag(self,name,attributes):
        self.ids.update(v for k,v in attributes if k=="id")


class UiContractTests(unittest.TestCase):
    def test_nav2_contract_and_live_controls(self):
        root=Path(__file__).resolve().parents[3]
        html=(root/"tools/full_run_lab/web/index.html").read_text()
        js=(root/"tools/full_run_lab/web/app.js").read_text()
        css=(root/"tools/full_run_lab/web/style.css").read_text()
        ids=_Ids();ids.feed(html)
        required={
            "run","batch","stop","save","reload","gazebo","notice",
            "state","action-detail","phase","progress","time","xy","yaw","tags","rtf-metric",
            "court","spawn-court","heatmap","error-chart","camera-preview","camera-state",
            "live-state","timeline","telemetry","provenance","source-count","yaml-preview",
            "yaml-source-title","refresh-yaml","preset-list","preset-count","preset-name",
            "fixed_x","fixed_y","fixed_yaw_deg","add-preset","delete-preset",
            "batch-select","runs","trace-panel","trajectory-plot","run-error-plot",
            "successful","failed","success-rate","mean-time","inspected",
            "diag","log-source","refresh-logs","log-lines","logs-info","analysis-batch-label",
            "trace-title","rtf","rtf-value","diagnostics"
        }
        self.assertFalse(required-ids.ids, sorted(required-ids.ids))
        self.assertIn('/nav2-base.css',html)
        self.assertIn('/plotly-basic.min.js',html)
        self.assertIn('window.Plotly.react',js)
        self.assertIn('/api/trace?',js)
        self.assertIn('/api/log?',js)
        self.assertIn('/api/preview?',js)
        self.assertNotIn('id="seed"',html)
        self.assertNotIn('id="search_strategy"',html)
        self.assertNotIn('id="count"',html)
        self.assertIn('color:#fff',css)
        self.assertIn('left:0;right:0;bottom:0;width:100%',css)
        self.assertTrue((root/"tools/nav2_lab/planning/web/style.css").is_file())
        self.assertTrue((root/"tools/nav2_lab/tracking/web/plotly-basic-3.1.0.min.js").is_file())

    def test_clickable_config_and_six_column_layout(self):
        root=Path(__file__).resolve().parents[3]
        html=(root/"tools/full_run_lab/web/index.html").read_text()
        script=(root/"tools/full_run_lab/web/app.js").read_text()
        css=(root/"tools/full_run_lab/web/style.css").read_text()
        self.assertIn('<textarea id="yaml-preview" readonly',html)
        self.assertIn('source source-select',script)
        self.assertIn('addEventListener("click",event=>',script)
        self.assertIn('previewYaml(source.dataset.source)',script)
        self.assertIn('loadGeometry();',script)
        self.assertNotIn('Court coordinates · X',script)
        self.assertIn('const MAP={cx:390,cy:205,scale:44}',script)
        self.assertIn('grid-template-columns:minmax(0,1fr) minmax(0,5fr)',css)
        self.assertIn('grid-template-columns:minmax(0,3fr) minmax(0,1fr) minmax(0,1fr)',css)
        self.assertIn('class="panel localization-panel"',html)
        self.assertIn('class="spawn-saved-controls"',html)

    def test_http_geometry_and_yaml_preview_endpoints(self):
        httpd=ThreadingHTTPServer(("127.0.0.1",0),server.Handler)
        thread=Thread(target=httpd.serve_forever,daemon=True)
        thread.start()
        base=f"http://127.0.0.1:{httpd.server_port}"
        try:
            with urlopen(base+"/api/geometry") as response:
                payload=json.load(response)
            self.assertEqual(len(payload["tag_plates"]),4)
            with urlopen(base+"/api/preview?source=lab") as response:
                text=json.load(response)["text"]
            self.assertIn("presets:",text)
            with urlopen(base+"/api/preview?source=src%2Fscrobot_localization%2Fconfig%2Fcourt_landmarks.yaml") as response:
                text=json.load(response)["text"]
            self.assertIn("tag_edge_size: 0.150",text)
        finally:
            httpd.shutdown()
            httpd.server_close()
            thread.join(timeout=3)

    def test_safe_saved_run_inspector_paths(self):
        with TemporaryDirectory() as folder,patch.object(server,"RESULTS",Path(folder)):
            for query in (
                {"batch":["../../etc"],"run":["1"]},
                {"batch":["20261216_120000_ab12cd"],"run":["../1"]},
                {"batch":["20261216_120000_ab12cd"],"run":["0"]},
                {"batch":["20261216_120000_ab12cd"],"run":["201"]},
            ):
                with self.subTest(query=query),self.assertRaises(ValueError):
                    server.saved_run_directory(query)
            folder_path=Path(folder)/"20261216_120000_ab12cd"
            (folder_path/"run_001").mkdir(parents=True)
            (folder_path/"manifest.json").write_text("{}")
            self.assertEqual(server.saved_run_directory({"batch":[folder_path.name],"run":["1"]}),
                             folder_path/"run_001")


if __name__=="__main__":
    unittest.main()
