"""Independent saved Odometry YAML and shared Mobility source contract."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/"tools/labs"))
sys.path.insert(0,str(ROOT/"tools/labs/odometry_lab"))
sys.path.insert(0,str(ROOT/"src/scrobot_simulation/launch"))
from shared.lab_configs import read, save, path_for
from core import DEFAULTS, validate, RATE_NAMES
from odometry_rate_config import DEFAULT_PIPELINE, validated_rates, validate_pipeline
from backend import runtime as odometry_runtime

class OdometryYamlTests(unittest.TestCase):
    def test_saved_odometry_yaml_contains_validated_100hz_rates(self):
        config=validate({**DEFAULTS,"imu_hz":80.0,"ekf_hz":90.0})
        with tempfile.TemporaryDirectory() as td:
            odom=Path(td)/"odometry.yaml"
            mobility=Path(td)/"mobility.yaml"
            save("odometry",config,odom,validator=validate)
            self.assertEqual(read("odometry",odom),config)
            rates={key:config[key] for key in RATE_NAMES}
            self.assertEqual(validated_rates(rates)["imu_hz"],80.0)
            # Only the owning lab may overwrite its YAML.
            save("mobility",{"note":"shared source"},mobility)
            self.assertEqual(read("mobility",mobility)["note"],"shared source")
            self.assertEqual(read("odometry",odom),config)
            self.assertEqual(path_for("odometry").name,"odometry_lab.yaml")

    def test_pipeline_batch_is_validated_and_kept_compact(self):
        pipeline=validate_pipeline(DEFAULT_PIPELINE)
        raw={
            "configs":[{
                "id":"baseline","name":"Baseline","selected":True,
                "state":{
                    "nodes":pipeline["nodes"],
                    "wheel_fields":pipeline["wheel_fields"],
                    "imu_feedthrough":pipeline["imu_feedthrough"],
                },
            }],
            "results":[{
                "config_id":"baseline","config_name":"Baseline",
                "ekf_position_rmse_m":0.012,"unknown":"discarded",
            }],
        }
        batch=odometry_runtime.validate_pipeline_batch(raw)
        self.assertTrue(batch["configs"][0]["selected"])
        self.assertEqual(batch["configs"][0]["state"],pipeline)
        self.assertNotIn("unknown",batch["results"][0])
        with self.assertRaisesRegex(ValueError,"unique"):
            odometry_runtime.validate_pipeline_batch({
                "configs":[raw["configs"][0],raw["configs"][0]]
            })

    def test_rates_only_publish_does_not_add_an_implicit_pipeline(self):
        with tempfile.TemporaryDirectory() as td:
            published=Path(td)/"odometry_calibration.yaml"
            backups=Path(td)/"backups"
            published.write_text(yaml.safe_dump({
                "schema_version":1,
                "rates":{key:DEFAULTS[key] for key in RATE_NAMES},
            }))
            settings=validate({**DEFAULTS,"imu_hz":80.0})
            with patch.object(odometry_runtime,"PUBLISHED",published), patch.object(odometry_runtime,"BACKUPS",backups):
                result=odometry_runtime.publish_settings(settings)
            saved=yaml.safe_load(published.read_text())
            self.assertTrue(result["changed"])
            self.assertNotIn("pipeline",saved)
            self.assertEqual(saved["rates"]["imu_hz"],80.0)
            self.assertEqual(len(list(backups.glob("*.yaml"))),1)

    def test_explicit_default_pipeline_is_published_even_when_rates_match(self):
        with tempfile.TemporaryDirectory() as td:
            published=Path(td)/"odometry_calibration.yaml"
            backups=Path(td)/"backups"
            published.write_text(yaml.safe_dump({
                "schema_version":1,
                "rates":{key:DEFAULTS[key] for key in RATE_NAMES},
            }))
            settings=validate(DEFAULTS)
            pipeline=validate_pipeline(DEFAULT_PIPELINE,publishable=True)
            with patch.object(odometry_runtime,"PUBLISHED",published), patch.object(odometry_runtime,"BACKUPS",backups):
                result=odometry_runtime.publish_settings(settings,pipeline=pipeline)
            saved=yaml.safe_load(published.read_text())
            self.assertTrue(result["changed"])
            self.assertEqual(saved["pipeline"],pipeline)
            self.assertEqual(len(list(backups.glob("*.yaml"))),1)

    def test_selected_pipeline_publish_writes_pipeline_with_backup(self):
        with tempfile.TemporaryDirectory() as td:
            published=Path(td)/"odometry_calibration.yaml"
            backups=Path(td)/"backups"
            published.write_text(yaml.safe_dump({
                "schema_version":1,
                "rates":{key:DEFAULTS[key] for key in RATE_NAMES},
            }))
            settings=validate({**DEFAULTS,"imu_hz":90.0})
            pipeline=validate_pipeline(DEFAULT_PIPELINE,publishable=True)
            with patch.object(odometry_runtime,"PUBLISHED",published), patch.object(odometry_runtime,"BACKUPS",backups):
                result=odometry_runtime.publish_settings(settings,pipeline=pipeline)
            saved=yaml.safe_load(published.read_text())
            self.assertTrue(result["changed"])
            self.assertEqual(saved["pipeline"],pipeline)
            self.assertEqual(len(list(backups.glob("*.yaml"))),1)

    def test_publish_uses_lab_yaml_not_interactive_json(self):
        code=(ROOT/"tools/labs/odometry_lab/backend/runtime.py").read_text() + (ROOT/"tools/labs/odometry_lab/server.py").read_text() + (ROOT/"tools/labs/odometry_lab/http_api.py").read_text()
        self.assertIn('read_lab_yaml("odometry")',code)
        self.assertIn('save_lab_yaml("odometry"',code)
        self.assertIn('"/api/config/save"',code)
        self.assertIn('read_lab_yaml("mobility")',code)
        ui=(ROOT/"tools/labs/odometry_lab/index.html").read_text()
        self.assertIn('Save Odometry Lab YAML',ui)
if __name__=="__main__":
    unittest.main()
