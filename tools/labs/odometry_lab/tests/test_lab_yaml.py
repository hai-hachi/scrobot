"""Independent saved Odometry YAML and shared Mobility source contract."""
from pathlib import Path
import json
import sys
import tempfile
import threading
from types import SimpleNamespace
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
from server import validate_ros_domain_id

class OdometryYamlTests(unittest.TestCase):
    def test_batch_readiness_requires_fresh_ekf_and_ground_truth_streams(self):
        ready={
            "ready":True,
            "controller_active":True,
            "clock_ready":True,
            "streams":{
                "ekf":{"count":5,"last_age_wall_s":0.02},
                "ground_truth":{"count":100,"last_age_wall_s":0.01},
            },
        }
        self.assertTrue(odometry_runtime.experiment_streams_ready(ready))
        self.assertFalse(odometry_runtime.experiment_streams_ready({
            **ready,"clock_ready":False,
        }))
        self.assertFalse(odometry_runtime.experiment_streams_ready({
            **ready,"controller_active":False,
        }))
        late_ekf={
            **ready,
            "streams":{
                **ready["streams"],
                "ekf":{"count":2,"last_age_wall_s":0.01},
            },
        }
        self.assertFalse(odometry_runtime.experiment_streams_ready(late_ekf))
        stale_truth={
            **ready,
            "streams":{
                **ready["streams"],
                "ground_truth":{"count":100,"last_age_wall_s":2.0},
            },
        }
        self.assertFalse(odometry_runtime.experiment_streams_ready(stale_truth))
        self.assertFalse(odometry_runtime.experiment_streams_ready({**ready,"ready":False}))
    def test_sequential_batch_restart_acknowledges_new_clock_and_discards_old_samples(self):
        ros=(ROOT/"tools/labs/odometry_lab/ros_adapter.py").read_text()
        runtime=(ROOT/"tools/labs/odometry_lab/backend/runtime.py").read_text()
        self.assertIn("self.clock_guard.expect_restart(self.now())",ros)
        self.assertIn('clock_event=self.clock_guard.observe(now)',ros)
        self.assertIn('clock_event=="expected_reset"',ros)
        self.assertIn("self.reset_epoch_streams()",ros)
        self.assertIn("note_simulation_process_started()",runtime)
        self.assertIn('status.get("clock_ready",False)',runtime)

    def test_driver_never_publishes_to_inactive_diff_drive_controller(self):
        ros=(ROOT/"tools/labs/odometry_lab/ros_adapter.py").read_text()
        waiting=ros.split('if clock_event=="waiting":',1)[1].split(
            'if clock_event=="expected_reset":',1
        )[0]
        self.assertNotIn("self.send(",waiting)
        self.assertIn("from controller_manager_msgs.srv import ListControllers",ros)
        self.assertIn('"/controller_manager/list_controllers"',ros)
        self.assertIn('active.state.lower()=="active"',ros)
        self.assertIn("if not self._refresh_controller_state():",ros)
        self.assertIn("self.pub.publish(out)",ros)
        self.assertIn(
            "diff_drive_controller became inactive during the experiment",ros
        )
        self.assertIn('"controller_active":self.controller_active',ros)
        package_xml=(ROOT/"src/scrobot_simulation/package.xml").read_text()
        self.assertIn("<exec_depend>controller_manager</exec_depend>",package_xml)
        self.assertIn("<exec_depend>controller_manager_msgs</exec_depend>",package_xml)
        self.assertIn(
            'if not self.controller_active:',ros
        )
        self.assertIn(
            '"ready":joints_ready and self.controller_active',ros
        )

    def test_first_order_motor_output_is_silent_until_controller_is_active(self):
        motor=(ROOT/"src/scrobot_simulation/scripts/sim_motor_response.py").read_text()
        launch=(ROOT/"src/scrobot_simulation/launch/odometry_lab.launch.py").read_text()
        self.assertIn("def diff_drive_controller_is_active(controllers):",motor)
        self.assertIn('self.declare_parameter("gate_controller_active", False)',motor)
        self.assertIn('"/controller_manager/list_controllers"',motor)
        self.assertIn("if not self._refresh_controller_state():",motor)
        inactive=motor.split("if not self._refresh_controller_state():",1)[1].split(
            "if (self.last_command_ns is None",1
        )[0]
        self.assertNotIn("self.pub.publish(out)",inactive)
        self.assertIn('"gate_controller_active": True',launch)

    def test_ros_domain_validation_protects_hardware_and_mobility_domains(self):
        self.assertEqual(validate_ros_domain_id(78),78)
        self.assertEqual(validate_ros_domain_id(232),232)
        self.assertEqual(validate_ros_domain_id(77,attach=True),77)
        for domain in (0,233):
            with self.subTest(domain=domain):
                with self.assertRaises(ValueError):
                    validate_ros_domain_id(domain)
        with self.assertRaisesRegex(ValueError,"Mobility Lab"):
            validate_ros_domain_id(77)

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
                "comparison_model":"ideal-reference-v1","profile":"straight",
                "motion_settings":{"profile":"straight","linear_m_s":0.25,"angular_rad_s":0.8,"pre_s":2.0},
                "ekf_position_rmse_m":0.012,"alignment_time_s":0.03,
                "physical_position_rmse_m":0.025,"physical_yaw_rmse_deg":1.5,
                "unknown":"discarded",
                "trajectory":{
                    "reference":[[0,0],[0.5,0],[1,0]],
                    "ground_truth":[[0,0],[0.5,0],[1,0]],
                    "filtered":[[0,0],[0.5,0.1],[1,0.2],["bad",0]],
                },
                "error_series":{
                    "position":[{"t":i*0.01,"error":i*0.001} for i in range(241)],
                    "yaw":[{"t":0.0,"error":0.0},{"t":0.1,"error":-2.0},{"t":0.2,"error":1.0}],
                    "unsupported":[{"t":0.0,"error":99.0},{"t":0.1,"error":99.0}],
                },
                "physical_error_series":{
                    "position":[{"t":i*0.01,"error":i*0.002} for i in range(241)],
                    "yaw":[{"t":0.0,"error":0.0},{"t":0.1,"error":1.5}],
                },
            }],
        }
        batch=odometry_runtime.validate_pipeline_batch(raw)
        self.assertTrue(batch["configs"][0]["selected"])
        self.assertEqual(batch["configs"][0]["state"],pipeline)
        self.assertEqual(batch["configs"][0]["state"]["wheel_source"],"encoder_ticks")
        self.assertNotIn("unknown",batch["results"][0])
        self.assertEqual(batch["results"][0]["position_rmse_m"],0.012)
        self.assertEqual(batch["results"][0]["profile"],"straight")
        self.assertEqual(batch["results"][0]["comparison_model"],"ideal-reference-v1")
        self.assertEqual(batch["results"][0]["alignment_time_s"],0.03)
        self.assertEqual(batch["results"][0]["physical_position_rmse_m"],0.025)
        self.assertEqual(batch["results"][0]["physical_yaw_rmse_deg"],1.5)
        self.assertEqual(batch["results"][0]["motion_settings"],{
            "profile":"straight","linear_m_s":0.25,"angular_rad_s":0.8,"pre_s":2.0,
        })
        self.assertEqual(batch["results"][0]["trajectory"]["reference"],[[0.0,0.0],[0.5,0.0],[1.0,0.0]])
        self.assertEqual(batch["results"][0]["trajectory"]["ground_truth"],[[0.0,0.0],[0.5,0.0],[1.0,0.0]])
        self.assertEqual(batch["results"][0]["trajectory"]["filtered"],[[0.0,0.0],[0.5,0.1],[1.0,0.2]])
        error_series=batch["results"][0]["error_series"]
        self.assertEqual(set(error_series),{"position","yaw"})
        self.assertEqual(len(error_series["position"]),120)
        self.assertEqual(error_series["position"][0],{"t":0.0,"error":0.0})
        self.assertEqual(error_series["position"][-1],{"t":2.4,"error":0.24})
        self.assertEqual(error_series["yaw"],[
            {"t":0.0,"error":0.0},{"t":0.1,"error":-2.0},{"t":0.2,"error":1.0},
        ])
        physical_series=batch["results"][0]["physical_error_series"]
        self.assertEqual(set(physical_series),{"position","yaw"})
        self.assertEqual(len(physical_series["position"]),120)
        self.assertEqual(physical_series["position"][-1],{"t":2.4,"error":0.48})
        compact=odometry_runtime._compact_relative_path([
            {"t":i*.01,"x":i*.01,"y":0.0,"yaw":0.0} for i in range(101)
        ])
        self.assertLessEqual(len(compact),240)
        self.assertEqual(compact[0],[0.0,0.0])
        self.assertEqual(compact[-1],[1.0,0.0])
        with self.assertRaisesRegex(ValueError,"unique"):
            odometry_runtime.validate_pipeline_batch({
                "configs":[raw["configs"][0],raw["configs"][0]]
            })
        invalid_id={**raw["configs"][0],"id":17}
        with self.assertRaisesRegex(ValueError,"IDs must be strings"):
            odometry_runtime.validate_pipeline_batch({"configs":[invalid_id]})

    def test_targeted_remove_handles_batch_larger_than_old_http_limit(self):
        pipeline=validate_pipeline(DEFAULT_PIPELINE)
        error_rows=[{"t":i*0.01,"error":i*0.0001} for i in range(120)]
        results=[]
        for index in range(10):
            config_id="remove-me" if index<5 else "keep-me"
            results.append({
                "config_id":config_id,"config_name":config_id,
                "profile":"straight",
                "motion_settings":{"profile":"straight","linear_m_s":0.5,
                                   "angular_rad_s":0.65,"pre_s":0.6},
                "position_rmse_m":0.01,
                "trajectory":{
                    "ground_truth":[[i*0.01,0.0] for i in range(32)],
                    "filtered":[[i*0.01,0.01] for i in range(32)],
                },
                "error_series":{
                    key:error_rows for key in
                    ("position","yaw","linear_velocity","angular_velocity")
                },
            })
        initial=odometry_runtime.validate_pipeline_batch({
            "configs":[
                {"id":"remove-me","name":"Remove me","selected":False,"state":pipeline},
                {"id":"keep-me","name":"Keep me","selected":True,"state":pipeline},
            ],
            "results":results,
        })
        self.assertGreater(len(json.dumps(initial)),100_000)
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.batch_thread=None
        lab.bridge=None
        lab.batch_revision=1
        lab.settings=validate(DEFAULTS)
        lab.current_pipeline=pipeline
        lab.pipeline_batch=initial
        lab.batch_status={"state":"complete","results":list(results)}
        captured={}
        with tempfile.TemporaryDirectory() as td:
            def capture_save(name,payload,validator):
                captured["name"]=name
                captured["document"]=validator(payload)
                return Path(td)/"odometry_lab.yaml"
            with patch.object(odometry_runtime,"save_lab_yaml",side_effect=capture_save):
                result=lab.remove_pipeline_configuration("remove-me")
        self.assertEqual(captured["name"],"odometry")
        self.assertEqual(result["removed_id"],"remove-me")
        self.assertEqual(result["config_count"],1)
        self.assertEqual(result["result_count"],5)
        self.assertEqual([item["id"] for item in captured["document"]["pipeline_batch"]["configs"]],["keep-me"])
        self.assertEqual(len(captured["document"]["pipeline_batch"]["results"]),5)
        self.assertTrue(all(item["config_id"]=="keep-me" for item in captured["document"]["pipeline_batch"]["results"]))
        self.assertNotIn("pipeline_batch",result)
        self.assertEqual(len(lab.batch_status["results"]),5)

    def test_batch_mutation_rolls_back_memory_when_yaml_save_fails(self):
        pipeline=validate_pipeline(DEFAULT_PIPELINE)
        initial=odometry_runtime.validate_pipeline_batch({
            "configs":[
                {"id":"one","name":"One","selected":False,"state":pipeline},
                {"id":"two","name":"Two","selected":False,"state":pipeline},
            ],
            "results":[],
        })
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.batch_thread=None
        lab.bridge=None
        lab.settings=validate(DEFAULTS)
        lab.current_pipeline=pipeline
        lab.pipeline_batch=initial
        lab.batch_status={"state":"idle","results":[]}
        with patch.object(odometry_runtime,"save_lab_yaml",side_effect=OSError("disk full")):
            with self.assertRaisesRegex(OSError,"disk full"):
                lab.remove_pipeline_configuration("one")
        self.assertEqual(lab.pipeline_batch,initial)

    def test_settings_memory_is_not_committed_when_persistence_fails(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.batch_thread=None
        lab.bridge=None
        lab.settings=validate(DEFAULTS)
        before=dict(lab.settings)
        with patch.object(odometry_runtime,"persist",side_effect=OSError("disk full")):
            with self.assertRaisesRegex(OSError,"disk full"):
                lab.change_settings({"imu_hz":80})
        self.assertEqual(lab.settings,before)

    def test_pipeline_mutations_add_select_and_remove_results_transactionally(self):
        pipeline=validate_pipeline(DEFAULT_PIPELINE)
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.batch_thread=None
        lab.bridge=None
        lab.batch_revision=1
        lab.settings=validate(DEFAULTS)
        lab.current_pipeline=pipeline
        lab.pipeline_batch=odometry_runtime.validate_pipeline_batch()
        lab.batch_status={"state":"idle","results":[]}
        with patch.object(
            odometry_runtime,"save_lab_yaml",
            side_effect=lambda name,payload,validator: Path("/tmp/odometry-lab-test.yaml"),
        ):
            added=lab.add_pipeline_configuration({
                "id":" first ","name":" First ","selected":False,"state":pipeline,
            })
            self.assertEqual(added["config"]["id"],"first")
            self.assertEqual(added["config"]["name"],"First")
            selected=lab.select_pipeline_configuration("first",True)
            self.assertEqual(selected["config_id"],"first")
            self.assertTrue(selected["selected"])
            removed=lab.remove_pipeline_configuration("first")
        self.assertEqual(removed["config_count"],0)
        self.assertEqual(removed["removed_id"],"first")
        self.assertNotIn("pipeline_batch",removed)
        with patch.object(
            odometry_runtime,"save_lab_yaml",
            side_effect=lambda name,payload,validator: Path("/tmp/odometry-lab-test.yaml"),
        ):
            with self.assertRaisesRegex(ValueError,"configuration ID"):
                lab.add_pipeline_configuration({
                    "id":"   ","name":"Blank ID","selected":False,"state":pipeline,
                })

    def test_save_lab_yaml_persists_current_pipeline_and_batch(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.batch_thread=None
        lab.bridge=None
        lab.batch_revision=1
        lab.settings=validate({**DEFAULTS,"imu_hz":80.0})
        lab.current_pipeline=validate_pipeline(DEFAULT_PIPELINE)
        lab.pipeline_batch=odometry_runtime.validate_pipeline_batch({
            "configs":[{
                "id":"baseline","name":"Baseline","selected":True,
                "state":lab.current_pipeline,
            }],
            "results":[{
                "config_id":"baseline","config_name":"Baseline",
                "profile":"square","comparison_model":"ideal-reference-v1",
                "position_rmse_m":0.01,
                "trajectory":{
                    "reference":[[0.0,0.0],[1.0,0.0]],
                    "ground_truth":[[0.0,0.0],[1.0,0.0]],
                    "filtered":[[0.0,0.0],[1.0,0.01]],
                },
            }],
        })
        chosen={
            "nodes":{"wheel":True,"madgwick":False,"heading":False,"magnetometer":False},
            "wheel_fields":["x","y","vyaw"],
            "imu_feedthrough":False,
        }
        captured={}
        with tempfile.TemporaryDirectory() as td:
            def capture_save(name,payload,validator):
                captured["name"]=name
                captured["document"]=validator(payload)
                return Path(td)/"odometry_lab.yaml"
            with patch.object(odometry_runtime,"save_lab_yaml",side_effect=capture_save):
                result=lab.save_lab_yaml(chosen)
        self.assertEqual(captured["name"],"odometry")
        self.assertEqual(captured["document"]["pipeline"],validate_pipeline(chosen))
        self.assertEqual(captured["document"]["pipeline_batch"],lab.pipeline_batch)
        self.assertEqual(result["pipeline"],validate_pipeline(chosen))
        self.assertEqual(result["settings"]["imu_hz"],80.0)
        self.assertEqual(result["pipeline_batch"]["configs"][0]["id"],"baseline")
        self.assertEqual(result["pipeline_batch"]["results"],[])
        self.assertEqual(captured["document"]["pipeline_batch"]["results"][0]["config_id"],"baseline")

    def test_load_lab_config_restores_settings_pipeline_and_batch(self):
        pipeline={
            "nodes":{"wheel":True,"madgwick":False,"heading":False,"magnetometer":False},
            "wheel_fields":["x","y","vyaw"],
            "imu_feedthrough":False,
        }
        batch={"configs":[{
            "id":"wheel-raw","name":"Wheel + raw IMU","selected":True,
            "state":pipeline,
        }],"results":[{
            "config_id":"wheel-raw","config_name":"Wheel + raw IMU",
            "profile":"square","comparison_model":"ideal-reference-v1",
            "position_rmse_m":0.02,
            "trajectory":{
                "reference":[[0.0,0.0],[1.0,0.0]],
                "ground_truth":[[0.0,0.0],[1.0,0.0]],
                "filtered":[[0.0,0.0],[1.0,0.01]],
            },
        }]}
        saved={**DEFAULTS,"imu_hz":80.0,"pipeline":pipeline,"pipeline_batch":batch}
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.batch_thread=None
        lab.bridge=None
        lab.settings=validate(DEFAULTS)
        lab.current_pipeline=validate_pipeline(DEFAULT_PIPELINE)
        lab.pipeline_batch=odometry_runtime.validate_pipeline_batch()
        lab.batch_status={"state":"idle","results":[]}
        lab.active_pipeline=validate_pipeline(DEFAULT_PIPELINE)
        lab.active_rates={key:DEFAULTS[key] for key in RATE_NAMES}
        lab._saved_yaml_cache=odometry_runtime._validated_lab_yaml(saved)
        lab._saved_yaml_signature=None
        lab.batch_revision=1
        with patch.object(odometry_runtime,"lab_yaml_path",return_value=Path("/nonexistent/odometry_lab.yaml")), patch.object(odometry_runtime,"persist") as persist_settings:
            result=lab.load_lab_config()
        persist_settings.assert_called_once()
        self.assertEqual(lab.settings["imu_hz"],80.0)
        self.assertEqual(lab.current_pipeline,validate_pipeline(pipeline))
        self.assertEqual(lab.pipeline_batch["configs"][0]["id"],"wheel-raw")
        self.assertEqual(lab.pipeline_batch["results"][0]["config_id"],"wheel-raw")
        self.assertTrue(result["restart_required"])
        self.assertEqual(result["pipeline"],validate_pipeline(pipeline))
        self.assertEqual(result["pipeline_batch"]["configs"][0]["id"],"wheel-raw")
        self.assertEqual(result["pipeline_batch"]["results"],[])
        self.assertEqual(result["pipeline_batch_revision"],2)

    def test_stop_sim_retains_process_and_log_when_process_stop_fails(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.gui=SimpleNamespace(close=lambda:"closed")
        lab.bridge=None
        proc=object()
        closed=[]
        lab.proc=proc
        lab.log=SimpleNamespace(close=lambda:closed.append("closed"))
        lab.active_rates={"ekf_hz":100.0}
        lab.error=None
        with patch.object(odometry_runtime,"stop_process",return_value=False):
            with self.assertRaisesRegex(RuntimeError,"did not exit"):
                lab.stop_sim(close_bridge=True)
        self.assertIs(lab.proc,proc)
        self.assertIsNotNone(lab.log)
        self.assertEqual(closed,[])
        self.assertEqual(lab.active_rates,{"ekf_hz":100.0})

    def test_stop_sim_clears_process_and_log_after_confirmed_exit(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.gui=SimpleNamespace(close=lambda:"closed")
        lab.bridge=None
        lab.proc=object()
        closed=[]
        lab.log=SimpleNamespace(close=lambda:closed.append("closed"))
        lab.active_rates={"ekf_hz":100.0}
        lab.error=None
        with patch.object(odometry_runtime,"stop_process",return_value=True):
            lab.stop_sim(close_bridge=True)
        self.assertIsNone(lab.proc)
        self.assertIsNone(lab.log)
        self.assertEqual(closed,["closed"])
        self.assertIsNone(lab.active_rates)

    def test_runtime_mutations_are_blocked_after_shutdown_begins(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.closing=True
        lab.batch_thread=None
        lab.bridge=None
        lab.settings=validate(DEFAULTS)
        lab.current_pipeline=validate_pipeline(DEFAULT_PIPELINE)
        lab.pipeline_batch=odometry_runtime.validate_pipeline_batch()
        with self.assertRaisesRegex(RuntimeError,"shutting down"):
            lab.change_settings({"imu_hz":80})
        with self.assertRaisesRegex(RuntimeError,"shutting down"):
            lab.change_pipeline(DEFAULT_PIPELINE)
        with self.assertRaisesRegex(RuntimeError,"shutting down"):
            lab.add_pipeline_configuration({
                "id":"blocked","name":"Blocked","selected":False,
                "state":lab.current_pipeline,
            })
        with self.assertRaisesRegex(RuntimeError,"shutting down"):
            lab.run_selected_batch()

    def test_restart_is_rejected_once_backend_shutdown_begins(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.closing=True
        lab.attach=False
        lab.current_pipeline=validate_pipeline(DEFAULT_PIPELINE)
        with self.assertRaisesRegex(RuntimeError,"shutting down"):
            lab.restart()

    def test_stop_simulation_is_rejected_during_restart(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.restarting=True
        lab.batch_thread=None
        with self.assertRaisesRegex(RuntimeError,"restart is in progress"):
            lab.stop_simulation()

    def test_current_pipeline_changes_are_blocked_during_a_run(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.batch_thread=None
        lab.bridge=None
        lab.current_pipeline=validate_pipeline(DEFAULT_PIPELINE)
        chosen={
            "nodes":{"wheel":False,"madgwick":True,"heading":False,"magnetometer":True},
            "wheel_fields":[],
            "imu_feedthrough":True,
        }
        self.assertEqual(
            lab.change_pipeline(chosen),
            validate_pipeline(chosen),
        )
        class RunningNode:
            state="running"
        class RunningBridge:
            node=RunningNode()
        lab.bridge=RunningBridge()
        with self.assertRaisesRegex(RuntimeError,"Cancel experiment"):
            lab.change_pipeline(DEFAULT_PIPELINE)

    def test_failed_publish_keeps_original_calibration_unchanged(self):
        with tempfile.TemporaryDirectory() as td:
            published=Path(td)/"odometry_calibration.yaml"
            backups=Path(td)/"backups"
            original=yaml.safe_dump({
                "schema_version":1,
                "rates":{key:DEFAULTS[key] for key in RATE_NAMES},
            },sort_keys=False)
            published.write_text(original)
            settings=validate({**DEFAULTS,"imu_hz":80.0})
            with patch.object(odometry_runtime,"PUBLISHED",published):
                with patch.object(odometry_runtime,"BACKUPS",backups):
                    with patch.object(odometry_runtime.os,"replace",side_effect=OSError("rename failed")):
                        with self.assertRaisesRegex(OSError,"rename failed"):
                            odometry_runtime.publish_settings(settings)
            self.assertEqual(published.read_text(),original)
            self.assertEqual(len(list(backups.glob("*.yaml"))),1)
            self.assertEqual(list(published.parent.glob(".odometry_calibration_*")),[])

    def test_recording_is_published_only_after_all_files_succeed(self):
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        result={
            "settings":{"profile":"straight"},
            "data":{"ground_truth":[{"t":0.0,"x":0.0,"y":0.0}],
                    "ekf":[{"t":0.0,"x":0.0,"y":0.0}]},
            "metrics":{"filtered":{}},
        }
        with tempfile.TemporaryDirectory() as td:
            with patch.object(odometry_runtime,"OUT",Path(td)):
                saved=lab._write_result(result)
                folder=Path(saved["saved"])
                self.assertTrue((folder/"result.json").is_file())
                self.assertTrue((folder/"ground_truth.csv").is_file())
                self.assertTrue((folder/"ekf.csv").is_file())
                self.assertEqual(list((Path(td)/"recordings").glob(".odometry_recording_*")),[])
                with patch.object(odometry_runtime,"write_result",side_effect=OSError("disk full")):
                    with self.assertRaisesRegex(OSError,"disk full"):
                        lab._write_result(result)
                final_folders=[item for item in (Path(td)/"recordings").iterdir()
                               if item.is_dir() and not item.name.startswith(".")]
                self.assertEqual(len(final_folders),1)
                self.assertEqual(list((Path(td)/"recordings").glob(".odometry_recording_*")),[])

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

    def test_saved_odometry_yaml_is_cached_until_the_file_changes(self):
        with tempfile.TemporaryDirectory() as td:
            saved_path=Path(td)/"odometry_lab.yaml"
            pipeline=validate_pipeline(DEFAULT_PIPELINE)
            batch=odometry_runtime.validate_pipeline_batch({
                "configs":[{
                    "id":"cache-config","name":"Cache config","selected":True,
                    "state":pipeline,
                }],
                "results":[{
                    "config_id":"cache-config","config_name":"Cache config",
                    "profile":"square","comparison_model":"ideal-reference-v1",
                    "position_rmse_m":0.02,
                    "trajectory":{
                        "reference":[[0.0,0.0],[1.0,0.0]],
                        "ground_truth":[[0.0,0.0],[1.0,0.0]],
                        "filtered":[[0.0,0.0],[1.0,0.01]],
                    },
                }],
            })
            payload={**validate(DEFAULTS),"pipeline":pipeline,"pipeline_batch":batch}
            save("odometry",payload,saved_path)
            raw=read("odometry",saved_path)
            lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
            lab._saved_yaml_cache=odometry_runtime._validated_lab_yaml(raw)
            lab._saved_yaml_signature=odometry_runtime._file_signature(saved_path)
            with patch.object(odometry_runtime,"lab_yaml_path",return_value=saved_path), patch.object(odometry_runtime,"read_lab_yaml",side_effect=lambda name:read(name,saved_path)) as read_saved:
                first=lab._saved_yaml_snapshot()
                second=lab._saved_yaml_snapshot()
                self.assertIs(first,second)
                read_saved.assert_not_called()

                updated={**payload,"imu_hz":120.0}
                save("odometry",updated,saved_path)
                refreshed=lab._saved_yaml_snapshot()
                self.assertEqual(refreshed["settings"]["imu_hz"],120.0)
                self.assertEqual(read_saved.call_count,1)

    def test_batch_results_use_a_separate_revisioned_snapshot(self):
        pipeline=validate_pipeline(DEFAULT_PIPELINE)
        batch=odometry_runtime.validate_pipeline_batch({
            "configs":[{
                "id":"snapshot-config","name":"Snapshot config","selected":True,
                "state":pipeline,
            }],
            "results":[{
                "config_id":"snapshot-config","config_name":"Snapshot config",
                "profile":"square","comparison_model":"ideal-reference-v1",
                "position_rmse_m":0.01,
                "trajectory":{
                    "reference":[[0.0,0.0],[1.0,0.0]],
                    "ground_truth":[[0.0,0.0],[1.0,0.0]],
                    "filtered":[[0.0,0.0],[1.0,0.01]],
                },
            }],
        })
        lab=odometry_runtime.Lab.__new__(odometry_runtime.Lab)
        lab.lock=threading.RLock()
        lab.pipeline_batch=batch
        lab.batch_revision=17
        snapshot=lab.pipeline_batch_snapshot()
        self.assertEqual(snapshot["revision"],17)
        self.assertEqual(snapshot["pipeline_batch"],{
            "configs":batch["configs"],"results":[],
        })
        history=lab.pipeline_batch_results_snapshot()
        self.assertEqual(history,{"results":batch["results"],"revision":17})
        runtime=(ROOT/"tools/labs/odometry_lab/backend/runtime.py").read_text()
        status=runtime.split("    def status(self):",1)[1].split("    def publish(self):",1)[0]
        self.assertIn('"pipeline_batch_revision":self.batch_revision',status)
        self.assertIn('lab_yaml_matches=getattr(self,"_saved_yaml_matches_live",False)',status)
        self.assertNotIn('saved_batch==self.pipeline_batch',status)
        self.assertIn('"results":[]',status)
        self.assertIn('def _refresh_saved_yaml_match_state(self):',runtime)
        self.assertIn('def pipeline_batch_results_snapshot(self):',runtime)
        http_api=(ROOT/"tools/labs/odometry_lab/backend/http_api.py").read_text()
        self.assertIn('path=="/api/pipeline/batch"',http_api)
        self.assertIn('path=="/api/pipeline/batch/results"',http_api)
        dashboard=(ROOT/"tools/labs/odometry_lab/web/dashboard.html").read_text()
        self.assertIn("apiGet('/api/pipeline/batch')",dashboard)
        self.assertIn("apiGet('/api/pipeline/batch/results')",dashboard)
        self.assertIn("let statusPollInFlight=false",dashboard)
        self.assertIn("window.setTimeout(poll,1000)",dashboard)
        self.assertIn("const batchSnapshot=window.SCROBOTODOMETRYBatch?.get?.()||{}",dashboard)
        self.assertIn("document.addEventListener('click',event=>",dashboard)
        self.assertIn("event.target?.closest?.('#sc-odometry-experiment-tab')",dashboard)
        self.assertNotIn("experimentTab?.addEventListener('click'",dashboard)
        self.assertIn("if(resultsRequested&&loadedResultsRevision===loadedBatchRevision",dashboard)
        self.assertIn("const requestedSettings=fields()",dashboard)
        self.assertIn("if(!last||keys.some(key=>requestedSettings[key]!==last.settings?.[key]))",dashboard)
        self.assertIn("if(!last||JSON.stringify(requestedPipeline)!==JSON.stringify(last.pipeline||{}))",dashboard)
        self.assertIn("function updateStartSimulationControl(state=last)",dashboard)
        self.assertIn("Another ODOMETRY action is still in progress.",dashboard)
        self.assertIn("Unavailable in --attach mode",dashboard)
        self.assertIn("const shouldRenderBatchResults=window.SCROBOTODOMETRYBatch?.isResultsRequested?.()===true",dashboard)
        self.assertIn("if(shouldRenderBatchResults&&(batchPlotKey!==lastBatchPlotKey||!hasCompatibleBatch))",dashboard)
        self.assertIn("resultsRevision:()=>loadedResultsRevision",dashboard)
        self.assertIn("resultsRevision:window.SCROBOTODOMETRYBatch?.resultsRevision?.()??-1",dashboard)

    def test_dashboard_batch_visual_comparison_contract(self):
        dashboard=(ROOT/"tools/labs/odometry_lab/web/dashboard.html").read_text()
        # Each batch configuration retains one color across its Gazebo and EKF paths.
        self.assertIn('pathTrace(name+" · Gazebo",item.ground_truth,color,"dot",2)',dashboard)
        self.assertIn('pathTrace(name+" · EKF",item.filtered,color,"solid",2)',dashboard)
        self.assertIn('return full.toLowerCase().startsWith("configuration")',dashboard)
        self.assertIn('const savedConfigOrder=new Map',dashboard)
        # The table marks the minimum numeric value in each metric column and
        # highlights the configuration with the most column wins.
        self.assertIn('const metricColumns=[',dashboard)
        self.assertIn('"angular_velocity_ise_rad2_s"',dashboard)
        self.assertIn("td.classList.add('is-column-best')",dashboard)
        self.assertIn("row.classList.add('is-best-config')",dashboard)
        self.assertIn("'Most column wins · '+bestCellCounts[index]+'/'+metricColumns.length",dashboard)
        # The shared action-bar detail uses the live batch progress, including
        # its one-based current index, instead of only showing profile/elapsed.
        self.assertIn('function batchProgressText(run)',dashboard)
        self.assertIn('completed+1',dashboard)
        self.assertIn('batchRun.state==="running"?batchProgressText(batchRun)',dashboard)
        self.assertIn('detail.className="sc-experiment-detail"',dashboard)
        self.assertIn('detail.textContent=detailText;',dashboard)
        self.assertIn('status.textContent=batchProgressText(run);',dashboard)

if __name__=="__main__":
    unittest.main()
