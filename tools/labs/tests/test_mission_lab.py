from copy import deepcopy
from http.server import ThreadingHTTPServer
from threading import Thread
from pathlib import Path
import re
import unittest
from unittest.mock import Mock, patch

from tools.labs.mission_lab.backend.config import DEFAULTS, next_pose_name, validate
from tools.labs.mission_lab.backend import production_config
from tools.labs.mission_lab.backend.runtime import MissionRuntime, _tail_text
from tools.labs.mission_lab.backend.clock_telemetry import realtime_factor, topic_frequency


class MissionLabBackendTests(unittest.TestCase):
    def test_live_smoke_client_obeys_mission_json_request_contract(self):
        from tools.labs.mission_lab.http_api import Handler
        from tools.labs.tests.live_lab_runtime_smoke import (
            check_app, request_json, stop_simulation,
        )

        # Exercise the real HTTP request guard against a fake runtime. No ROS,
        # Gazebo, configuration writes, or experiment start is involved.
        state = {"state": "stopped", "runtime_contract": {}}
        runtime = Mock()
        runtime.status.side_effect = lambda: dict(state)
        runtime.log.return_value = ""
        runtime.start.side_effect = lambda settings: state.update(state="running") or dict(state)
        runtime.stop.side_effect = lambda: state.update(state="stopped") or dict(state)
        handler = type("SmokeMissionHandler", (Handler,), {"runtime": runtime})
        with patch("tools.labs.mission_lab.http_api.load", return_value={}):
            with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
                thread = Thread(target=server.serve_forever, daemon=True)
                thread.start()
                try:
                    base = f"http://127.0.0.1:{server.server_port}"
                    code, _ = request_json(base + "/api/runtime/start", {})
                    self.assertEqual(code, 403)
                    runtime.start.assert_not_called()
                    result = check_app(base, "mission", timeout=10)
                    self.assertEqual(result["health_value"], "running")
                    runtime.start.assert_called_once_with({})
                    stop_simulation(base, "mission", timeout=10)
                    runtime.stop.assert_called_once_with()
                    self.assertEqual(state["state"], "stopped")
                finally:
                    server.shutdown()
                    thread.join(timeout=5)

    def test_missing_trial_log_is_safe_to_read(self):
        self.assertEqual(_tail_text(None), "")

    def test_default_mission_config_is_valid(self):
        settings = validate(deepcopy(DEFAULTS))
        self.assertNotIn("batch", settings)
        self.assertEqual(settings["pose_presets"], {})

    def test_legacy_mission_config_migrates_missing_pose_presets(self):
        legacy = deepcopy(DEFAULTS)
        legacy.pop("pose_presets")
        self.assertEqual(validate(legacy)["pose_presets"], {})

    def test_legacy_repeat_count_is_removed_from_saved_config(self):
        legacy = deepcopy(DEFAULTS)
        legacy["batch"] = {"trials": 12}
        checked = validate(legacy)
        self.assertNotIn("batch", checked)
        self.assertEqual(checked["pose_presets"], {})

    def test_invalid_mission_config_is_rejected(self):
        cases = (
            (("spawn", "x"), 99),
            (("localization", "search_angular_speed"), 0),
            (("localization", "stable_samples"), 0),
            (("localization", "timeout_s"), float("nan")),
        )
        for (group, key), value in cases:
            with self.subTest(group=group, key=key):
                settings = deepcopy(DEFAULTS)
                settings[group][key] = value
                with self.assertRaises(ValueError):
                    validate(settings)

    def test_unknown_config_fields_are_rejected(self):
        settings = deepcopy(DEFAULTS)
        settings["production_publish"] = True
        with self.assertRaises(ValueError):
            validate(settings)

    def test_named_start_poses_are_validated_and_normalized(self):
        settings = deepcopy(DEFAULTS)
        settings["pose_presets"] = {
            "A": {"x": -1.25, "y": 2.5, "yaw_deg": 135},
            "B": {"x": 0, "y": 0, "yaw_deg": -90},
        }
        checked = validate(settings)
        self.assertEqual(checked["pose_presets"]["A"]["x"], -1.25)
        self.assertEqual(checked["pose_presets"]["B"]["yaw_deg"], -90.0)

    def test_invalid_named_start_poses_are_rejected(self):
        cases = (
            ("a", {"x": 0, "y": 0, "yaw_deg": 0}),
            ("AA", {"x": 0, "y": 0, "yaw_deg": 0}),
            ("A", {"x": 9, "y": 0, "yaw_deg": 0}),
            ("A", {"x": 0, "y": 0, "yaw_deg": 181}),
            ("B", {"x": True, "y": 0, "yaw_deg": 0}),
            ("A", {"x": 0, "y": 0, "yaw_deg": 0, "seed": 42}),
        )
        for name, pose in cases:
            with self.subTest(name=name, pose=pose):
                settings = deepcopy(DEFAULTS)
                settings["pose_presets"] = {name: pose}
                with self.assertRaises(ValueError):
                    validate(settings)

    def test_next_pose_name_selects_first_unused_letter(self):
        self.assertEqual(next_pose_name({}), "A")
        self.assertEqual(next_pose_name({"A": {}, "B": {}}), "C")
        with self.assertRaises(ValueError):
            next_pose_name({chr(65 + index): {} for index in range(26)})

    def test_production_configuration_snapshot_uses_published_file_values(self):
        docs = {
            "camera": {
                "color": {"width": 1920, "height": 1080, "fps": 30},
                "depth": {"width": 1280, "height": 720, "fps": 30, "enabled": True},
            },
            "mobility": {
                "motor": {"model": "first_order", "tau_left": 0.05, "tau_right": 0.05},
                "physics": {"drive_contact_mu": 5.0, "caster_contact_mu": 0.05},
            },
            "odometry": {"rates": {
                "wheel_odom_hz": 100, "imu_hz": 100, "magnetometer_hz": 100,
                "ground_truth_hz": 100, "ekf_hz": 100,
            }},
            "landmarks": {
                "tag_global_localizer": {"ros__parameters": {
                    "max_tag_distance": 10.0, "relocalization_max_distance": 8.0,
                    "max_view_angle_deg": 35, "min_decision_margin": 20,
                    "default_sample_count": 15, "processing_rate": 20, "publish_rate": 30,
                }},
                "tag_approach_controller": {"ros__parameters": {
                    "default_target_distance": 0.9, "search_angular_velocity": 0.45,
                    "max_detection_distance": 10.0,
                }},
            },
            "perception": {"apriltag": {"ros__parameters": {
                "family": "16h5", "size": 0.15,
                "detector": {"threads": 2, "decimate": 1.0},
            }}},
            "ekf": {"ekf_filter_node": {"ros__parameters": {"frequency": 100}}},
        }

        def read(key):
            return docs[key], {
                "path": f"/installed/{key}.yaml",
                "mode": "installed package",
                "build_matches_source": True,
            }

        with patch.object(production_config, "_read_package_config", side_effect=read):
            snapshot = production_config.snapshot()
        self.assertEqual(snapshot["camera"]["color"]["resolution"], "1920 × 1080")
        self.assertEqual(snapshot["camera"]["color"]["fps"], 30)
        self.assertEqual(snapshot["apriltags"]["localizer"]["relocalization_max_distance_m"], 8.0)
        self.assertEqual(snapshot["apriltags"]["localizer"]["max_tag_distance_m"], 10.0)
        self.assertEqual(snapshot["apriltags"]["approach"]["search_angular_velocity_rad_s"], 0.45)
        self.assertEqual(snapshot["odometry"]["ground_truth_hz"], 100)
        self.assertEqual(snapshot["published_parameters"]["camera"], docs["camera"])
        self.assertEqual(snapshot["published_parameters"]["localization"], docs["landmarks"])

    def test_diagnostic_topic_frequency_uses_recent_wall_arrivals(self):
        self.assertAlmostEqual(topic_frequency([1.0, 2.0, 3.0, 4.0], 4.0), 1.0)
        self.assertIsNone(topic_frequency([1.0], 4.0))
        self.assertIsNone(topic_frequency([1.0, 1.02], 1.02))

    def test_mission_diagnostics_card_contains_readiness_rates_resources_and_logs(self):
        root = Path(__file__).resolve().parents[3]
        html = (root / "tools/labs/mission_lab/web/index.html").read_text()
        app = (root / "tools/labs/mission_lab/web/app.js").read_text()
        style = (root / "tools/labs/mission_lab/web/style.css").read_text()
        shared_components = (root / "tools/labs/shared/lab_components.css").read_text()
        telemetry = (root / "tools/labs/mission_lab/backend/clock_telemetry.py").read_text()
        for element_id in (
            "diag-map-state", "diag-global-costmap-state", "diag-local-costmap-state",
            "diag-tf-state", "diag-topic-rate-rows", "diag-process-rows",
            "diag-gpu-rows", "diag-config-list", "diag-trial-log",
            "diag-gazebo-log", "diag-rviz-log",
        ):
            with self.subTest(element_id=element_id):
                self.assertIn(f'id="{element_id}"', html)
                self.assertIn(element_id, app)
        for topic in (
            '"/map"', '"/global_costmap/costmap"', '"/local_costmap/costmap"',
            '"/apriltag/detections"', '"/evaluation/ground_truth_odom"',
            '"/plan"', '"/local_plan"',
        ):
            with self.subTest(topic=topic):
                self.assertIn(topic, telemetry)
        self.assertIn("function renderDiagnostics(", app)
        self.assertIn("function renderDiagnosticRates(", app)
        self.assertIn("function renderDiagnosticProcesses(", app)
        self.assertIn("function renderDiagnosticGpu(", app)
        self.assertIn('class="panel run-diagnostics"', html)
        self.assertIn('class="planner-status-grid compact-grid"', html)
        self.assertIn('class="metrics readiness"', html)
        self.assertNotIn("mission-diagnostics-grid", html)
        self.assertIn(".mission-lab .run-diagnostics .diagnostics-content", style)
        self.assertIn("padding-top:12px", style)
        self.assertIn("function plotCircle(group,x,y,radiusMeters,fill)", app)
        self.assertIn("window.SCCourtMap.drawPoseMarker(", app)
        self.assertNotIn('id="human-ax"', html)
        self.assertIn('stroke:"none","stroke-width":0', app)
        self.assertIn('radiusMeters*680/venue.x', app)
        self.assertIn("function renderDiagnostics(", app)

        nav2_app = (root / "tools/labs/nav2_lab/planning/web/app.js").read_text()
        self.assertIn("function plotPixelCircle(g,x,y,radiusPixels,fill)", nav2_app)
        self.assertIn("plotPixelCircle(draft,n('human-ax'),n('human-ay'),5", nav2_app)

        # Keep one Nav2-style Diagnostics panel visible regardless of which
        # Case A subtab is selected: it is a sibling of both planner views.
        experiments = html.index('<section class="planner-view" id="mission-experiments"')
        diagnostics = html.index('<details class="panel run-diagnostics">')
        case_b = html.index('<section class="mission-case-view" id="case-b-panel"')
        experiment_close = html.index('</section>\n  <details class="panel run-diagnostics">', experiments)
        self.assertLess(experiments, experiment_close)
        self.assertLess(experiment_close, diagnostics)
        self.assertLess(diagnostics, case_b)
        self.assertIn("class=\"performance-columns\"", html)
        self.assertIn("class=\"lab-logs\"", html)
        self.assertIn("id=\"diag-topic-rate-rows\"", html)

        court_map = (root / "tools/labs/shared/court_map.js").read_text()
        nav2_app = (root / "tools/labs/nav2_lab/planning/web/app.js").read_text()
        self.assertIn("plotCircle(g,0,y,0.025,'#f2ca36',null)", court_map)
        self.assertIn("stroke:'#318fe8'", court_map)
        self.assertIn("'stroke-width':.03*Math.min", court_map)
        self.assertIn("function plotCircle(group,x,y,radiusMeters,fill)", app)
        self.assertIn("function plotCircle(g,x,y,radiusMeters,fill)", nav2_app)
        self.assertIn("rx:radiusMeters*680/venue.x", nav2_app)
        ids = re.findall(r'\bid="([^"]+)"', html)
        self.assertEqual(len(ids), len(set(ids)), "Mission Lab HTML IDs must remain unique")

    def test_live_clock_rtf_uses_simulated_time_over_wall_time(self):
        marks = [(7.0, 10.0), (8.0, 10.4), (9.0, 11.0), (10.0, 11.6)]
        self.assertAlmostEqual(realtime_factor(marks, 10.0), 0.53, places=2)
        self.assertEqual(realtime_factor(marks, 12.0), 0.0)
        self.assertIsNone(realtime_factor([], 10.0))
        self.assertIsNone(realtime_factor([(10.0, 1.0)], 10.0))

    def test_batch_aggregation_reports_only_successful_trial_metrics(self):
        frozen = {
            "batch_id": "20261219_010203_abcd",
            "git_sha": "deadbeef",
            "created_at_utc": "2026-12-19T01:02:03+00:00",
            "total_trials": 3,
        }
        trials = [
            {"status": "success", "metrics": {
                "position_rmse_m": 0.03, "heading_rmse_deg": 1.5,
                "position_error_m": 0.04, "heading_error_deg": 2.0,
            }},
            {"status": "success", "metrics": {
                "position_rmse_m": 0.06, "heading_rmse_deg": 3.5,
                "position_error_m": 0.08, "heading_error_deg": 4.0,
            }},
            {"status": "error", "error": "action server unavailable"},
        ]
        summary = MissionRuntime._aggregate(trials, frozen)
        self.assertEqual(summary["status"], "complete")
        self.assertEqual(summary["successes"], 2)
        self.assertEqual(summary["failures"], 1)
        self.assertAlmostEqual(summary["success_rate"], 2 / 3)
        self.assertAlmostEqual(summary["execution_rate"], 1.0)
        self.assertAlmostEqual(summary["position_rmse_mean_m"], 0.045)
        self.assertAlmostEqual(summary["heading_rmse_max_deg"], 3.5)
        self.assertAlmostEqual(summary["final_position_error_mean_m"], 0.06)

    def test_navigation_and_tag_estimation_metrics_are_aggregated(self):
        frozen = {
            "batch_id": "20261219_010203_abcd",
            "git_sha": "deadbeef",
            "created_at_utc": "2026-12-19T01:02:03+00:00",
            "total_trials": 2,
        }
        trials = [
            {"status": "success", "metrics": {
                "navigation_position_rmse_m": 0.12,
                "navigation_position_ise_m2_s": 0.20,
                "navigation_heading_rmse_deg": 3.0,
                "navigation_finishing_time_sim_s": 35.0,
                "navigation_path_cross_track_rmse_m": 0.04,
                "tag_estimation_position_rmse_m": 0.05,
                "tag_estimation_heading_rmse_deg": 2.0,
            }},
            {"status": "success", "metrics": {
                "navigation_position_rmse_m": 0.18,
                "navigation_position_ise_m2_s": 0.30,
                "navigation_heading_rmse_deg": 5.0,
                "navigation_finishing_time_sim_s": 45.0,
                "navigation_path_cross_track_rmse_m": 0.06,
                "tag_estimation_position_rmse_m": 0.03,
                "tag_estimation_heading_rmse_deg": 4.0,
            }},
        ]
        summary = MissionRuntime._aggregate(trials, frozen)
        self.assertAlmostEqual(summary["navigation_position_rmse_mean_m"], 0.15)
        self.assertAlmostEqual(summary["navigation_position_ise_mean_m2_s"], 0.25)
        self.assertAlmostEqual(summary["navigation_finishing_time_mean_sim_s"], 40.0)
        self.assertAlmostEqual(summary["navigation_path_cross_track_rmse_mean_m"], 0.05)
        self.assertAlmostEqual(summary["tag_estimation_position_rmse_mean_m"], 0.04)
        self.assertAlmostEqual(summary["tag_estimation_heading_rmse_mean_deg"], 3.0)

    def test_mission_rviz_uses_production_map_costmaps_and_nav2_paths(self):
        root = Path(__file__).resolve().parents[3]
        rviz = (root / "tools/labs/mission_lab/config/mission.rviz").read_text()
        for topic in ("/map", "/global_costmap/costmap", "/local_costmap/costmap", "/plan", "/local_plan"):
            with self.subTest(topic=topic):
                self.assertIn("Value: " + topic, rviz)
        self.assertIn("Fixed Frame: map", rviz)

    def test_batch_refuses_to_reuse_a_simulation_that_did_not_exit(self):
        class RunningProcess:
            def poll(self):
                return None

        runtime = MissionRuntime()
        runtime.process = RunningProcess()
        with self.assertRaisesRegex(RuntimeError, "refusing to reuse"):
            runtime._start_owned_stack(validate(deepcopy(DEFAULTS)), require_fresh=True)

    def test_batch_does_not_terminate_a_manual_mission_simulation(self):
        class RunningProcess:
            def poll(self):
                return None

        runtime = MissionRuntime()
        runtime.process = RunningProcess()
        with patch.object(runtime, "_preflight"):
            with self.assertRaisesRegex(RuntimeError, "Stop the manual Mission Lab simulation"):
                runtime.start_batch(validate(deepcopy(DEFAULTS)), ["Current"])
        self.assertEqual(runtime.batch["state"], "idle")

    def test_batch_status_keeps_large_trial_history_out_of_poll_payload(self):
        runtime = MissionRuntime()
        runtime.batch = {
            "state": "complete",
            "trial_results": [{"trial": 1, "status": "success", "metrics": {}}],
            "summary": {
                "successes": 1,
                "trials": [{"trial": 1, "status": "success", "trajectory": [1, 2, 3]}],
            },
        }
        payload = runtime.batch_status()
        self.assertEqual(payload["summary"], {"successes": 1})
        self.assertEqual(payload["trial_results"][0]["trial"], 1)
        self.assertEqual(len(runtime.batch["summary"]["trials"]), 1)

    def test_positioner_marker_focus_and_initial_parameter_values(self):
        root = Path(__file__).resolve().parents[3]
        html = (root / "tools/labs/mission_lab/web/index.html").read_text()
        app = (root / "tools/labs/mission_lab/web/app.js").read_text()
        style = (root / "tools/labs/mission_lab/web/style.css").read_text()
        shared_components = (root / "tools/labs/shared/lab_components.css").read_text()
        court_map = (root / "tools/labs/shared/court_map.js").read_text()
        planner_app = (root / "tools/labs/nav2_lab/planning/web/app.js").read_text()

        expected_values = {
            "spawn-x": "2.0",
            "spawn-y": "3.05",
            "spawn-yaw": "180",
            "search-speed": "0.35",
            "timeout-s": "60",
            "stable-duration": "1.0",
            "stable-samples": "15",
            "position-tolerance": "0.10",
            "heading-tolerance": "10",
        }
        for input_id, value in expected_values.items():
            with self.subTest(input_id=input_id):
                self.assertRegex(
                    html,
                    rf'id="{input_id}"[^>]*value="{value}"',
                )

        # Nav2 Planner and Mission Lab use one shared pose-marker renderer.
        self.assertIn("function drawPoseMarker(", court_map)
        self.assertIn("drawPoseMarker};", court_map)
        self.assertIn("SCCourtMap.drawPoseMarker", app)
        self.assertIn("SCCourtMap.drawPoseMarker", planner_app)
        self.assertNotIn('svgNode("polygon"', app)

        # The top-level Nav2-family navigation is translated to Mission cases.
        self.assertIn('class="sc-masthead-nav mission-case-nav"', html)
        for case_name in ("A", "B", "C"):
            with self.subTest(case_name=case_name):
                self.assertIn(f'data-case="{case_name}"', html)
                self.assertIn(f'data-case-panel="{case_name}"', html)
        self.assertIn("function bindCaseTabs()", app)
        self.assertIn('button.hidden=activeCase!=="A"', app)

        # Save and Load YAML belong in the shared footer action bar.
        footer_start = html.index('<footer class="actionbar sc-actionbar">')
        footer_end = html.index("</footer>", footer_start)
        footer = html[footer_start:footer_end]
        self.assertIn('id="save-config"', footer)
        self.assertIn(">Save YAML</button>", footer)
        self.assertIn('id="load-config"', footer)
        self.assertIn(">Load YAML</button>", footer)
        self.assertNotIn('id="save-config"', html[:footer_start])
        self.assertNotIn('id="load-config"', html[:footer_start])
        self.assertIn('id="publish-state"', footer)
        self.assertLess(footer.index('id="action-state"'), footer.index('id="publish-state"'))
        # Mission uses the same reserved, two-line action status slot as every lab.
        self.assertNotIn(".mission-lab .actionbar .action-status{", style)
        self.assertIn("height:64px!important", shared_components)
        self.assertIn("grid-template-rows:16px 14px", shared_components)
        self.assertIn("height:36px!important", shared_components)
        self.assertIn("function actionBarClearance()", (root / "tools/labs/shared/lab_components.js").read_text())
        self.assertIn('aria-live="polite"', footer)
        self.assertNotIn("#action-detail", style)

        # Case tabs remain side by side rather than wrapping into a column.
        self.assertIn("flex-direction:row!important;", style)
        self.assertIn("flex-wrap:nowrap!important;", style)
        self.assertIn(".mission-lab .mission-case-nav>a.tab", style)

        # Save/Load/Delete saved-pose controls sit after the batch pose options.
        pose_manager_start = html.index('class="scene-subsection mission-pose-manager"')
        pose_manager_end = html.index('<div class="scene-subsection"', pose_manager_start)
        pose_manager = html[pose_manager_start:pose_manager_end]
        batch_list = pose_manager.index('id="batch-pose-list"')
        actions = pose_manager.index('class="pose-preset-actions"')
        self.assertLess(batch_list, actions)
        for control_id in ("save-pose", "load-pose", "delete-pose"):
            with self.subTest(control_id=control_id):
                self.assertGreater(pose_manager.index(f'id="{control_id}"'), actions)
        self.assertIn("grid-template-columns:minmax(0,1fr);", style)

        # The saved-pose selector is right-aligned within its label row.
        self.assertIn('<label for="pose-preset"><span>Saved pose</span>', html)
        self.assertIn("grid-template-columns:minmax(0,1fr) minmax(160px,280px);", style)
        self.assertIn(".mission-lab .mission-pose-manager #pose-preset", style)

        # The live/current spawn is displayed as M while retaining the
        # backend's stable "Current" token for batch submission.
        self.assertIn('const items=[["Current","Current spawn · use fields above","M"]];', app)
        self.assertIn("strong.textContent=displayName||name", app)
        self.assertIn('batch.current_pose==="Current"?"M"', app)
        self.assertIn('row.pose_name==="Current"?"M"', app)
        runtime = (root / "tools/labs/mission_lab/backend/runtime.py").read_text()
        self.assertIn('if name == "Current":', runtime)

        # Mouse focus should not leave the accent focus halo; keyboard users
        # retain a visible focus indicator.
        self.assertIn(".mission-lab #courtMap:focus{", style)
        self.assertIn("outline:none;", style)
        self.assertIn(".mission-lab #courtMap:focus-visible{", style)
        self.assertIn("outline:2px solid var(--accent);", style)

        # Mission Lab now submits a collection of poses: one trial per pose.
        self.assertNotIn('id="batch-trials"', html)
        self.assertNotIn("batch-trials", app)
        self.assertNotIn('settings["batch"]["trials"]', runtime)
        self.assertIn("total = len(poses)", runtime)
        self.assertNotIn('"repeat": repeat', runtime)
        self.assertNotIn('DEFAULTS["batch"]', app)

        # Four live telemetry cards use the canonical small / strong / span rows.
        metrics_start = html.index('<div class="metrics planner-live-metrics">')
        metrics_end = html.index('<section class="mission-case-view"', metrics_start)
        metric_markup = html[metrics_start:metrics_end]
        telemetry_details = {
            "RTF": ("rtf-value", "Simulated seconds per wall second"),
            "CPU": ("lab-cpu", "CPU use · 100% equals one logical core"),
            "RAM": ("lab-ram", "RSS summed across Mission Lab processes"),
            "Sim time": ("perf-clock", "Elapsed Gazebo simulation time"),
        }
        for label, (element_id, detail) in telemetry_details.items():
            with self.subTest(metric=label):
                self.assertIn(
                    f'<div class="metric"><small>{label}</small>'
                    f'<strong id="{element_id}">—</strong><span>{detail}</span></div>',
                    metric_markup,
                )
        self.assertEqual(metric_markup.count("<span></span>"), 0)
        self.assertNotIn("Runtime composition", html)
        self.assertNotIn("Evaluation boundary", html)

        # Published settings render six across on wide screens and
        # progressively collapse for narrower viewports.
        self.assertIn("grid-template-columns:repeat(6,minmax(0,1fr));", style)
        self.assertIn("grid-template-columns:repeat(4,minmax(0,1fr))", style)
        self.assertIn("grid-template-columns:repeat(2,minmax(0,1fr))", style)

        # The shared Description toggle gets a Mission-only fine-print hint.
        components = (root / "tools/labs/shared/lab_components.js").read_text()
        self.assertNotIn("sc-description-help", components)
        self.assertNotIn("sc-description-note", components)
        self.assertNotIn("sc-description-help", style)

    def test_production_global_localization_actions_are_optional_in_full_sim_launch(self):
        root = Path(__file__).resolve().parents[3]
        sim_launch = (root / "src/scrobot_bringup/launch/sim.launch.py").read_text()
        global_launch = (
            root / "src/scrobot_localization/launch/global_localization.launch.py"
        ).read_text()
        self.assertIn(
            "DeclareLaunchArgument('global_localization_enabled', default_value='false'",
            sim_launch,
        )
        self.assertIn("condition=IfCondition(global_localization_enabled)", sim_launch)
        self.assertIn("global_localization = include(", sim_launch)
        self.assertIn("'global_localization.launch.py'", sim_launch)
        self.assertIn("'search_angular_velocity': ParameterValue(", global_launch)

    def test_case_a_trial_uses_production_actions_and_independent_truth(self):
        root = Path(__file__).resolve().parents[3]
        source = (root / "tools/labs/mission_lab/backend/trial_runner.py").read_text()
        self.assertIn('ActionClient(self, ApproachTag, "/approach_tag")', source)
        self.assertIn('ActionClient(self, Relocalize, "/relocalize")', source)
        self.assertIn('"/evaluation/ground_truth_odom"', source)
        self.assertIn('"map", "base_footprint", Time()', source)
        self.assertIn("position_tolerance_m", source)
        self.assertIn("heading_tolerance_deg", source)
        self.assertIn('result["trajectory"] = observations', source)
        self.assertIn('ActionClient(self, NavigateToPose, "/navigate_to_pose")', source)
        self.assertIn('AprilTagDetectionArray', source)
        self.assertIn('"/apriltag/detections"', source)
        self.assertIn('Path, "/plan"', source)
        self.assertIn('navigation_position_ise_m2_s', source)
        self.assertIn('navigation_finishing_time_sim_s', source)
        self.assertIn('tag_estimation_distance_bins', source)
        self.assertIn('cancelled_before_approach_motion', source)
        self.assertIn('item["phase"] == "locked"', source)
        runtime = (root / "tools/labs/mission_lab/backend/runtime.py").read_text()
        self.assertIn('"tag_search_hold_after_lock:=true"', runtime)


if __name__ == "__main__":
    unittest.main()
