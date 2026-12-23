"""UI structure parity with Planner/Tracker Labs, no ROS dependency."""
from html.parser import HTMLParser
from pathlib import Path
import unittest

LAB = Path(__file__).resolve().parents[2]
PLANNER = LAB / "planning" / "web"
INTEGRATION = LAB / "integration" / "web"


class HTMLNodes(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = []
        self.classes = []
        self.links = []
        self.inputs = {}
    def handle_starttag(self, tag, attrs):
        attr = dict(attrs)
        if "id" in attr:
            self.ids.append(attr["id"])
            if tag == "input":
                self.inputs[attr["id"]] = attr
        if "class" in attr:
            self.classes.extend(attr["class"].split())
        if tag == "a":
            self.links.append(attr.get("href"))


def nodes(path):
    doc = HTMLNodes()
    doc.feed(path.read_text(encoding="utf-8"))
    return doc


class IntegrationLayoutTests(unittest.TestCase):
    def test_court_and_four_placement_controls_match_planner(self):
        planner = nodes(PLANNER / "index.html")
        integration = nodes(INTEGRATION / "index.html")
        ids = (
            "courtMap", "courtSurface", "courtObstacles", "courtDraft",
            "court-pick", "court-coordinates", "pick-next",
            "robot-x", "robot-y", "robot-yaw",
            "goal-x", "goal-y", "goal-yaw",
            "obstacle-x", "obstacle-y", "box-size",
            "human-ax", "human-ay", "human-bx", "human-by", "human-speed",
            "obstacle-list",
        )
        for name in ids:
            with self.subTest(name=name):
                self.assertIn(name, planner.ids)
                self.assertIn(name, integration.ids)
        self.assertEqual(integration.inputs["box-size"]["type"], "range")
        self.assertEqual(integration.inputs["human-speed"]["type"], "range")
        self.assertEqual(len(integration.ids), len(set(integration.ids)))

    def test_diagnostics_and_footer_have_existing_lab_shape(self):
        page = nodes(INTEGRATION / "index.html")
        for name in (
            "run-diagnostics", "diagnostics-content", "planner-status-grid",
            "readiness", "performance-columns", "frequency-table",
            "lab-logs", "sc-actionbar", "actions", "action-status",
        ):
            self.assertIn(name, page.classes)
        for name in (
            "map-state", "costmap-state", "tf-state", "topic-rate-rows",
            "process-rows", "gpu-rows", "stack-log", "run-log",
            "gazebo-log", "rviz-log", "load-settings", "reset", "start",
            "run", "cancel", "stop", "gz-toggle", "rviz-toggle",
        ):
            self.assertIn(name, page.ids)
        self.assertTrue({"/", "/tracker", "/integration"}.issubset(page.links))

    def test_styles_use_shared_planner_layout_and_bar(self):
        main_css = (PLANNER / "style.css").read_text(encoding="utf-8")
        local_css = (INTEGRATION / "style.css").read_text(encoding="utf-8")
        html = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        self.assertIn(".planner-lab #scene-panel .scene-layout{grid-template-columns:", main_css)
        shared_css = (LAB.parents[2] / "tools/labs/shared/lab_components.css").read_text(encoding="utf-8")
        self.assertIn("body > footer.sc-actionbar {", shared_css)
        self.assertIn("height:64px!important", shared_css)
        self.assertIn("grid-template-rows:16px 14px", shared_css)
        self.assertNotIn(".actionbar", main_css)
        self.assertNotIn(".actionbar", local_css)
        self.assertIn('id="scene-panel"', html)
        self.assertNotIn("minmax(290px,.9fr)", local_css)
        self.assertIn('src="/lab-rtf.js"', html)


    def test_completion_tolerance_inputs_are_wired_to_yaml_and_scorecard(self):
        page = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        app = (INTEGRATION / "app.js").read_text(encoding="utf-8")
        for name in ("completion-position", "completion-heading", "steady-timeout"):
            self.assertIn('id="' + name + '"', page)
            self.assertIn("$('" + name + "')", app)
        self.assertIn('id="completion-summary"', page)
        self.assertIn('settings.completion_tolerance=', app)
        self.assertIn('syncCompletionSummary()', app)
        self.assertIn('settings.steady_state_timeout_s=', app)
        self.assertIn('Failed · steady state', app)


    def test_run_failure_source_and_reason_visible_everywhere(self):
        page = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        app = (INTEGRATION / "app.js").read_text(encoding="utf-8")
        for label in ('<th>Error by</th>', '<th>Reason</th>'):
            self.assertEqual(page.count(label), 2)
        for name in (
            "run-error-panel", "run-error-heading", "run-error-reason",
            "run-error-detail", "trace-failure-panel", "trace-error-source",
            "trace-error-reason", "trace-error-detail",
        ):
            self.assertIn('id="' + name + '"', page)
        self.assertIn("function failureInfo(entry)", app)
        self.assertIn("addFailureColumns(tr,entry)", app)
        self.assertIn("addFailureColumns(row,entry)", app)
        self.assertIn("entry.failure_source", app)
        self.assertIn("entry.failure_detail", app)
        self.assertIn("entry.follow_path_error_code", app)
        self.assertIn("showFailure('run-error-panel'", app)
        self.assertIn("showFailure('trace-failure-panel'", app)
        self.assertIn("td.colSpan=19", app)
        self.assertIn("td.colSpan=15", app)
        self.assertIn('colspan="19"', page)
        self.assertIn('colspan="15"', page)


    def test_velocity_command_and_ground_truth_inspector(self):
        page = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        app = (INTEGRATION / "app.js").read_text(encoding="utf-8")
        runner = (INTEGRATION.parent / "runner.py").read_text(encoding="utf-8")
        service = (INTEGRATION.parent / "service.py").read_text(encoding="utf-8")
        for element in ('trace-v', 'trace-w'):
            self.assertIn('id="' + element + '"', page)
            self.assertIn("drawVelocityPlot('" + element + "'", app)
        for key in ('actual_v', 'actual_w', 'cmd_v', 'cmd_w',
                    'smc_requested_v', 'smc_requested_w'):
            self.assertIn('"' + key + '"', runner)
        self.assertIn('velocity_series.json', runner)
        self.assertIn('velocity_series.json', service)
        self.assertIn('"velocity":velocity', service)
        self.assertIn('No velocity telemetry saved', app)

    def test_inspector_uses_shared_plotly_bundle(self):
        page = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        app = (INTEGRATION / "app.js").read_text(encoding="utf-8")
        style = (INTEGRATION / "style.css").read_text(encoding="utf-8")
        self.assertIn('/tracker/plotly-basic-3.1.0.min.js',page)
        for element in ('trace-map','trace-errors','trace-v','trace-w'):
            self.assertIn('id="' + element + '" class="trace-plot"',page)
        self.assertIn('window.Plotly.react',app)
        self.assertIn('scrollZoom:true',app)
        self.assertIn('inspectorLayout',app)
        self.assertIn('.trace-plot',style)

    def test_collision_monitor_and_rpp_switch_visible_even_on_failure(self):
        page=(INTEGRATION/"index.html").read_text(encoding="utf-8")
        app=(INTEGRATION/"app.js").read_text(encoding="utf-8")
        runner=(INTEGRATION.parent/"runner.py").read_text(encoding="utf-8")
        runtime=(INTEGRATION.parent/"runtime.py").read_text(encoding="utf-8")
        launch=(INTEGRATION.parent/"launch"/"integration.launch.py").read_text(encoding="utf-8")
        self.assertIn('id="rpp-collision-detection"',page)
        self.assertIn("settings.rpp_collision_detection",app)
        self.assertIn('id="perf-collisions"',page)
        self.assertEqual(page.count("<th>Collision</th>"),2)
        self.assertIn('id="trace-collision-meta"',page)
        self.assertIn("collisionLabel(entry)",app)
        self.assertIn("drawTraceMap(data)",app)
        self.assertIn('contact_events.json',runner)
        self.assertIn('self.record.update(self.collisions.summary())',runner)
        self.assertIn('on_contacts(self,msg)',runner)
        self.assertIn('gz-sim-contact-system',runtime)
        self.assertIn('integration_contacts_bridge',launch)

    def test_y2_controller_is_selectable_and_shares_tracker_tuning(self):
        page = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        app = (INTEGRATION / "app.js").read_text(encoding="utf-8")
        self.assertIn('<option value="SMC_EY_2ND">SMC-y2</option>',page)
        self.assertIn("profile[mode]",app)

    def test_goal_relative_integral_metrics_and_heading_phase_comparison(self):
        page = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        app = (INTEGRATION / "app.js").read_text(encoding="utf-8")
        for field in ("perf-final-pos","perf-final-heading"):
            self.assertIn('id="' + field + '"',page)
            self.assertIn("$('" + field + "')",app)
        for label in ("Goal pos RMSE (m)","Goal pos ISE (m²·s)",
                      "Goal yaw RMSE (°)","Goal yaw ISE (rad²·s)",
                      "Initial align (s)","Terminal align (s)"):
            self.assertIn(label,page)
        for metric in ("goal_position_rmse_m","goal_position_ise_m2s",
                       "goal_heading_rmse_rad","goal_heading_ise_rad2s",
                       "initial_heading_s","terminal_heading_s"):
            self.assertIn(metric,app)
        self.assertIn("fixed goal pose, not the path or carrot",page)
        for retired in ("Cross RMSE","Cross ISE"):
            self.assertNotIn(retired,page)
        self.assertIn("tracker-heading-modes",page)
        self.assertIn('id="trace-phase-meta"',page)
        self.assertIn("function describeHeadingStages(summary)",app)
        self.assertIn("summary?.smc_phase_durations_s",app)
        self.assertIn("/api/integration/tracker",app)
        self.assertIn("setInterval(refreshTrackerProfile,3000)",app)
        self.assertEqual(page.count("<th>Singularity</th>"),2)
        self.assertIn("function singularityLabel(entry)",app)
        self.assertIn("summary?.singularity_clamps",app)
        self.assertIn("summary?.singularity_crossings",app)


if __name__ == "__main__":
    unittest.main()
