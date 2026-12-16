"""Integration Lab configuration and scorecard regression tests."""
import copy
import math
import tempfile
import unittest
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from integration.service import (
    DEFAULT, IntegrationService, validate_settings, scorecard, METRICS
)


class IntegrationTests(unittest.TestCase):
    def test_default_has_one_common_start_goal(self):
        value = validate_settings(copy.deepcopy(DEFAULT))
        self.assertEqual(set(value["cases"]), {"empty", "static", "dynamic"})
        self.assertEqual(value["controller_b"], "SMC_EX_2ND")
        self.assertNotEqual(value["start"]["x"], value["goal"]["x"])

    def test_rpp_collision_prediction_defaults_off_and_migrates(self):
        self.assertFalse(validate_settings(copy.deepcopy(DEFAULT))["rpp_collision_detection"])
        old=copy.deepcopy(DEFAULT)
        old.pop("rpp_collision_detection")
        self.assertFalse(validate_settings(old)["rpp_collision_detection"])
        enabled=copy.deepcopy(DEFAULT)
        enabled["rpp_collision_detection"]=True
        self.assertTrue(validate_settings(enabled)["rpp_collision_detection"])
        enabled["rpp_collision_detection"]="false"
        with self.assertRaises(ValueError):
            validate_settings(enabled)

    def test_completion_tolerance_defaults_and_validation(self):
        defaults=validate_settings(copy.deepcopy(DEFAULT))
        self.assertEqual(defaults["completion_tolerance"],
                         {"position_m":0.02,"heading_deg":1.0})
        updated=copy.deepcopy(DEFAULT)
        updated["completion_tolerance"]={"position_m":0.05,"heading_deg":2.5}
        self.assertEqual(validate_settings(updated)["completion_tolerance"],
                         {"position_m":0.05,"heading_deg":2.5})
        for bad in (0.0,-0.1,float("nan"),0.4):
            updated["completion_tolerance"]["position_m"]=bad
            with self.assertRaises(ValueError):
                validate_settings(updated)
        updated["completion_tolerance"]["position_m"]=0.02
        for bad in (0.0,-1.0,float("nan"),45.0):
            updated["completion_tolerance"]["heading_deg"]=bad
            with self.assertRaises(ValueError):
                validate_settings(updated)

    def test_old_yaml_without_tolerance_loads_with_defaults(self):
        with tempfile.TemporaryDirectory() as tmp:
            service=IntegrationService(
                settings_path=Path(tmp)/"integration.yaml",
                results_path=Path(tmp)/"results")
            old=copy.deepcopy(DEFAULT)
            old.pop("completion_tolerance")
            import yaml
            service.path.write_text(yaml.safe_dump({
                "schema_version":1,"lab":"nav2_integration","settings":old}))
            read=service.config()["settings"]
            self.assertEqual(read["completion_tolerance"],
                             {"position_m":0.02,"heading_deg":1.0})
            read["completion_tolerance"]={"position_m":0.04,"heading_deg":3.0}
            service.save(read)
            self.assertEqual(service.config()["settings"]["completion_tolerance"],
                             {"position_m":0.04,"heading_deg":3.0})

    def test_steady_state_timeout_defaults_validates_and_roundtrips(self):
        defaults=validate_settings(copy.deepcopy(DEFAULT))
        self.assertEqual(defaults["steady_state_timeout_s"],5.0)
        with tempfile.TemporaryDirectory() as tmp:
            service=IntegrationService(
                settings_path=Path(tmp)/"integration.yaml",
                results_path=Path(tmp)/"results")
            changed=copy.deepcopy(DEFAULT)
            changed["steady_state_timeout_s"]=9.5
            service.save(changed)
            self.assertEqual(service.config()["settings"]["steady_state_timeout_s"],9.5)
        for bad in (0,-1,0.5,61,True,float("nan"),float("inf"),"5"):
            bad_settings=copy.deepcopy(DEFAULT)
            bad_settings["steady_state_timeout_s"]=bad
            with self.assertRaises(ValueError):
                validate_settings(bad_settings)

    def test_previously_saved_yaml_without_steady_state_timeout_loads(self):
        old=copy.deepcopy(DEFAULT)
        old.pop("steady_state_timeout_s")
        self.assertEqual(validate_settings(old)["steady_state_timeout_s"],5.0)
        old.pop("completion_tolerance")
        checked=validate_settings(old)
        self.assertEqual(checked["steady_state_timeout_s"],5.0)
        self.assertEqual(checked["completion_tolerance"],
                         {"position_m":0.02,"heading_deg":1.0})

    def test_persist_all_three_cases(self):
        with tempfile.TemporaryDirectory() as tmp:
            service = IntegrationService(
                settings_path=Path(tmp)/"integration.yaml",
                results_path=Path(tmp)/"results")
            values = copy.deepcopy(DEFAULT)
            values["cases"]["static"].append({"kind":"box", "x":-1.0,"y":1.0,"size":0.55})
            values["cases"]["dynamic"].append({
                "kind":"human","point_a":{"x":-1.0,"y":-1.0},
                "point_b":{"x":-1.0,"y":1.0},"speed_mps":0.6,
            })
            service.save(values)
            self.assertEqual(service.config()["settings"],validate_settings(values))
            self.assertTrue(service.config()["saved"])

    def test_empty_case_rejects_obstacles(self):
        values = copy.deepcopy(DEFAULT)
        values["cases"]["empty"].append({"kind":"box","x":0.0,"y":1.0,"size":0.5})
        with self.assertRaises(ValueError):
            validate_settings(values)

    def test_dynamic_case_allows_boxes_and_cylinders(self):
        values = copy.deepcopy(DEFAULT)
        values["cases"]["dynamic"] = [
            {"kind":"box","x":-1.0,"y":1.0,"size":0.5},
            {"kind":"human","point_a":{"x":-1.0,"y":-1.0},
             "point_b":{"x":-1.0,"y":1.0},"speed_mps":0.6},
        ]
        self.assertEqual(len(validate_settings(values)["cases"]["dynamic"]),2)

    def test_disturbance_negative_torque_supported(self):
        values = copy.deepcopy(DEFAULT)
        values["disturbance"]["enabled"] = True
        values["disturbance"]["torque_nm"] = -2.0
        self.assertEqual(validate_settings(values)["disturbance"]["torque_nm"],-2.0)

    def test_pairwise_winners_ignore_failures_and_ties(self):
        base={"case":"static","planner":"NavFnAStar","run_key":"batch-1"}
        a={**base,"controller":"RPP","status":"success"}
        b={**base,"controller":"SMC","status":"success"}
        a.update({metric:2.0 for metric in METRICS})
        b.update({metric:1.0 for metric in METRICS})
        b["replans"]=a["replans"]
        result=scorecard([a,b])
        self.assertEqual(result["total_wins"]["SMC"],len(METRICS)-1)
        self.assertEqual(result["total_wins"]["RPP"],0)
        b["status"]="failure"
        result=scorecard([a,b])
        self.assertEqual(result["total_wins"],{"RPP":1,"SMC":0})
        self.assertEqual(result["groups"][0]["wins"]["RPP"],["status"])

    def test_success_beats_failure_before_partial_tracking_metrics(self):
        base={"case":"dynamic","planner":"ThetaStar","run_key":"batch-b"}
        success={**base,"controller":"RPP","status":"success",
                 **{key:2.0 for key in METRICS}}
        failed={**base,"controller":"SMC","status":"error",
                **{key:0.01 for key in METRICS}}
        result=scorecard([success,failed])
        self.assertEqual(result["total_wins"],{"RPP":1,"SMC":0})
        self.assertEqual(result["groups"][0]["wins"]["RPP"],["status"])

    def test_missing_runs_do_not_create_scores(self):
        self.assertEqual(scorecard([])["groups"], [])
        self.assertEqual(scorecard([])["total_wins"],{"RPP":0,"SMC":0})




class GoalConvergenceTests(unittest.TestCase):
    def test_acceptance_tolerance_only_overrides_goal_checker(self):
        from integration.runtime import configure_goal_convergence
        modes=("SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND")
        cfg={"controller_server":{"ros__parameters":{
            "goal_checker":{"xy_goal_tolerance":.12,
                            "yaw_goal_tolerance":.16,"stateful":True},
            "RPP":{"use_rotate_to_heading":False,
                   "allow_reversing":True,
                   "rotate_to_heading_angular_vel":1.35,
                   "min_approach_linear_velocity":.10},
            **{mode:{"heading_initial_enabled":True,
                      "heading_initial_gain":1.7,
                      "heading_terminal_enabled":False,
                      "heading_terminal_gain":2.3,
                      "heading_terminal_tolerance_rad":.16}
               for mode in modes},
        }}}
        before=copy.deepcopy(cfg["controller_server"]["ros__parameters"])
        configure_goal_convergence(cfg)
        values=cfg["controller_server"]["ros__parameters"]
        goal=values["goal_checker"]
        self.assertAlmostEqual(goal["xy_goal_tolerance"],.02)
        self.assertAlmostEqual(goal["yaw_goal_tolerance"],math.radians(1.))
        self.assertFalse(goal["stateful"])
        # Tracker values, including disabled terminal heading mode, win.
        for mode in ("RPP",)+modes:
            self.assertEqual(values[mode],before[mode])
        configure_goal_convergence(cfg,{"position_m":.05,"heading_deg":4.})
        self.assertAlmostEqual(goal["xy_goal_tolerance"],.05)
        self.assertAlmostEqual(goal["yaw_goal_tolerance"],math.radians(4.))
        for mode in ("RPP",)+modes:
            self.assertEqual(values[mode],before[mode])

if __name__ == "__main__":
    unittest.main()
