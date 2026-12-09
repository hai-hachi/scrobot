"""Integration Lab configuration and scorecard regression tests."""
import copy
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


if __name__ == "__main__":
    unittest.main()
