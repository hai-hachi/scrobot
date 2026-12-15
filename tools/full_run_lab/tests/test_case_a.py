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
if __name__ == "__main__":
    unittest.main()
