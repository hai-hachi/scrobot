import unittest
from tools.labs.shared.process_metrics import ProcessSampler, classify, cpu_one_core
from tools.labs.shared.gpu_metrics import numeric


class MonitoringTests(unittest.TestCase):
    def test_cpu_normalization(self):
        self.assertEqual(cpu_one_core(0, 2, 0, 1), 200.0)
        self.assertIsNone(cpu_one_core(0, 1, 0, 0.01))

    def test_classification(self):
        self.assertEqual(classify([], "planner_server"), "Nav2 planner")
        self.assertEqual(classify([], "ekf_node"), "EKF localization")

    def test_missing_psutil(self):
        self.assertFalse(ProcessSampler().sample()["available"])

    def test_gpu_numeric(self):
        self.assertEqual(numeric("12.5"), 12.5)
        for value in ("N/A", "-1", "nan", None):
            self.assertIsNone(numeric(value))
