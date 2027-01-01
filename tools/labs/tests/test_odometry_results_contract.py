"""Odometry results and batch-manager state contract."""
from __future__ import annotations

import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
LABS = ["lighting_lab", "camera_lab", "mobility_lab", "odometry_lab",
        "yolo_lab", "mesh_lab", "nav2_lab", "performance_lab"]
HTML = {
    "lighting_lab": ROOT / "tools/labs/lighting_lab/index.html",
    "camera_lab": ROOT / "tools/labs/camera_lab/index.html",
    "mobility_lab": ROOT / "tools/labs/mobility_lab/index.html",
    "odometry_lab": ROOT / "tools/labs/odometry_lab/index.html",
    "yolo_lab": ROOT / "tools/labs/yolo_lab/index.html",
    "mesh_lab": ROOT / "tools/labs/mesh_lab/index.html",
    "nav2_lab": ROOT / "tools/labs/nav2_lab/planning/web/index.html",
    "performance_lab": ROOT / "tools/labs/performance_lab/web/index.html",
}
STRUCTURAL_HTML = (
    ROOT / "tools/labs/lighting_lab/web/index.html",
    ROOT / "tools/labs/camera_lab/web/index.html",
    ROOT / "tools/labs/mobility_lab/web/index.html",
    ROOT / "tools/labs/odometry_lab/web/dashboard.html",
    ROOT / "tools/labs/yolo_lab/web/index.html",
    ROOT / "tools/labs/mesh_lab/web/index.html",
    ROOT / "tools/labs/nav2_lab/planning/web/index.html",
    ROOT / "tools/labs/nav2_lab/tracking/web/index.html",
    ROOT / "tools/labs/nav2_lab/integration/web/index.html",
    ROOT / "tools/labs/mission_lab/web/index.html",
    ROOT / "tools/labs/performance_lab/web/index.html",
    ROOT / "tools/labs/lab_hub/web/index.html",
)

SERVERS = {
    "nav2_lab": ROOT / "tools/labs/nav2_lab/planning/web_server.py",
    **{name: ROOT / f"tools/labs/{name}/server.py" for name in LABS if name != "nav2_lab"},
}


class OdometryResultsContractTests(unittest.TestCase):
    def test_odometry_results_state_is_shared_through_batch_manager_api(self):
        dashboard = (ROOT / "tools/labs/odometry_lab/web/dashboard.html").read_text(encoding="utf-8")
        main_script = dashboard.split('<script id="odo-pipeline-batch-manager">', 1)[0]
        batch_script = dashboard.split('<script id="odo-pipeline-batch-manager">', 1)[1]

        # The main dashboard and the batch-manager IIFE have separate scopes.
        # Keep the results-request flag private and expose an explicit accessor.
        self.assertNotIn("resultsRequested", main_script)
        self.assertIn("isResultsRequested:()=>resultsRequested", batch_script)
        self.assertIn(
            "window.SCROBOTODOMETRYBatch?.isResultsRequested?.()===true",
            main_script,
        )
        self.assertIn("resultsRevision:()=>loadedResultsRevision", batch_script)
        self.assertIn("document.addEventListener('click',event=>", batch_script)
        self.assertIn("event.target?.closest?.('#sc-odometry-experiment-tab')", batch_script)
        self.assertIn(
            "resultsRevision:window.SCROBOTODOMETRYBatch?.resultsRevision?.()??-1",
            main_script,
        )
        self.assertIn('renderTrajectoryPlot({...s.trajectory,reference,configurations:matchingConfigurations})', main_script)
        for plot_id in (
            '"metric-position"',
            '"metric-yaw"',
            '"metric-linear-velocity"',
            '"metric-angular-velocity"',
        ):
            self.assertIn(plot_id, main_script)


if __name__ == "__main__":
    unittest.main()
