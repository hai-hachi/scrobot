"""Headless Camera Lab contracts; no ROS, Gazebo, CUDA or display required."""
from __future__ import annotations
from pathlib import Path
from unittest import TestCase, mock
from xml.etree import ElementTree as ET
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[4]
LAB=ROOT/"tools/labs/camera_lab"
sys.path.insert(0,str(LAB))
import modes
from camera_lab.backend import runtime as server
from camera_lab.backend import http_api as camera_http
from camera_lab import server as server_entry


class CameraLabTests(TestCase):
    def test_d435i_usb3_catalog_matches_selected_mode_rules(self):
        self.assertEqual(len(modes.COLOR),9)
        self.assertEqual(len(modes.DEPTH),6)
        self.assertEqual(modes.COLOR["1920x1080"],(6,15,30))
        self.assertEqual(modes.COLOR["320x180"],(6,30,60))
        self.assertEqual(modes.DEPTH["848x480"],(6,15,30,60,90))
        self.assertEqual(modes.DEFAULT,{"color":"1280x720","color_fps":15,
                                        "depth":"848x480","depth_fps":15,
                                        "depth_enabled":True})
        for bad in (
            {**modes.DEFAULT,"color_fps":60},
            {**modes.DEFAULT,"depth_fps":120},
            {**modes.DEFAULT,"color":"1024x768"},
            {**modes.DEFAULT,"depth_enabled":"false"},
            {**modes.DEFAULT,"extra":True},
        ):
            with self.assertRaises(ValueError):
                modes.validate(bad)

    def test_camera_runtime_always_enables_depth_even_for_legacy_yaml(self):
        disabled = {**modes.DEFAULT, "depth_enabled": False}
        normalized = server.validate_camera_settings(disabled)
        self.assertTrue(normalized["depth_enabled"])
        self.assertEqual(normalized["color"], disabled["color"])
        self.assertEqual(normalized["depth"], disabled["depth"])
        self.assertTrue(modes.validate(normalized)["depth_enabled"])

    def test_expected_uncompressed_ros_bytes_not_usb_bytes(self):
        predicted=modes.expected_mb_s(modes.DEFAULT)
        self.assertAlmostEqual(predicted["rgb"],41.472)
        self.assertAlmostEqual(predicted["depth"],24.422,places=3)
        self.assertAlmostEqual(predicted["total"],65.894,places=3)
        off={**modes.DEFAULT,"depth_enabled":False}
        self.assertEqual(modes.expected_mb_s(off)["depth"],0)

    def test_minimal_sensor_world_and_scene(self):
        with tempfile.TemporaryDirectory() as tmp:
            output=Path(tmp)/"world.sdf"
            modes.world(modes.DEFAULT,output)
            root=ET.parse(output).getroot()
            sensors=root.findall(".//sensor")
            self.assertEqual(len(sensors),2)
            rgb,depth=sensors
            self.assertEqual(rgb.get("name"),"color")
            self.assertEqual(depth.get("name"),"depth")
            self.assertEqual(rgb.findtext("update_rate"),"15")
            self.assertEqual(depth.findtext("camera/image/width"),"848")
            self.assertEqual(rgb.findtext("camera/image/height"),"720")
            self.assertIsNotNone(root.find(".//plugin[@filename='gz-sim-sensors-system']"))
            self.assertEqual(len(root.findall(".//model")),3)
            modes.world({**modes.DEFAULT,"depth_enabled":False},output)
            sensors=ET.parse(output).getroot().findall(".//sensor")
            self.assertEqual(len(sensors),1)
            modes.world({"color":"1920x1080","color_fps":30,
                         "depth":"424x240","depth_fps":90,
                         "depth_enabled":True},output)
            sensors=ET.parse(output).getroot().findall(".//sensor")
            self.assertEqual(sensors[0].findtext("camera/image/width"),"1920")
            self.assertEqual(sensors[0].findtext("update_rate"),"30")
            self.assertEqual(sensors[1].findtext("update_rate"),"90")

    def test_process_cpu_snapshot(self):
        cpu,rss=server.usage(os.getpid())
        self.assertGreaterEqual(cpu,0)
        self.assertGreaterEqual(rss,0)
        self.assertIn(os.getpid(),server.proc_tree(os.getpid()))

    def test_server_uses_only_camera_and_image_bridge(self):
        lab=server.Lab()
        try:
            args=[]
            with mock.patch.object(lab,"launch",side_effect=lambda name,cmd:args.append((name,cmd))):
                lab.start(dict(modes.DEFAULT))
            self.assertEqual([name for name,_ in args],["gazebo","image_bridge","monitor"])
            self.assertEqual(args[0][1][:5],["gz","sim","-r","-s","-v"])
            self.assertIn("ros_gz_image",args[1][1])
            self.assertNotIn("apriltag",str(args).lower())
            self.assertNotIn("yolo",str(args).lower())
            self.assertNotIn("perception_labs",str(args))
        finally:
            lab.stop()


    def test_restart_refuses_to_launch_when_previous_gazebo_group_survives(self):
        lab=server.Lab()
        stale=mock.Mock(pid=91001)
        log=mock.Mock()
        lab.procs["gazebo"]=stale
        lab.logs["gazebo"]=log
        with (
            mock.patch.object(server,"stop_process",return_value=False),
            mock.patch.object(lab,"launch") as launch,
        ):
            with self.assertRaisesRegex(RuntimeError,"gazebo.*91001"):
                lab.start(dict(modes.DEFAULT))
            launch.assert_not_called()
        self.assertIs(lab.procs["gazebo"],stale)
        self.assertIs(lab.logs["gazebo"],log)
        log.close.assert_not_called()

    def test_yaml_publication_only_from_saved_lab_yaml(self):
        lab=server.Lab()
        lab.phase="streaming"
        record={
            "color":{"frames":40,"resolution":[1280,720],
                     "wall_fps":15,"sim_fps":15},
            "depth":{"frames":40,"resolution":[848,480],
                     "wall_fps":15,"sim_fps":15},
        }
        try:
            with tempfile.TemporaryDirectory() as tmp:
                production=Path(tmp)/"camera_calibration.yaml"
                production.write_text("old camera calibration")
                with mock.patch.object(server,"PUBLISHED",production),\
                     mock.patch.object(server,"RESULTS",Path(tmp)),\
                     mock.patch.object(server,"read_lab_yaml",
                                       return_value=dict(modes.DEFAULT)):
                    result=lab.publish()
                    self.assertTrue(result["changed"])
                    self.assertEqual(Path(result["backup"]).read_text(),"old camera calibration")
                    self.assertIn("schema_version: 1",production.read_text())
                    self.assertIn("width: 1280",production.read_text())
                    self.assertIn("enabled: true",production.read_text())
                    with mock.patch.object(server,"read_lab_yaml",
                                           return_value=None):
                        with self.assertRaisesRegex(ValueError,"Save Camera Lab YAML"):
                            lab.publish()
        finally:
            lab.stop()

    def test_static_browser_and_shell(self):
        html=(LAB/"index.html").read_text()
        for control in ("color","depth","color_fps","depth_fps",
                        "start","restart","stop",
                        "save","saveCameraYaml","loadCameraYaml","publish",
                        "rgbRate","depthRate","totalRate","processes"):
            self.assertIn(f'id="{control}"',html)
        self.assertNotIn('id="depth_enabled"',html)
        self.assertIn("depth_enabled:true",html)
        self.assertIn('id="courtmap"',html)
        self.assertIn('<script src="/court-map.js"></script>',html)
        self.assertIn('<script src="/plotly-basic.js"></script>',html)
        self.assertIn('<script src="/plotly-theme.js"></script>',html)
        self.assertIn("async function scStatusRequest(url,options={})",html)
        self.assertIn('reportCameraBackendConnection(response.ok?"connected":"http-error"',html)
        self.assertIn('reportCameraBackendConnection("transport-error"',html)
        api=(LAB/"backend/http_api.py").read_text()
        self.assertIn('elif route == "/plotly-basic.js"',api)
        self.assertIn('elif route == "/plotly-theme.js"',api)
        self.assertIn('repeat(8,minmax(0,1fr))',html)
        self.assertIn('sc-description">Save YAML to store both the Camera and AprilTags configurations.',html)
        self.assertIn('sc-description">Scene lighting is pulled from Lighting Lab YAML at startup.',html)
        self.assertIn('sc-description">AprilTags uses the camera settings selected here.',html)
        self.assertIn('function syncSimulationActions()',html)
        self.assertIn('$("start").disabled=busy||running',html)
        self.assertNotIn('id="startTag"',html)
        self.assertIn('const result=await request("/api/tag/start",{camera:form(),tag:tagForm()});',html)
        self.assertIn('function applyCameraSettings(settings)',html)
        self.assertIn('window.SCCourtMap.drawSurface($("courtSurface")',html)
        self.assertIn('window.SCCourtMap.drawPoseMarker(',html)
        self.assertNotIn('id="cameraTab"',html)
        self.assertNotIn('id="tagTab"',html)
        self.assertNotIn("Perception Labs v3",html)

        api=(LAB/"backend/http_api.py").read_text()
        self.assertIn('elif route == "/court-map.js":',api)
        self.assertIn("COURT_MAP_JS.read_bytes()",api)
        subprocess.run(["bash","-n",str(LAB/"start.sh")],check=True)
        if shutil.which("node"):
            script=html.split("<script>",1)[1].split("</script>",1)[0]
            with tempfile.TemporaryDirectory() as tmp:
                path=Path(tmp)/"lab.js"
                path.write_text(script)
                subprocess.run(["node","--check",str(path)],check=True)


    def test_server_uses_canonical_http_handler_and_asset_paths(self):
        # The server must not import the legacy module's path-relative copy.
        self.assertIs(server_entry.Handler, camera_http.Handler)
        self.assertEqual(camera_http.HERE.resolve(), LAB.resolve())
        self.assertTrue((camera_http.HERE / "index.html").is_file())
        self.assertTrue(camera_http.COURT_MAP_JS.is_file())


if __name__=="__main__":
    unittest.main()
