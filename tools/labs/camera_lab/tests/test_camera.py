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

    def test_camera_environment_bounds_both_gazebo_transport_queues(self):
        lab=server.Lab()
        with mock.patch.object(
            server,"lab_python_environment",
            side_effect=lambda _root, overrides: {"BASE":"1", **overrides}):
            env=lab.environment()
        self.assertEqual(env["GZ_TRANSPORT_RCVHWM"],"8")
        self.assertEqual(env["GZ_TRANSPORT_SNDHWM"],"8")
        self.assertEqual(env["BASE"],"1")

    def test_stale_camera_process_discovery_is_partition_and_command_scoped(self):
        with tempfile.TemporaryDirectory() as td:
            proc_root=Path(td)
            world=str((server.RESULTS/"world.sdf").resolve())

            def add_process(pid,pgid,args,partition=None):
                entry=proc_root/str(pid)
                entry.mkdir()
                (entry/"stat").write_text(
                    f"{pid} (test-process) S 1 {pgid} {pgid} 0 0")
                (entry/"cmdline").write_bytes(
                    b"\0".join(part.encode() for part in args)+b"\0")
                values=[
                    "ROS_DOMAIN_ID=82",
                    "GZ_PARTITION="+(
                        partition or f"scrobot_camera_lab_{os.getuid()}_82"),
                ]
                (entry/"environ").write_bytes(
                    b"\0".join(value.encode() for value in values)+b"\0")

            add_process(5001,5001,["gz","sim","-r","-s",world])
            add_process(5002,5001,[
                "/opt/ros/jazzy/lib/ros_gz_image/image_bridge",
                "/camera_lab/color"])
            add_process(
                5003,5003,["gz","sim","-r","-s",world],
                partition="scrobot_other_lab_1000_82")
            add_process(
                5004,5004,["python3","unrelated_node.py"])
            add_process(
                5005,5001,["/usr/bin/python3",
                           str((server.HERE / "gazebo_pose_worker.py").resolve())])

            self.assertEqual(
                server.find_camera_process_groups(proc_root),
                {5001:[5001,5002,5005]},
            )

    def test_stop_recovers_stale_camera_process_groups_without_popen_handles(self):
        with tempfile.TemporaryDirectory() as td:
            with mock.patch.object(server,"RESULTS",Path(td)):
                lab=server.Lab()
                groups={91002:[91002,91003],91001:[91001]}
                with (
                    mock.patch.object(server,"find_camera_process_groups",
                                      return_value=groups),
                    mock.patch.object(server,"stop_process_group",
                                      return_value=True) as stop_group,
                ):
                    lab.stop()
                self.assertEqual(
                    stop_group.call_args_list,
                    [mock.call(91002,timeouts=(2,2,1)),
                     mock.call(91001,timeouts=(2,2,1))],
                )

    def test_stop_refuses_to_start_when_stale_camera_group_survives(self):
        with tempfile.TemporaryDirectory() as td:
            with mock.patch.object(server,"RESULTS",Path(td)):
                lab=server.Lab()
                with (
                    mock.patch.object(
                        server,"find_camera_process_groups",
                        return_value={92001:[92001]}),
                    mock.patch.object(server,"stop_process_group",
                                      return_value=False),
                    mock.patch.object(lab,"launch") as launch,
                ):
                    with self.assertRaisesRegex(RuntimeError,"PGID 92001"):
                        lab.start(dict(modes.DEFAULT))
                    launch.assert_not_called()


    def test_status_fault_stops_surviving_camera_pipeline_processes(self):
        lab = server.Lab()
        class Process:
            def __init__(self, alive):
                self.alive = alive
            def poll(self):
                return None if self.alive else 1

        lab.mode = "apriltags"
        lab.phase = "streaming"
        lab.procs = {
            "gazebo": Process(True),
            "image_bridge": Process(True),
            "info_bridge": Process(False),
            "monitor": Process(True),
            "tag_monitor": Process(True),
            "detector": Process(True),
        }
        def stop_owned_runtime():
            lab.procs.clear()
            lab.phase = "stopped"

        class DeferredThread:
            def __init__(self, target, args, **kwargs):
                self.target = target
                self.args = args
                self.started = False
                self.finished = False

            def start(self):
                self.started = True

            def join(self, timeout=None):
                if self.started and not self.finished:
                    self.finished = True
                    self.target(*self.args)

            def is_alive(self):
                return self.started and not self.finished

        with (
            mock.patch.object(lab, "stop", side_effect=stop_owned_runtime) as stop,
            mock.patch.object(server.threading, "Thread", DeferredThread),
            mock.patch.object(lab, "monitor", return_value={}),
            mock.patch.object(lab, "tag_status", return_value={}),
            mock.patch.object(lab, "resources", return_value={}),
            mock.patch.object(server, "runtime_status", return_value={}),
        ):
            status = lab.status()
            self.assertEqual(status["phase"], "failed")
            self.assertIn("info_bridge", status["error"])
            self.assertTrue(lab._cleanup_thread.is_alive())
            self.assertFalse(stop.called)
            lab._cleanup_thread.join(timeout=1.0)

        stop.assert_called_once()
        # Cleanup completed, but retain the failed phase/reason for diagnostics.
        self.assertEqual(lab.phase, "failed")
        self.assertEqual(lab.procs, {})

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
        html=(LAB/"web"/"index.html").read_text()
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
        self.assertIn('WEB_PAGE = HERE / "web" / "index.html"',api)
        self.assertIn('read_web_asset(WEB_PAGE)',api)
        self.assertIn('repeat(4,minmax(0,1fr))',html)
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
        shell=(LAB/"start.sh").read_text()
        self.assertIn('SCROBOT_WS:-$(cd -- "$DIR/../../.." && pwd)',shell)
        if shutil.which("node"):
            script=html.split("<script>",1)[1].split("</script>",1)[0]
            with tempfile.TemporaryDirectory() as tmp:
                path=Path(tmp)/"lab.js"
                path.write_text(script)
                subprocess.run(["node","--check",str(path)],check=True)


    def test_lab_startup_survives_yaml_import_failure_and_status_uses_cache(self):
        with (
            mock.patch.object(server, "read_lab_yaml",
                              side_effect=ImportError("synthetic PyYAML import failure")),
            mock.patch.object(server, "lighting_calibration",
                              side_effect=ImportError("synthetic PyYAML import failure")),
        ):
            lab = server.Lab()
        self.assertIn("camera", lab.config_errors)
        self.assertIn("apriltags", lab.config_errors)
        self.assertIn("lighting", lab.config_errors)
        self.assertEqual(lab.settings, server.validate_camera_settings(dict(modes.DEFAULT)))

        # The snapshot was primed during Lab construction. Unchanged source
        # files must not trigger another YAML import during routine polling.
        with (
            mock.patch.object(server, "read_lab_yaml",
                              side_effect=AssertionError("status reparsed YAML")),
            mock.patch.object(server, "lighting_calibration",
                              side_effect=AssertionError("status reparsed Lighting YAML")),
        ):
            snapshot = lab._configuration_snapshot()
        self.assertIn("errors", snapshot)
        self.assertIn("camera", snapshot["errors"])

    def test_server_uses_canonical_http_handler_and_asset_paths(self):
        # The server must not import the legacy module's path-relative copy.
        self.assertIs(server_entry.Handler, camera_http.Handler)
        self.assertEqual(camera_http.HERE.resolve(), LAB.resolve())
        self.assertTrue(camera_http.WEB_PAGE.is_file())
        self.assertEqual(camera_http.WEB_PAGE, LAB / "web" / "index.html")
        self.assertTrue(camera_http.COURT_MAP_JS.is_file())
        api = (LAB / "backend" / "http_api.py").read_text()
        modes_route = api.split('elif route == "/api/modes":', 1)[1].split("elif route ==", 1)[0]
        self.assertNotIn("read_lab_yaml(", modes_route)
        self.assertIn('snapshot = lab._configuration_snapshot()', modes_route)
        self.assertIn('"config_errors": dict(snapshot["errors"])', modes_route)
        self.assertIn('snapshot["camera"] or lab.settings', modes_route)
        self.assertIn('snapshot["apriltags"] or lab.tag', modes_route)


if __name__=="__main__":
    unittest.main()
