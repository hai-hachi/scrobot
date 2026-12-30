"""Headless API/geometry contracts for the new AprilTags Lab.

No Gazebo runtime, ROS messages, OpenCV or AprilTag detector required here.
A live simulator verification is still necessary after these offline tests.
"""
from __future__ import annotations

from pathlib import Path
from html.parser import HTMLParser
from unittest import TestCase, mock
from xml.etree import ElementTree as ET
import math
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
import tag_math as geom
import tags_scene


class TagLabTests(TestCase):
    def test_tag_geometry_does_not_overlap_on_each_pole(self):
        for size in (.04,.10,.15,.20,.25):
            r=geom.mount_radius(size)
            self.assertGreaterEqual(geom.plate_separation_margin(size,r),.0099)
            self.assertGreater(r,geom.POLE_RADIUS)
            cfg={**geom.TAG_DEFAULT,"size":size}
            for a,b in ((0,2),(1,3)):
                pose_a,pose_b=geom.tag_pose(a,cfg),geom.tag_pose(b,cfg)
                self.assertGreater(math.dist(
                    (pose_a["x"],pose_a["y"]),
                    (pose_b["x"],pose_b["y"])),0)
                self.assertEqual(pose_a["z"],pose_b["z"])

    def test_head_on_and_heading_rotate_at_fixed_location(self):
        cfg=geom.validate(dict(geom.TAG_DEFAULT))
        for tag_id in range(4):
            p=geom.head_on_pose(tag_id,2.0,cfg)
            q=geom.head_on_pose(tag_id,2.0,cfg,40)
            self.assertEqual((p["robot_x"],p["robot_y"]),
                             (q["robot_x"],q["robot_y"]))
            local={**cfg,**p,"tag_id":tag_id}
            translation=geom.expected_translation(local)
            self.assertGreater(translation[2],0)
            self.assertAlmostEqual(math.hypot(
                p["robot_x"]-geom.tag_pose(tag_id,cfg)["x"],
                p["robot_y"]-geom.tag_pose(tag_id,cfg)["y"]),2.0,delta=.0001)
            self.assertNotEqual(p["robot_yaw"],q["robot_yaw"])

    def test_lighting_lab_clearance_and_published_venue_bounds(self):
        venue=geom.venue_bounds()
        self.assertEqual(venue["clearance_x"],2.8)
        self.assertEqual(venue["clearance_y"],2.4)
        self.assertAlmostEqual(venue["floor_x"],21.0)
        self.assertAlmostEqual(venue["floor_y"],12.0)
        self.assertAlmostEqual(venue["limit_x"],10.2)
        self.assertAlmostEqual(venue["limit_y"],5.7)
        self.assertTrue(venue["lighting_config_matches_published_floor"])
        cfg=dict(geom.TAG_DEFAULT)
        cfg.update({"robot_x":9.8,"robot_y":5.4})
        self.assertEqual(geom.validate(cfg)["robot_x"],9.8)
        with self.assertRaisesRegex(ValueError,"robot_x"):
            geom.validate({**cfg,"robot_x":10.3})
        with self.assertRaisesRegex(ValueError,"robot_y"):
            geom.validate({**cfg,"robot_y":5.9})

    def test_production_localization_and_approach_settings_validate_and_migrate(self):
        production_keys = {
            "max_tag_distance", "relocalization_max_distance",
            "max_detection_distance", "default_target_distance",
        }
        old_saved = {
            key: value for key, value in geom.TAG_DEFAULT.items()
            if key not in production_keys
        }
        migrated = geom.validate(old_saved)
        self.assertEqual(migrated["max_tag_distance"], 10.0)
        self.assertEqual(migrated["relocalization_max_distance"], 10.0)
        self.assertEqual(migrated["max_detection_distance"], 10.0)
        self.assertEqual(migrated["default_target_distance"], 0.90)

        configured = geom.validate({
            **geom.TAG_DEFAULT,
            "max_tag_distance": 16.0,
            "relocalization_max_distance": 9.0,
            "max_detection_distance": 8.0,
            "default_target_distance": 1.25,
        })
        self.assertEqual(configured["max_tag_distance"], 16.0)
        self.assertEqual(configured["relocalization_max_distance"], 9.0)
        self.assertEqual(configured["max_detection_distance"], 8.0)
        self.assertEqual(configured["default_target_distance"], 1.25)

        with self.assertRaisesRegex(ValueError, "cannot exceed"):
            geom.validate({
                **geom.TAG_DEFAULT,
                "max_tag_distance": 8.0,
                "relocalization_max_distance": 9.0,
            })
        with self.assertRaisesRegex(ValueError, "cannot exceed"):
            geom.validate({
                **geom.TAG_DEFAULT,
                "max_detection_distance": 0.8,
                "default_target_distance": 0.9,
            })
        with self.assertRaisesRegex(ValueError, "max_tag_distance"):
            geom.validate({**geom.TAG_DEFAULT, "max_tag_distance": 20.1})

    def test_use_real_image_frame_for_tag_tf_and_preserve_frame_safety(self):
        self.assertTrue(geom.optical_frame_matches(
            "color_optical_frame","color_optical_frame"))
        self.assertTrue(geom.optical_frame_matches(
            "/color_optical_frame","color_optical_frame"))
        self.assertFalse(geom.optical_frame_matches(
            "camera_color_optical_frame","color_optical_frame"))
        self.assertFalse(geom.optical_frame_matches(
            "map","color_optical_frame"))
        self.assertFalse(geom.optical_frame_matches(
            "color_optical_frame",None))
        script=(LAB/"tag_monitor.py").read_text()
        self.assertIn("optical_frame_matches(",script)
        self.assertIn("self.last_image_frame",script)
        self.assertNotIn(
            'tf.header.frame_id.lstrip("/") != "camera_color_optical_frame"',
            script)

    def test_ground_truth_zero_error_and_no_fabricated_detection(self):
        cfg=geom.validate(dict(geom.TAG_DEFAULT))
        pose=geom.head_on_pose(0,2,cfg)
        cfg.update(pose)
        gt=geom.expected_translation(cfg)
        metrics=geom.comparison(cfg,gt)
        self.assertAlmostEqual(metrics["position_error_m"],0,places=9)
        self.assertAlmostEqual(metrics["range_error_m"],0,places=9)
        self.assertAlmostEqual(metrics["bearing_error_deg"],0,places=9)
        wrong=(gt[0]+.1,gt[1],gt[2])
        self.assertAlmostEqual(geom.comparison(cfg,wrong)["position_error_m"],.1)
        self.assertIsNone(geom.comparison(cfg,(math.nan,1,2)))

    def test_detected_tag_transform_recovers_world_planar_robot_pose(self):
        for tag_id in range(4):
            for yaw in (-165.0, -47.0, 0.0, 89.0, 173.0):
                cfg = geom.validate({**geom.TAG_DEFAULT, "tag_id": tag_id,
                                     "robot_x": .7, "robot_y": -1.1,
                                     "robot_yaw": yaw})
                detection = geom.expected_detection_pose(cfg)
                expected = geom.expected_translation(cfg)
                for actual, reference in zip(detection["translation"], expected):
                    self.assertAlmostEqual(actual, reference, places=7)
                estimate = geom.estimate_robot_pose(
                    cfg, detection["translation"], detection["quaternion"])
                self.assertAlmostEqual(estimate["x"], cfg["robot_x"], places=7)
                self.assertAlmostEqual(estimate["y"], cfg["robot_y"], places=7)
                self.assertAlmostEqual(
                    (estimate["yaw"] - yaw + 180) % 360 - 180, 0, places=7)

    def test_all_visible_tags_fuse_into_one_same_frame_robot_pose(self):
        expected = {"x": 0.7, "y": -1.1, "yaw": 179.0}
        estimates = []
        for tag_id in range(4):
            cfg = geom.validate({
                **geom.TAG_DEFAULT, "tag_id": tag_id,
                "robot_x": expected["x"], "robot_y": expected["y"],
                "robot_yaw": expected["yaw"],
            })
            detection = geom.expected_detection_pose(cfg)
            estimates.append(geom.estimate_robot_pose(
                cfg, detection["translation"], detection["quaternion"]))
        fused = geom.combine_robot_pose_estimates(estimates)
        self.assertAlmostEqual(fused["x"], expected["x"], places=7)
        self.assertAlmostEqual(fused["y"], expected["y"], places=7)
        self.assertAlmostEqual(
            (fused["yaw"] - expected["yaw"] + 180) % 360 - 180, 0, places=7)

    def test_multi_tag_heading_fusion_uses_circular_mean(self):
        fused = geom.combine_robot_pose_estimates([
            {"x": 0.0, "y": 2.0, "yaw": 179.0},
            {"x": 0.1, "y": 2.1, "yaw": -179.0},
        ])
        self.assertAlmostEqual(fused["x"], 0.05)
        self.assertAlmostEqual(fused["y"], 2.05)
        self.assertAlmostEqual(abs(fused["yaw"]), 180.0, places=7)

    def test_multi_tag_fusion_rejects_a_single_pose_outlier(self):
        fused = geom.combine_robot_pose_estimates([
            {"x": 0.00, "y": 1.00, "yaw": 20.0},
            {"x": 0.02, "y": 1.01, "yaw": 20.5},
            {"x": -0.01, "y": 0.99, "yaw": 19.5},
            {"x": 1.50, "y": -0.5, "yaw": -100.0},
        ])
        self.assertAlmostEqual(fused["x"], 0.0033333333, places=6)
        self.assertAlmostEqual(fused["y"], 1.0, places=6)
        self.assertAlmostEqual(fused["yaw"], 20.0, places=6)

    def test_multi_tag_fusion_uses_detection_quality_weights(self):
        fused = geom.combine_robot_pose_estimates(
            [
                {"x": 0.0, "y": 0.0, "yaw": 0.0},
                {"x": 0.1, "y": 0.0, "yaw": 0.0},
            ],
            weights=[9.0, 1.0],
        )
        self.assertAlmostEqual(fused["x"], 0.01, places=7)

    def test_pose_sample_window_keeps_only_last_five_seconds(self):
        samples = [
            {"seq": 1, "_sample_monotonic": 6.99},
            {"seq": 2, "_sample_monotonic": 7.00},
            {"seq": 3, "_sample_monotonic": 9.50},
            {"seq": 4, "_sample_monotonic": 12.00},
            {"seq": 5, "_sample_monotonic": 12.01},
        ]
        recent = geom.recent_robot_pose_samples(samples, 12.0, window_s=5.0)
        self.assertEqual([sample["seq"] for sample in recent], [2, 3, 4])

    def test_pose_sample_window_rejects_invalid_and_future_timestamps(self):
        samples = [
            {"seq": 1, "_sample_monotonic": "bad"},
            {"seq": 2},
            {"seq": 3, "_sample_monotonic": math.nan},
            {"seq": 4, "_sample_monotonic": 10.1},
        ]
        self.assertEqual(
            geom.recent_robot_pose_samples(samples, 10.0, window_s=5.0), []
        )

    def test_manual_pose_service_does_not_block_status_lock(self):
        lab = server.Lab()
        lab.mode = "apriltags"
        entered = server.threading.Event()
        release = server.threading.Event()
        failures = []

        def slow_pose(_tag):
            entered.set()
            if not release.wait(3.0):
                raise TimeoutError("test pose request was not released")
            return {"verified": True}

        def move():
            try:
                lab.place_robot({
                    "robot_x": 1.0, "robot_y": 1.5,
                    "robot_yaw": 90.0, "tag_id": 0,
                })
            except Exception as exc:
                failures.append(exc)

        with (
            mock.patch.object(lab, "gz_set_robot_pose", side_effect=slow_pose),
            mock.patch.object(lab, "write_tag_control"),
        ):
            worker = server.threading.Thread(target=move, daemon=True)
            worker.start()
            self.assertTrue(entered.wait(1.0))
            # This would block if place_robot held Lab.lock while waiting on Gazebo.
            snapshot = lab.status()
            self.assertIn("runtime_contract", snapshot)
            release.set()
            worker.join(1.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(failures, [])

    def test_stale_or_cancelled_sweep_cannot_move_current_gazebo_world(self):
        lab = server.Lab()
        lab.mode = "apriltags"
        lab.phase = "streaming"
        lab.sweep_id = 7
        gazebo = mock.Mock()
        gazebo.poll.return_value = None
        lab.procs["gazebo"] = gazebo
        pose = {"robot_x": 1.0, "robot_y": 2.0,
                "robot_yaw": 30.0, "tag_id": 0}
        cancelled = server.threading.Event()

        with mock.patch.object(lab, "gz_set_robot_pose") as set_pose:
            self.assertFalse(lab._set_sweep_pose_if_current(6, cancelled, pose))
            cancelled.set()
            self.assertFalse(lab._set_sweep_pose_if_current(7, cancelled, pose))
            cancelled.clear()
            lab.phase = "failed"
            self.assertFalse(lab._set_sweep_pose_if_current(7, cancelled, pose))
            lab.phase = "streaming"
            self.assertTrue(lab._set_sweep_pose_if_current(7, cancelled, pose))
            set_pose.assert_called_once_with(pose)

    def test_true_camera_tag_range_uses_interpolated_ground_truth_pose(self):
        cfg=geom.validate(dict(geom.TAG_DEFAULT))
        truth={"x":cfg["robot_x"]+.35,
               "y":cfg["robot_y"]-.20,
               "yaw":cfg["robot_yaw"]+25.0}
        pose_cfg={**cfg,"robot_x":truth["x"],
                  "robot_y":truth["y"],"robot_yaw":truth["yaw"]}
        expected=math.sqrt(sum(v*v for v in geom.expected_translation(pose_cfg)))
        self.assertAlmostEqual(
            geom.true_camera_tag_range(cfg,truth),expected,places=8
        )

    def test_robot_pose_interpolation_wraps_heading_and_rejects_extrapolation(self):
        events = [{"t": 1.0, "x": 0.0, "y": 0.0, "yaw": 170.0},
                  {"t": 3.0, "x": 2.0, "y": 4.0, "yaw": -170.0}]
        mid = geom.interpolate_robot_pose(events, 2.0)
        self.assertAlmostEqual(mid["x"], 1.0)
        self.assertAlmostEqual(mid["y"], 2.0)
        self.assertAlmostEqual(abs(mid["yaw"]), 180.0)
        self.assertIsNone(geom.interpolate_robot_pose(events, .9))
        after = geom.interpolate_robot_pose(events, 4.0)
        self.assertEqual(after, {"x": 2.0, "y": 4.0, "yaw": -170.0})

    def test_sweep_values_have_no_fixed_45_point_cap(self):
        self.assertEqual(geom.sweep_values(.5,1.5,.5),[.5,1,1.5])
        self.assertEqual(geom.sweep_values(-60,60,30),[-60,-30,0,30,60])
        dense=geom.sweep_values(0,8,.01)
        self.assertEqual(len(dense),801)
        self.assertEqual(dense[0],0.0)
        self.assertEqual(dense[-1],8.0)
        self.assertEqual(geom.sweep_values(.1,.25,1.0),[.1,.25])
        for args in ((2,1,.1),(1,1,.2),(0,1,0), (0,1,True)):
            with self.assertRaises(ValueError):
                geom.sweep_values(*args)
        for tag_id in range(4):
            pose = geom.head_on_pose(tag_id,12.0,geom.TAG_DEFAULT)
            self.assertLessEqual(abs(pose["robot_x"]),geom.VENUE["limit_x"])
            self.assertLessEqual(abs(pose["robot_y"]),geom.VENUE["limit_y"])
        with self.assertRaises(ValueError):
            geom.head_on_pose(0,12.1,geom.TAG_DEFAULT)

    def test_tag_scene_copy_only_static_court_and_actual_tag_model(self):
        with tempfile.TemporaryDirectory() as td:
            folder=Path(td)
            model=folder/"court_apriltags"
            model.mkdir()
            (model/"model.sdf").write_text(
                '<?xml version="1.0"?><sdf version="1.9">'
                '<model name="court_apriltags"><static>true</static>'
                '<link name="tag_mount_0"><pose>0 3.05 .15 0 0 0</pose>'
                '</link></model></sdf>')
            dest=folder/"court.sdf"
            tags_scene.tag_world(modes.DEFAULT,geom.TAG_DEFAULT,dest,model)
            tree=ET.parse(dest)
            world=tree.getroot().find("world")
            names={m.get("name") for m in world.findall("model")}
            self.assertEqual(names,{
                "court_floor","court_markings","net_assembly",
                "simulation_safety_boundary","camera_rig","court_apriltags",
            })
            self.assertIsNone(world.find(
                "./model[@name='target']"))
            rig=world.find("./model[@name='camera_rig']")
            self.assertIsNotNone(rig.find("link/visual[@name='robot_proxy']"))
            self.assertEqual(rig.findtext("static"),"false")
            self.assertEqual(rig.findtext("link/gravity"),"false")
            self.assertEqual(rig.findtext("link/kinematic"),"true")
            self.assertIsNotNone(rig.find("link/inertial"))
            self.assertIn("0.12060 0.03250 0.24000",
                          rig.find("link/sensor/pose").text)
            self.assertEqual(len(world.findall(".//sensor")),2)

    def test_canonical_tag_generator_produces_four_renderable_textures(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV missing for tag texture generation")
        if not hasattr(cv2,"aruco"):
            self.skipTest("cv2.aruco missing for authentic 16h5 tag textures")
        import yaml
        with tempfile.TemporaryDirectory() as td:
            config={**geom.TAG_DEFAULT,"size":.12,"height":.35}
            model,params=tags_scene.generate_tags(config,Path(td))
            self.assertEqual(params["tag_edge_size"],.12)
            self.assertAlmostEqual(
                params["tag_mount_radius"],geom.mount_radius(.12))
            for tag_id in range(4):
                self.assertTrue(
                    (model/"materials/textures"/f"tag_{tag_id}.png").is_file())
                self.assertTrue(
                    (model/"meshes"/f"tag_{tag_id}.obj").is_file())
            doc=ET.parse(model/"model.sdf").getroot()
            self.assertEqual(len(doc.findall(".//link")),4)
            self.assertEqual(len(doc.findall(".//visual[@name='tag_texture']")),4)

    def test_generated_apriltag_config_matches_plate_size(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/"detector.yaml"
            tags_scene.detector_yaml(
                {**geom.TAG_DEFAULT,"size":.165},path)
            import yaml
            d=yaml.safe_load(path.read_text())["apriltag"]["ros__parameters"]
            self.assertEqual(d["family"],"16h5")
            self.assertEqual(d["size"],.165)
            self.assertEqual(d["tag"]["ids"],[0,1,2,3])
            self.assertEqual(d["tag"]["sizes"],[.165]*4)
            self.assertEqual(d["qos_profile"],"sensor_data")
            bridge=Path(td)/"bridge.yaml"
            tags_scene.camera_info_bridge_yaml(bridge)
            self.assertIn("GZ_TO_ROS",bridge.read_text())

    def test_shared_geometry_is_used_by_all_four_rendered_tag_mounts(self):
        import yaml
        with tempfile.TemporaryDirectory() as td:
            cfg={**geom.TAG_DEFAULT, "size":0.15, "height":0.45}
            model, params=tags_scene.generate_tags(cfg,Path(td))
            self.assertAlmostEqual(params["tag_edge_size"],.15)
            self.assertAlmostEqual(params["tag_mount_radius"],
                                   geom.mount_radius(.15))
            root=ET.parse(model/"model.sdf").getroot()
            links=root.findall(".//model[@name='court_apriltags']/link")
            self.assertEqual(len(links),4)
            for ident,link in enumerate(links):
                self.assertEqual(link.get("name"),f"tag_mount_{ident}")
                coordinates=[float(x) for x in link.findtext("pose").split()]
                self.assertAlmostEqual(coordinates[2],.45)
                expected=geom.tag_pose(ident,cfg)
                self.assertAlmostEqual(coordinates[0],expected["x"],places=6)
                self.assertAlmostEqual(coordinates[1],expected["y"],places=6)
                backing=link.find("./visual[@name='backing']/geometry/box/size")
                self.assertIsNotNone(backing)
                side_lengths=[float(x) for x in backing.text.split()][1:]
                self.assertAlmostEqual(side_lengths[0],.15*8/6)
                self.assertAlmostEqual(side_lengths[1],.15*8/6)
            detector=Path(td)/"detector.yaml"
            tags_scene.detector_yaml(cfg,detector)
            sizes=yaml.safe_load(detector.read_text())[
                "apriltag"]["ros__parameters"]["tag"]["sizes"]
            self.assertEqual(sizes,[.15,.15,.15,.15])

    def test_apriltags_start_uses_selected_camera_settings_with_live_tags(self):
        lab=server.Lab()
        saved={**modes.DEFAULT,"color":"1920x1080","color_fps":30,
               "depth_enabled":False}
        requested={**modes.DEFAULT,"color":"640x480","color_fps":15}
        original_read=server.read_lab_yaml
        def camera_source(name):
            return saved if name=="camera" else original_read(name)
        jobs=[]
        try:
            with (mock.patch.object(server,"read_lab_yaml",
                                   side_effect=camera_source),
                  mock.patch.object(server,"generate_tags",
                                   return_value=(Path("/tmp/tags"),{})),
                  mock.patch.object(server,"tag_world",
                                   return_value="/tmp/lab_world.sdf") as builder,
                  mock.patch.object(server,"cap_world",return_value="/tmp/lab_world.sdf"),
                  mock.patch.object(lab,"launch",
                                   side_effect=lambda n,cmd:jobs.append((n,cmd)))):
                result=lab.start_tags({
                    "camera":requested,"tag":dict(geom.TAG_DEFAULT)
                })
            self.assertEqual(result["camera"],requested)
            self.assertEqual(lab.settings,requested)
            self.assertEqual(result["camera_source"],"selected camera controls")
            self.assertEqual(builder.call_args.args[0],requested)
            self.assertEqual(result["lighting_source"],
                             str(server.lab_yaml_path("lighting")))
        finally:
            lab.stop()

    def test_server_tag_start_uses_no_previous_perception_labs(self):
        lab=server.Lab()
        jobs=[]
        try:
            with mock.patch.object(server,"generate_tags",
                    return_value=(Path("/tmp/court_apriltags"),{})),\
                 mock.patch.object(server,"tag_world",
                    return_value="/tmp/fake_apriltags_world.sdf"),\
                 mock.patch.object(server,"cap_world",return_value="/tmp/fake_apriltags_world.sdf"),\
                 mock.patch.object(lab,"launch",
                    side_effect=lambda name,cmd:jobs.append((name,cmd))):
                result=lab.start_tags({
                    "camera":dict(modes.DEFAULT),
                    "tag":dict(geom.TAG_DEFAULT)
                })
            self.assertEqual(result["mode"],"apriltags")
            self.assertEqual([name for name,_ in jobs],[
                "gazebo","image_bridge","info_bridge",
                "monitor","tag_monitor","detector"])
            self.assertIn("apriltag_ros",jobs[-1][1])
            self.assertIn("image_rect:=/camera_lab/tag/image_rect",str(jobs[-1][1]))
            self.assertIn("camera_info:=/camera_lab/tag/camera_info",str(jobs[-1][1]))
            self.assertNotIn("perception_labs",str(jobs))
            self.assertEqual(lab.tag_epoch,1)
        finally:
            lab.stop()

    def test_camera_and_apriltags_share_one_visible_workspace(self):
        html=(LAB/"index.html").read_text()

        class ElementParents(HTMLParser):
            def __init__(self):
                super().__init__()
                self.stack=[]
                self.parents={}
                self.attributes={}

            def handle_starttag(self,tag,attrs):
                attrs=dict(attrs)
                element_id=attrs.get("id")
                if element_id in ("cameraPane","tagPane"):
                    self.parents[element_id]=tuple(self.stack)
                    self.attributes[element_id]=attrs
                if tag not in {"meta","link","input","img","hr","br"}:
                    self.stack.append(tag)

            def handle_endtag(self,tag):
                if self.stack and self.stack[-1]==tag:
                    self.stack.pop()
                elif tag in self.stack:
                    while self.stack and self.stack[-1]!=tag:
                        self.stack.pop()
                    if self.stack:
                        self.stack.pop()

        p=ElementParents()
        p.feed(html)
        self.assertEqual(p.parents["cameraPane"],("html","body","div","main"))
        self.assertEqual(p.parents["tagPane"],("html","body","div","main"))
        self.assertLess(html.index('<h3>Live robot camera POV</h3>'),
                        html.index('id="tagImage"'))
        self.assertLess(html.index('id="tagEpochStatus"'),
                        html.index('id="maxTagDistance"'))
        self.assertLess(html.index('id="defaultTargetDistance"'),
                        html.index('id="tagStreamCard"'))
        self.assertNotIn("productionSection",html)
        self.assertNotIn("productionCard=byId('tagGeometryCard')",html)
        self.assertNotIn("hidden",p.attributes["cameraPane"])
        self.assertNotIn("hidden",p.attributes["tagPane"])
        self.assertNotIn('id="cameraTab"',html)
        self.assertNotIn('id="tagTab"',html)
        self.assertNotIn("function setTab(name)",html)
        self.assertIn('<script src="/court-map.js"></script>',html)
        self.assertIn('id="courtmap"',html)
        self.assertIn('id="courtSurface"',html)
        self.assertIn('id="courtTags"',html)
        self.assertIn('id="robotPose"',html)
        self.assertIn('const tagGroup=$("courtTags");tagGroup.replaceChildren();',html)
        self.assertIn('window.SCCourtMap.toPixel(tag.x-dx,tag.y-dy,courtVenue)',html)
        self.assertIn(
            ".tag-layout{display:grid;grid-template-columns:minmax(0,420px) minmax(0,1fr)",
            html)
        self.assertIn("function syncSimulationActions()",html)
        self.assertIn("function applyCameraSettings(settings)",html)
        self.assertNotIn('id="startTag"',html)
        self.assertIn('const result=await request("/api/tag/start",{camera:form(),tag:tagForm()});',html)
        self.assertIn("AprilTags camera input: current Camera Settings controls",html)
        self.assertIn("use Load YAML to restore it",html)
        self.assertIn("const row=el('div','sc-camera-tag-view-row');",html)
        self.assertIn("const diagnostics=el('div','sc-camera-tag-diagnostics-row');",html)
        self.assertIn("move(diagnostics,byId('tagStreamCard'),byId('tagTfCard'));",html)
        self.assertIn("tagLayout.replaceChildren(left,row,diagnostics);",html)
        self.assertIn('id="tagStreamCard"',html)
        self.assertIn('id="tagTfCard"',html)
        self.assertIn("tag-layout.sc-camera-tag-workspace",html)
        self.assertIn("latest_detected_tag_ids",(LAB/"tag_monitor.py").read_text())
        self.assertIn("tagTargetId:(obs.latest_detected_tag_ids||[]).join",html)
        self.assertIn('id="maxTagDistance"',html)
        self.assertIn('id="relocalizationMaxDistance"',html)
        self.assertIn('id="maxDetectionDistance"',html)
        self.assertIn('id="defaultTargetDistance"',html)
        for name in ("max_tag_distance","relocalization_max_distance",
                     "max_detection_distance","default_target_distance"):
            self.assertIn(f">{name}</label>",html)
        self.assertNotIn("Maximum tag observation distance",html)
        self.assertNotIn("Maximum relocalization distance",html)
        self.assertNotIn("Maximum approach detection distance",html)
        self.assertNotIn("Default approach stand-off",html)
        self.assertNotIn("Production localization &amp; approach",html)
        self.assertNotIn("tagProductionStatus",html)
        self.assertNotIn("Published production YAML matches the saved AprilTags settings.",html)
        self.assertIn('id="alignmentDistance"',html)
        self.assertIn('aria-label="Distance to tag (m)"',html)
        self.assertNotIn('<label for="alignmentDistance">',html)
        self.assertIn('value="2.0"',html)
        self.assertIn("const distance=Number(distanceInput.value),p=tagPosition(tagId);",html)
        self.assertNotIn("tagProductionControls",html)
        self.assertIn("grid-template-columns:repeat(4,minmax(0,1fr))",html)
        self.assertNotIn("quickAlignment.before(productionSection);",html)
        self.assertNotIn("productionSection",html)
        self.assertIn(".sc-tag-alignment-controls",html)
        self.assertIn(".sc-tag-production-fields{",html)
        self.assertNotIn(".sc-tag-production-controls",html)
        self.assertNotIn("publication.matches_lab?",html)
        self.assertIn('max_tag_distance:Number($("maxTagDistance").value)',html)
        self.assertIn("settings.relocalization_max_distance??10.0",html)
        self.assertIn('request("/api/tag/publish",{confirm:true})',html)
        self.assertIn("default_target_distance",html)
        self.assertIn("robot_pose_window_s",(LAB/"tag_monitor.py").read_text())
        self.assertIn("grid-template-columns:repeat(8,minmax(0,1fr))",html)
        self.assertIn("function drawSweepPlot(id,rows,xKey,errorKey,xLabel,yLabel)",html)
        self.assertIn('drawSweepPlot("distanceChart",sweepCache.distance,"true_range_m","position_error_m"',html)
        self.assertIn('drawSweepPlot("headingChart",sweepCache.heading,"true_heading_deg","heading_error_deg"',html)
        self.assertIn("y:Math.sqrt(group.errors.reduce((sum,value)=>sum+value*value,0)/group.errors.length)",html)
        self.assertIn('type:"scatter",mode:"lines+markers",name:yLabel',html)
        self.assertNotIn("const medianRadiusS=0.30,meanRadiusS=0.18",html)
        self.assertNotIn('name:"XY position error · smoothed"',html)
        self.assertNotIn('name:"Raw XY samples"',html)
        self.assertIn("Saved sweep samples and RMSE are unchanged",html)
        self.assertIn("grid-template-columns:repeat(2,minmax(0,1fr))",html)

    def test_server_opens_browser_tab_by_default_with_opt_out(self):
        source=((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text())
        self.assertIn('parser.add_argument("--no-browser", action="store_true")',source)
        self.assertIn("if not args.no_browser:",source)
        self.assertIn("webbrowser.open_new_tab(url)",source)
        self.assertNotIn("subprocess.Popen(['opera'",source)

    def test_apriltag_detector_receives_exact_timestamp_camera_pair(self):
        monitor=(LAB/"tag_monitor.py").read_text()
        server_text=((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text())
        ui=(LAB/"index.html").read_text()

        # image_transport::CameraSubscriber resolves camera_info from the
        # image_rect camera namespace. Sending unpaired CameraInfo direct
        # from Gazebo caused zero detection-array messages even with RGB.
        self.assertIn('"/camera_lab/tag/image_rect"',monitor)
        self.assertIn('"/camera_lab/tag/camera_info"',monitor)
        self.assertIn('"image_rect:=/camera_lab/tag/image_rect"',server_text)
        self.assertIn('"camera_info:=/camera_lab/tag/camera_info"',server_text)
        self.assertNotIn("image_rect:=/camera_lab/tag_color",server_text)
        self.assertNotIn("camera_info:=/camera_lab/color/camera_info",
                         server_text)

        # Crucially, do not publish CameraInfo with independent Gazebo stamp:
        # paired_info() uses image.header and publishes both from on_image().
        self.assertIn("result.header = image.header",monitor)
        self.assertIn("info = self.paired_info(out)",monitor)
        self.assertIn("self.pub_info.publish(info)",monitor)
        self.assertIn("self.pub.publish(out)",monitor)
        self.assertLess(monitor.index("self.pub_info.publish(info)"),
                        monitor.index("self.pub.publish(out)"))
        self.assertIn("self.paired_frames += 1",monitor)
        self.assertIn('"paired_frames":self.paired_frames',monitor)
        self.assertIn('id="tagPipeline"',ui)
        self.assertIn('"tag_pipeline_hint": pipeline_hint',server_text)

    def test_pose_client_supervises_isolated_transport_worker(self):
        from pathlib import Path

        with tempfile.TemporaryDirectory() as td:
            log_path = Path(td) / "gazebo_pose_worker.log"
            client = server.GazeboPoseClient(
                lambda: {"GZ_PARTITION": "scrobot_camera_lab_test_82"},
                log_path,
            )
            reply = {
                "ok": True,
                "result": {
                    "verified": True,
                    "attempts": 1,
                    "service_acknowledged": True,
                },
            }
            with mock.patch.object(client, "_request", return_value=reply) as request:
                result = client.set_pose(2.0, -1.0, math.radians(30))
            self.assertTrue(result["verified"])
            self.assertEqual(result["attempts"], 1)
            self.assertGreaterEqual(result["elapsed_s"], 0.0)
            payload = request.call_args.args[0]
            self.assertEqual(payload["action"], "set_pose")
            self.assertEqual(payload["x"], 2.0)
            self.assertEqual(payload["y"], -1.0)
            self.assertAlmostEqual(payload["yaw"], math.radians(30))
            self.assertEqual(client._log_path, log_path)

        runtime = (LAB / "backend" / "runtime.py").read_text()
        worker = (LAB / "gazebo_pose_worker.py").read_text()
        self.assertIn('str(HERE / "gazebo_pose_worker.py")', runtime)
        self.assertNotIn("from gz.transport13 import Node", runtime)
        self.assertIn("from gz.transport13 import Node", worker)
        self.assertIn('SERVICE = "/world/camera_lab/set_pose/blocking"', worker)
        self.assertIn('POSE_TOPIC = "/world/camera_lab/pose/info"', worker)
        compile(worker, "gazebo_pose_worker.py", "exec")

    def test_parse_gazebo_model_pose_readback(self):
        output=(
            "Requesting state for world [camera_lab].\n"
            "Model: [8]\n"
            "- Name: camera_rig\n"
            "- Pose [ XYZ (m) ] [ RPY (rad) ]:\n"
            "[1.250000 | -2.500000 | 0.000000]\n"
            "[0.000000 | 0.000000 | -0.523599]\n"
        )
        pose=server.Lab.parse_gazebo_model_pose(output)
        self.assertAlmostEqual(pose["robot_x"],1.25)
        self.assertAlmostEqual(pose["robot_y"],-2.5)
        self.assertAlmostEqual(pose["robot_z"],0.0)
        self.assertAlmostEqual(pose["robot_yaw"],-30.0,places=4)
        with self.assertRaisesRegex(RuntimeError,"did not include a pose"):
            server.Lab.parse_gazebo_model_pose("Model: [8]\\nName: camera_rig\\n")

    def test_place_robot_persists_only_after_transport_pose_verification(self):
        class Alive:
            pid=23456
            def poll(self):
                return None

        with tempfile.TemporaryDirectory() as td:
            folder=Path(td)
            with mock.patch.object(server,"RESULTS",folder):
                lab=server.Lab()
                lab.mode="apriltags"
                lab.procs["gazebo"]=Alive()
                data={"robot_x":1.0,"robot_y":2.0,
                      "robot_yaw":-30.0,"tag_id":1}
                with mock.patch.object(lab,"gz_set_robot_pose",
                                       side_effect=RuntimeError("not verified")):
                    with self.assertRaisesRegex(RuntimeError,"not verified"):
                        lab.place_robot(data)
                    self.assertFalse((folder/"tag_control.json").exists())
                verified={"verified":True,"attempts":1,
                          "robot_x":1.0,"robot_y":2.0,
                          "robot_z":0.0,"robot_yaw":-30.0}
                with mock.patch.object(lab,"gz_set_robot_pose",
                                       return_value=verified) as set_pose:
                    result=lab.place_robot(data)
                set_pose.assert_called_once_with(mock.ANY)
                self.assertTrue(result["accuracy_reset"])
                self.assertTrue(result["gazebo_pose"]["verified"])
                saved=__import__("json").loads(
                    (folder/"tag_control.json").read_text())
                self.assertEqual(saved["tag"]["robot_x"],1.0)
                self.assertEqual(saved["tag"]["robot_y"],2.0)
                self.assertEqual(saved["epoch"],result["epoch"])
                lab.procs.clear()
                lab.stop()

    def test_sweep_rejects_missing_camera_info_and_detector_frames(self):
        lab=server.Lab()
        lab.mode="apriltags"
        lab.phase="streaming"
        payload={
            "kind":"distance","tag_id":0,
            "distance_min":.6,"distance_max":1.0,"distance_step":.2,
            "fixed_distance":2.0,
            "angle_min":-30,"angle_max":30,"angle_step":15,
            "settling_time_s":1.0,
        }
        with mock.patch.object(lab,"tag_status",return_value={}):
            with self.assertRaisesRegex(ValueError,"CameraInfo is not ready"):
                lab.begin_sweep(payload)
        with mock.patch.object(lab,"tag_status",
                    return_value={"camera_info_valid":True,"detector_frames":0}):
            with self.assertRaisesRegex(ValueError,"detector has not processed"):
                lab.begin_sweep(payload)

    def test_sweep_estimate_uses_number_of_waypoints_and_settling_time(self):
        lab = server.Lab()
        lab.mode = "apriltags"
        lab.phase = "streaming"
        payload = {
            "kind": "distance", "tag_id": 0,
            "distance_min": .6, "distance_max": 1.0, "distance_step": .2,
            "fixed_distance": 2.0,
            "angle_min": -30, "angle_max": 30, "angle_step": 15,
            "settling_time_s": 1.2,
        }
        try:
            with (
                mock.patch.object(lab, "tag_status", return_value={
                    "camera_info_valid": True, "detector_frames": 10,
                }),
                mock.patch.object(lab, "gz_set_robot_pose"),
                mock.patch.object(lab, "write_tag_control"),
                mock.patch.object(lab, "_write_sweep_trajectory"),
                mock.patch.object(server.threading, "Thread") as worker,
            ):
                result = lab.begin_sweep(payload)
            self.assertTrue(result["started"])
            self.assertEqual(result["points"], 3)
            self.assertEqual(result["settling_time_s"], 1.2)
            self.assertEqual(result["estimated_pose_command_s_per_move"], 1.0)
            self.assertEqual(result["estimated_total_s"], 6.2)
            self.assertFalse(result["continuous"])
            worker.return_value.start.assert_called_once()
            with self.assertRaisesRegex(ValueError, "Settling time per step"):
                lab.begin_sweep({**payload, "settling_time_s": .1})
        finally:
            lab.sweep_cancel.set()

    def test_sweep_eta_uses_only_remaining_settling_time(self):
        estimate = server.Lab._estimate_sweep_total_s
        self.assertEqual(estimate(.1, .1, 1.2, 3, 0, 1.0), 6.2)
        self.assertEqual(estimate(2.2, 0.0, 1.2, 3, 1, 1.0), 6.2)
        self.assertEqual(estimate(4.4, 1.2, 1.2, 3, 2, 1.0), 5.0)
        self.assertEqual(estimate(5.6, 1.2, 1.2, 3, 2, 1.0), 6.2)

    def test_stepwise_sweep_holds_each_waypoint_and_records_pose_samples(self):
        clock = [100.0]
        class ClockOnlyWait:
            def is_set(self):
                return False
            def wait(self, duration):
                clock[0] += max(0.1, float(duration))
                return False

        lab = server.Lab()
        lab.mode = "apriltags"
        lab.phase = "streaming"
        lab.sweep_id = 1
        gazebo = mock.Mock()
        gazebo.poll.return_value = None
        lab.procs["gazebo"] = gazebo
        lab.sweep = {"state": "running", "kind": "distance", "samples": [],
                     "settling_time_s": .3, "estimated_total_s": 1.5,
                     "total_steps": 3, "current_step": 0,
                     "elapsed_s": 0.0, "step_elapsed_s": 0.0,
                     "current": 0.0, "total": 1.5, "file": None}
        poses = [dict(geom.head_on_pose(0, .6, lab.tag), tag_id=0)]
        def move(data):
            poses.append(dict(data))
        seq = [0]
        def measured():
            seq[0] += 1
            return {"robot_pose_samples": [{
                "seq": seq[0], "elapsed_s": seq[0] * .1,
                "robot_x": .5, "robot_y": .2, "robot_yaw": 90.0,
                "truth_x": .5, "truth_y": .2, "truth_yaw": 90.0,
                "dx": .001, "dy": .002,
                "position_error_m": .0022, "heading_error_deg": .1,
            }]}
        with tempfile.TemporaryDirectory() as td:
            with (mock.patch.object(server, "RESULTS", Path(td)),
                  mock.patch.object(server.time, "monotonic",
                                    side_effect=lambda: clock[0]),
                  mock.patch.object(lab, "gz_set_robot_pose", side_effect=move),
                  mock.patch.object(lab, "tag_status", side_effect=measured)):
                lab._run_sweep(1, ClockOnlyWait(), "distance", 0,
                               [.6, 1.0, 1.4], 2.0, .3, 100.0)
            self.assertEqual(lab.sweep["state"], "complete")
            self.assertEqual(len(poses), 3)
            expected_start = geom.head_on_pose(0, .6, lab.tag)["robot_x"]
            self.assertAlmostEqual(poses[0]["robot_x"], expected_start)
            self.assertGreater(poses[-1]["robot_x"], poses[0]["robot_x"])
            self.assertTrue(any(abs(p["robot_x"]-poses[0]["robot_x"]) > 1e-4 and
                                abs(p["robot_x"]-poses[-1]["robot_x"]) > 1e-4
                                for p in poses[1:-1]))
            self.assertGreater(len(lab.sweep["samples"]), 0)
            self.assertTrue(Path(lab.sweep["file"]).is_file())
            report = __import__("json").loads(Path(lab.sweep["file"]).read_text())
            self.assertEqual(report["settling_time_s"], .3)
            self.assertEqual(report["estimated_total_s"], 1.8)
            self.assertGreater(report["estimated_pose_command_s_per_move"], 0.0)
            self.assertEqual(report["total_steps"], 3)
            self.assertGreater(len(report["trajectory"]), 3)
            self.assertTrue(report["samples"])
            closed_path = __import__("json").loads(
                (Path(td) / "tag_trajectory.json").read_text())
            self.assertFalse(closed_path["active"])
            self.assertTrue((Path(td) / "tag_control.json").is_file())
            self.assertIn("time-interpolated", report["accuracy_definition"])
            self.assertEqual(report["localization_tag_ids"], [0, 1, 2, 3])
            self.assertIn("same image", report["accuracy_definition"])

    def test_sweep_charts_plot_ground_truth_range_and_heading_separately(self):
        html=(LAB/"index.html").read_text()
        self.assertIn("Distance sweep · 2D ground-plane error vs true range",html)
        self.assertIn("Heading sweep · heading error vs true robot heading",html)
        self.assertIn('"true_range_m","position_error_m"',html)
        self.assertIn('"true_heading_deg","heading_error_deg"',html)
        plot=html[html.index("function drawSweepPlot"):html.index("function renderCameraInfrastructure")]
        self.assertNotIn("yaxis2",plot)
        self.assertNotIn("Elapsed time (s)",plot)

    def test_apriltag_dashboard_reports_tf_rejections_and_sweep_errors(self):
        source=((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text())
        monitor=(LAB/"tag_monitor.py").read_text()
        html=(LAB/"index.html").read_text()
        for key in ("tf_tag_messages","tf_parent_rejected","tf_last_parent",
                    "last_image_frame"):
            self.assertIn(key,monitor)
            self.assertIn(key,html if key != "tf_last_parent" else source+html)
        self.assertIn("no observed_tag_* TF",source)
        self.assertIn("Cannot set robot pose at",source)
        self.assertNotIn('id="tagActionStatus"',html)
        self.assertNotIn('id="sweepStatus"',html)
        self.assertIn('sc-experiment-status',html)
        self.assertIn('id="sweepReadiness"',html)
        self.assertIn("notify(err.message,true)",html)
        self.assertIn("frames>=3",html)

    def test_apriltag_gui_venue_map_and_twelve_meter_sliders(self):
        html=(LAB/"index.html").read_text()
        server_code=((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text())
        for name in ("distanceMin","distanceMax","fixedDistance"):
            self.assertRegex(html,
                rf'id="{name}" type="number"[^>]+max="12"')
        self.assertIn('id="courtmap"',html)
        self.assertIn('id="courtSurface"',html)
        self.assertIn('id="robotPose"',html)
        self.assertIn('id="venueCaption"',html)
        self.assertIn("venue=modes.venue",html)
        self.assertIn("courtVenue={x:venue.floor_x,y:venue.floor_y}",html)
        self.assertIn("SCCourtMap.toWorld(point.x,point.y,courtVenue)",html)
        self.assertIn("SCCourtMap.toPixel(",html)
        self.assertIn("SCCourtMap.drawSurface(",html)
        self.assertIn("SCCourtMap.drawPoseMarker(",html)
        self.assertIn('"venue": VENUE',server_code)
        self.assertIn('<= 12',server_code)
        self.assertNotIn('Distance sweep must stay within 0.4..8.0 m',
                         server_code)

    def test_publish_tags_updates_model_and_detector_without_noise(self):
        import yaml
        import tag_publish
        with tempfile.TemporaryDirectory() as td:
            folder=Path(td)
            landmark=folder/"court_landmarks.yaml"
            detector=folder/"perception.yaml"
            originals=(
                tag_publish.LANDMARKS.read_bytes(),
                tag_publish.DETECTOR.read_bytes(),
            )
            landmark.write_bytes(originals[0])
            detector.write_bytes(originals[1])
            tag={**geom.TAG_DEFAULT, "size":0.165, "height":0.35,
                 "noise_sigma":42,
                 "max_tag_distance":16.0,
                 "relocalization_max_distance":9.0,
                 "max_detection_distance":8.0,
                 "default_target_distance":1.25}
            self.assertFalse(
                tag_publish.status(tag,landmark,detector)["matches_lab"])
            result=tag_publish.publish(tag,landmark,detector,folder/"backups")
            self.assertTrue(result["changed"])
            self.assertFalse(result["noise_published"])
            self.assertTrue(result["rebuild_required"])
            self.assertEqual(result["tag_edge_size_m"],.165)
            self.assertAlmostEqual(result["tag_mount_radius_m"],
                                   geom.mount_radius(.165))
            self.assertEqual(result["max_tag_distance_m"],16.0)
            self.assertEqual(result["relocalization_max_distance_m"],9.0)
            self.assertEqual(result["max_detection_distance_m"],8.0)
            self.assertEqual(result["default_target_distance_m"],1.25)
            new_landmark=yaml.safe_load(landmark.read_text())
            new_detector=yaml.safe_load(detector.read_text())
            p=new_landmark["tag_global_localizer"]["ros__parameters"]
            a=new_detector["apriltag"]["ros__parameters"]
            self.assertAlmostEqual(p["tag_edge_size"],.165)
            self.assertAlmostEqual(p["tag_height"],.35)
            self.assertAlmostEqual(p["tag_mount_radius"],
                                   geom.mount_radius(.165))
            self.assertEqual(a["size"],.165)
            self.assertEqual(a["tag"]["sizes"],[.165]*4)
            self.assertEqual(a["family"],"16h5")
            self.assertEqual(a["tag"]["ids"],[0,1,2,3])
            self.assertEqual(p["max_tag_distance"],16.0)
            self.assertEqual(p["relocalization_max_distance"],9.0)
            approach=new_landmark["tag_approach_controller"]["ros__parameters"]
            self.assertEqual(approach["max_detection_distance"],8.0)
            self.assertEqual(approach["default_target_distance"],1.25)
            self.assertEqual(
                (Path(result["backup"])/"court_landmarks.yaml").read_bytes(),
                originals[0])
            self.assertEqual(
                (Path(result["backup"])/"perception.yaml").read_bytes(),
                originals[1])
            self.assertNotIn("noise_sigma",landmark.read_text()+detector.read_text())
            self.assertIn("#",landmark.read_text()) # preserve original comments
            self.assertTrue(
                tag_publish.status(tag,landmark,detector)["matches_lab"])
            unchanged=tag_publish.publish(tag,landmark,detector,folder/"backups")
            self.assertFalse(unchanged["changed"])

    def test_publish_only_saved_apriltags_lab_yaml(self):
        lab=server.Lab()
        try:
            with mock.patch.object(server,"read_lab_yaml",return_value=None):
                with self.assertRaisesRegex(ValueError,"Save AprilTags Lab YAML"):
                    lab.publish_tag_configuration()
            saved={**geom.TAG_DEFAULT,"size":0.16,"height":0.32}
            with (mock.patch.object(server,"read_lab_yaml",return_value=saved),
                  mock.patch.object(server,"publish_tag_geometry",
                         return_value={"changed":True}) as publish):
                result=lab.publish_tag_configuration()
                self.assertTrue(result["changed"])
                self.assertEqual(result["source_yaml"],
                                 str(server.lab_yaml_path("apriltags")))
                publish.assert_called_once_with(geom.validate(saved))
        finally:
            lab.stop()

    def test_camera_range_and_live_resolution_fps_are_distinct(self):
        import modes
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/"camera.sdf"
            modes.world(modes.DEFAULT,path)
            root=ET.parse(path).getroot()
            sensors=root.findall(".//sensor")
            self.assertEqual(len(sensors),2)
            self.assertTrue(all(
                x.findtext("camera/clip/far")=="20" for x in sensors))
        prod=(ROOT/"src/scrobot_simulation/urdf/sensors_gazebo.xacro").read_text()
        self.assertEqual(prod.count("<far>20.0</far>"),2)
        monitor=(LAB/"tag_monitor.py").read_text()
        for token in (
            '"rgb_resolution":self.rgb_resolution',
            '"rgb_received_fps":observed_fps(rgb_window)',
            '"preview_resolution":self.preview_resolution',
            '"preview_fps":observed_fps(preview_window)',
        ):
            self.assertIn(token,monitor)
        html=(LAB/"index.html").read_text()
        self.assertIn('id="tagViewMeta"',html)
        self.assertIn("obs.rgb_received_fps",html)
        self.assertIn("obs.preview_fps",html)
        self.assertNotIn('id="publishTags"',html)
        self.assertIn('"/api/tag/publish"',html)
        self.assertIn('"/api/tag/publish"',((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text()))

    def test_relocation_resets_accuracy_epoch_and_discards_stale_summary(self):
        # The server must blank old RMSE immediately, before the observer's
        # 120 ms timer sees the new control epoch.
        with tempfile.TemporaryDirectory() as td:
            folder=Path(td)
            lab=server.Lab()
            lab.mode="apriltags"
            previous_epoch=lab.tag_epoch
            old={"epoch":previous_epoch,"updated_wall":server.time.time(),
                 "position_rmse_m":0.123,"pose_frames":25}
            (folder/"tag_status.json").write_text(__import__("json").dumps(old))
            (folder/"tag_preview.jpg").write_bytes(b"old-frame")
            with (mock.patch.object(server,"RESULTS",folder),
                  mock.patch.object(lab,"gz_set_robot_pose")):
                result=lab.place_robot({
                    "robot_x":1.0,"robot_y":2.0,"robot_yaw":-30.0,"tag_id":1
                })
                self.assertTrue(result["accuracy_reset"])
                self.assertEqual(result["epoch"],previous_epoch+1)
                self.assertEqual(lab.tag["tag_id"],1)
                self.assertFalse((folder/"tag_status.json").exists())
                self.assertFalse((folder/"tag_preview.jpg").exists())
                self.assertEqual(lab.tag_status(),{})
                control=__import__("json").loads(
                    (folder/"tag_control.json").read_text())
                self.assertEqual(control["epoch"],lab.tag_epoch)
                self.assertEqual(control["tag"]["robot_x"],1.0)
                # Even if a late observer callback rewrites old measurements,
                # stale epoch data may never reach the dashboard.
                (folder/"tag_status.json").write_text(
                    __import__("json").dumps(old))
                self.assertEqual(lab.tag_status(),{})
                fresh={**old,"epoch":lab.tag_epoch,"pose_frames":3}
                (folder/"tag_status.json").write_text(
                    __import__("json").dumps(fresh))
                self.assertEqual(lab.tag_status()["pose_frames"],3)

    def test_single_geometry_action_updates_four_tags_with_common_values(self):
        lab=server.Lab()
        lab.mode="apriltags"
        lab.sweep={"state":"idle"}
        lab.settings=dict(modes.DEFAULT)
        previous_pose={key:lab.tag[key] for key in (
            "robot_x","robot_y","robot_yaw","tag_id","noise_sigma"
        )}
        with mock.patch.object(lab,"start_tags",
                return_value={"world":"/tmp/apriltags.sdf"}) as start:
            result=lab.update_all_tag_geometry({"size":.18,"height":.5})
            self.assertEqual(result["updated_tag_ids"],[0,1,2,3])
            self.assertAlmostEqual(result["size"],.18)
            self.assertAlmostEqual(result["height"],.5)
            self.assertAlmostEqual(result["mount_radius"],
                                   geom.mount_radius(.18))
            self.assertTrue(result["restarted"])
            payload=start.call_args.args[0]
            self.assertEqual(payload["camera"],modes.DEFAULT)
            self.assertEqual(payload["tag"]["size"],.18)
            self.assertEqual(payload["tag"]["height"],.5)
            for key,value in previous_pose.items():
                self.assertEqual(payload["tag"][key],value)
        with self.assertRaisesRegex(ValueError,"Specify the shared"):
            lab.update_all_tag_geometry({"size":.18})
        lab.sweep={"state":"running"}
        with self.assertRaisesRegex(ValueError,"Finish or cancel"):
            lab.update_all_tag_geometry({"size":.18,"height":.5})

    def test_measurement_epoch_filters_in_flight_pre_relocation_frames(self):
        monitor=(LAB/"tag_monitor.py").read_text()
        self.assertIn("self.errors = []",monitor)
        self.assertIn("self.fresh_image_stamps = deque(maxlen=250)",monitor)
        self.assertIn("self.fresh_image_stamps.append(stamp_key(out.header))",
                      monitor)
        self.assertIn("image_key = stamp_key(msg.header)",monitor)
        self.assertIn("if image_key not in self.fresh_image_stamps:",monitor)
        self.assertIn("image_key = stamp_key(transform.header)",monitor)
        self.assertIn("if image_key not in self.fresh_image_stamps:",monitor)
        server_code=((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text())
        self.assertIn('"tag_epoch": self.tag_epoch',server_code)
        self.assertIn('"accuracy_reset": True',server_code)
        html=(LAB/"index.html").read_text()
        self.assertIn('id="tagEpochStatus"',html)
        self.assertIn("clearPoseAccuracy(result.epoch)",html)
        self.assertIn('id="applyAllTags"',html)
        self.assertIn('/api/tag/geometry',html)
        self.assertIn('result.updated_tag_ids.length',html)

    def test_gazebo_gui_only_client_lifecycle_keeps_server_running(self):
        lab=server.Lab()
        gazebo=mock.Mock(pid=40001)
        gazebo.poll.return_value=None
        lab.procs["gazebo"]=gazebo
        gui=mock.Mock(pid=40002)
        gui.poll.return_value=None
        handle=mock.Mock()
        def launch(name,args):
            self.assertEqual(name,"gazebo_gui")
            self.assertEqual(args,["gz","sim","-g","-v","3"])
            self.assertNotIn("-s",args)
            self.assertNotIn("world.sdf",args)
            lab.procs[name]=gui
            lab.logs[name]=handle
        with (mock.patch.dict(server.os.environ,{"DISPLAY":":0"}),
              mock.patch.object(lab,"launch",side_effect=launch) as spawned):
            result=lab.open_gazebo_gui()
            self.assertTrue(result["open"])
            self.assertFalse(result["already_open"])
            self.assertTrue(result["open"] and lab.procs["gazebo"] is gazebo)
            self.assertEqual(lab.environment()["GZ_PARTITION"],
                             f"scrobot_camera_lab_{server.os.getuid()}_82")
            again=lab.open_gazebo_gui()
            self.assertTrue(again["already_open"])
            spawned.assert_called_once()
        with mock.patch.object(server,"stop_process",return_value=True) as terminate:
            closed=lab.close_gazebo_gui()
            self.assertFalse(closed["open"])
            terminate.assert_called_once_with(gui)
            self.assertTrue(handle.close.called)
            self.assertIs(lab.procs["gazebo"],gazebo)
            self.assertNotIn("gazebo_gui",lab.procs)
            self.assertTrue(lab.close_gazebo_gui()["already_closed"])

    def test_gazebo_gui_requires_existing_simulation_and_display(self):
        lab=server.Lab()
        with self.assertRaisesRegex(ValueError,"Start the Camera or AprilTags"):
            lab.open_gazebo_gui()
        gazebo=mock.Mock(pid=45001)
        gazebo.poll.return_value=None
        lab.procs["gazebo"]=gazebo
        with mock.patch.dict(server.os.environ,
                             {"DISPLAY":"","WAYLAND_DISPLAY":""}):
            with self.assertRaisesRegex(ValueError,"No graphical desktop display"):
                lab.open_gazebo_gui()
        self.assertNotIn("gazebo_gui",lab.procs)

    def test_lab_stop_closes_gui_before_gazebo_server(self):
        lab=server.Lab()
        gazebo=mock.Mock(pid=46001)
        gui=mock.Mock(pid=46002)
        lab.procs={"gazebo":gazebo,"gazebo_gui":gui}
        lab.logs={"gazebo":mock.Mock(),"gazebo_gui":mock.Mock()}
        with mock.patch.object(server,"stop_process",return_value=True) as terminate:
            lab.stop()
            self.assertEqual(terminate.call_args_list,
                             [mock.call(gui),mock.call(gazebo)])
        self.assertFalse(lab.procs)

    def test_gazebo_ui_button_uses_independent_host_endpoints(self):
        html=(LAB/"index.html").read_text()
        source=((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text())
        for required in ('id="toggleGazeboGui"','id="gazeboGuiStatus"',
                         'id="gazeboGuiLog"'):
            self.assertIn(required,html)
        for endpoint in ("/api/gazebo-gui/open","/api/gazebo-gui/close"):
            self.assertIn(endpoint,html)
            self.assertIn(endpoint,source)
        self.assertIn('"gazebo_gui": gui_state',source)
        self.assertIn('["gz", "sim", "-g", "-v", "3"]',source)
        self.assertIn('stop_process(client)',source)

    def test_ui_tag_controls_and_browser_js(self):
        html=(LAB/"index.html").read_text()
        for key in ("tagPane","courtmap","courtSurface","robotPose","tagSize","tagHeight","noiseSigma",
                    "tagImage","start","moveRobot","applyNoise",
                    "distanceRun","headingRun","distanceChart","headingChart",
                    "settlingTime","distanceTimeEstimate","headingTimeEstimate",
                    "tagId","tagCpu"):
            self.assertIn(f'id="{key}"',html)
        self.assertNotIn('id="duration"',html)
        self.assertIn("settling_time_s",(LAB/"backend/runtime.py").read_text())
        self.assertIn("estimated_total_s",(LAB/"backend/runtime.py").read_text())
        self.assertIn("function sweepPointCount(start,end,step)",html)
        self.assertIn("steps × ",html)
        self.assertIn('current_step||0',html)
        monitor=(LAB/"tag_monitor.py").read_text()
        self.assertIn("estimate_robot_pose",monitor)
        self.assertIn("combine_robot_pose_estimates",monitor)
        self.assertIn("recent_robot_pose_samples",monitor)
        self.assertIn("interpolate_robot_pose",(LAB/"tag_math.py").read_text())
        self.assertIn("Plotly.react",html)
        self.assertIn('id="distanceChart" class="sc-plotly-chart"',html)
        self.assertIn('id="headingChart" class="sc-plotly-chart"',html)
        self.assertNotIn('<canvas id="distanceChart"',html)
        self.assertNotIn('<canvas id="headingChart"',html)
        self.assertIn('body.sc-camera #tagCharts{',html)
        self.assertIn('grid-column:1;grid-row:2;grid-template-columns:minmax(0,1fr)',html)
        self.assertIn('grid-template-columns:minmax(0,4fr) minmax(0,3fr)',html)
        self.assertIn('grid-column:2;grid-row:2',html)
        self.assertIn('grid-template-columns:minmax(0,1fr) minmax(0,1fr) minmax(0,3fr) minmax(0,3fr)',html)
        self.assertIn('#tagGeometryCard{order:1}',html)
        self.assertIn('#cameraSettingsCard{order:2}',html)
        self.assertIn('#imageCard{order:3}',html)
        self.assertIn('#cpuCard{order:4}',html)
        self.assertIn('align-items:stretch',html)
        self.assertIn('sc-camera-settings .sc-fields-two',html)
        self.assertIn('grid-template-columns:repeat(2,minmax(0,1fr))',html)
        self.assertIn('class="sc-cpu-tables"',html)
        self.assertIn('<caption>Processes</caption>',html)
        self.assertIn('<caption>AprilTag pipeline</caption>',html)
        self.assertIn('id="applyAllTags" class="primary">Apply</button>',html)
        self.assertNotIn('>Apply AprilTags geometry</button>',html)
        self.assertIn('id="moveRobot" class="primary">Apply</button>',html)
        for key in ("alignTag1","alignTag2","alignTag3","tagRgbResolution",
                    "tagRgbFps","tagPreviewResolution","tagPreviewFps",
                    "tagTargetId","tagRgbFrames","tagPairedFrames","tagUnpairedFrames",
                    "tagDetectorMessages","tagDetectedFrames","tagPoseSamples",
                    "tagCameraInfoState","tagMeasuredRange","tagTfMessages",
                    "tagTfRejected","tagTfLastChild","tagTfImageFrame","tagTfParentFrame"):
            self.assertIn(f'id="{key}"',html)
        self.assertIn('grid-template-columns:repeat(3,minmax(0,1fr))',html)
        self.assertIn('grid-template-columns:repeat(4,minmax(0,1fr))',html)
        self.assertIn('grid-template-columns:minmax(0,4fr) minmax(0,3fr)',html)
        self.assertIn('function alignRobotToTag(id)',html)
        self.assertNotIn('$("tagMeasurements").textContent',html)
        self.assertIn('["gz", "model", "-m", "camera_rig", "--pose"]',
                      (LAB/"backend/runtime.py").read_text())
        runtime=(LAB/"backend/runtime.py").read_text()
        self.assertIn("class GazeboPoseClient:",runtime)
        self.assertIn("self._get_gazebo_pose_client().set_pose(",runtime)
        worker=(LAB/"gazebo_pose_worker.py").read_text()
        self.assertIn('SERVICE = "/world/camera_lab/set_pose/blocking"',worker)
        self.assertIn('POSE_TOPIC = "/world/camera_lab/pose/info"',worker)
        self.assertIn('"verified": True',worker)
        self.assertNotIn("from gz.transport13 import Node",runtime)
        self.assertIn('if(!node.children.length&&!node.textContent.trim())node.remove()',html)
        for endpoint in ("/api/tag/start","/api/tag/pose","/api/tag/noise",
                         "/api/tag/sweep","/api/tag/cancel","/api/tag/image"):
            self.assertIn(endpoint,((LAB/"server.py").read_text() + (LAB/"backend/runtime.py").read_text() + (LAB/"http_api.py").read_text())+html)
        if shutil.which("node"):
            code=html.split("<script>",1)[1].split("</script>",1)[0]
            with tempfile.TemporaryDirectory() as td:
                file=Path(td)/"app.js"
                file.write_text(code)
                subprocess.run(["node","--check",str(file)],check=True)


if __name__=="__main__":
    unittest.main()
