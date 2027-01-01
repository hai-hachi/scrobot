"""Offline contracts for standalone SCROBOT YOLO Lab (no ROS/Gazebo required)."""
from __future__ import annotations

import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[4]
LAB = ROOT / "tools/labs/yolo_lab"
sys.path.insert(0, str(ROOT / "tools/labs"))
sys.path.insert(0, str(ROOT / "tools/labs/camera_lab"))
sys.path.insert(0, str(LAB))

from shared import lab_configs
import modes
from yolo_lab.backend import runtime as server
import world
from lighting_source import calibration
from yolo_settings import DEFAULT, validate


class YoloLabTests(unittest.TestCase):
    def test_own_yaml_and_shared_camera_yaml_do_not_publish_to_production(self):
        self.assertEqual(lab_configs.path_for("yolo").name, "yolo_lab.yaml")
        self.assertEqual(lab_configs.path_for("camera").name, "camera_lab.yaml")
        produced = [
            ROOT/"src/scrobot_simulation/worlds/badminton_court.sdf",
            ROOT/"src/scrobot_simulation/config/camera_calibration.yaml",
            ROOT/"src/scrobot_perception/config/yolo_shuttle_detector.yaml",
        ]
        before = {p: p.read_bytes() for p in produced}
        with tempfile.TemporaryDirectory() as td:
            a = Path(td)/"camera.yaml"
            b = Path(td)/"yolo.yaml"
            lab_configs.save("camera", modes.DEFAULT, a, modes.validate)
            lab_configs.save("yolo", DEFAULT, b, validate)
            self.assertEqual(lab_configs.read("camera", a), modes.DEFAULT)
            self.assertEqual(lab_configs.read("yolo", b), validate(DEFAULT))
            with self.assertRaisesRegex(ValueError, "not a supported"):
                lab_configs.read("yolo", a)
        for file, original in before.items():
            self.assertEqual(file.read_bytes(), original)

    def test_yolo_config_safety(self):
        self.assertEqual(validate(DEFAULT), {**DEFAULT,
            "robot_x": 2.0, "robot_y": 0.0, "robot_yaw": 0.0,
            "positive_fraction": .85, "confidence": .1})
        for change in (
            {"shuttle_count": 0},
            {"dataset_images": 10},
            {"batch": -1},
            {"imgsz": 650},
            {"confidence": float("nan")},
            {"seed": True},
            {"rect": "true"},
            {"mosaic": -0.1},
            {"mosaic": 1.5},
            {"optimizer": "untrusted"},
            {"patience": -1},
            {"unknown": "unsafe"},
        ):
            with self.assertRaises(ValueError):
                validate({**DEFAULT, **change})

    def test_real_shuttle_court_uses_saved_lighting_and_camera_mode(self):
        lights = calibration()
        with tempfile.TemporaryDirectory() as td:
            path = Path(td)/"world.sdf"
            output, manifest = world.build(
                {**modes.DEFAULT, "color": "1920x1080", "color_fps": 30,
                 "depth_enabled": False},
                {**DEFAULT, "shuttle_count": 7, "seed": 77},
                path, lighting=lights)
            self.assertEqual(output, str(path))
            scene = ET.parse(path).getroot().find("world")
            self.assertEqual(scene.get("name"), "yolo_lab")
            self.assertEqual(len(scene.findall("light")),
                             lights["lights"]["rows"] * lights["lights"]["cols"])
            self.assertEqual(sum(x.findtext("cast_shadows")=="true"
                                 for x in scene.findall("light")),
                             lights["lights"]["shadow_count"])
            static = {m.get("name") for m in scene.findall("model")}
            for expected in ("court_floor", "court_markings",
                             "net_assembly", "simulation_safety_boundary",
                             "camera_rig"):
                self.assertIn(expected, static)
            self.assertNotIn("target", static)
            self.assertNotIn("court_apriltags", static)
            # ElementTree XPath has no starts-with predicate.
            shuttles = [m for m in scene.findall("model")
                        if m.get("name", "").startswith("yolo_shuttle_")]
            self.assertEqual(len(shuttles), 7)
            for s in shuttles:
                self.assertEqual(s.findtext("static"), "false")
                self.assertEqual(s.findtext(
                    ".//visual/geometry/mesh/uri"),
                    "model://shuttle/meshes/shuttle.STL")
                self.assertIsNotNone(s.find(".//collision"))
            sensor = scene.find(
                "./model[@name='camera_rig']/link/sensor[@name='color']")
            self.assertEqual(sensor.findtext("camera/image/width"),"1920")
            self.assertEqual(sensor.findtext("update_rate"),"30")
            self.assertEqual(len(scene.findall(".//sensor")),1)
            floor = scene.find("./model[@name='court_floor']")
            box = floor.find(
                ".//collision[@name='floor_collision']/geometry/box/size")
            dx, dy, _ = map(float, box.text.split())
            self.assertAlmostEqual(dx, 15.4+2*lights["venue"]["clearance_x"])
            self.assertAlmostEqual(dy, 7.2+2*lights["venue"]["clearance_y"])
            self.assertEqual(manifest["dataset_labels_created"],False)
            self.assertEqual(len(manifest["shuttles"]),7)
            self.assertEqual(json.loads(
                (Path(td)/"scene_manifest.json").read_text())["yolo"]["seed"],77)

    def test_spawn_modes_weights_and_static_freeze(self):
        from distribution import sample
        from settle import parse_poses
        for mode in ("single", "random", "cluster", "mixed"):
            cfg = validate({**DEFAULT, "spawn_mode": mode, "shuttle_count": 13})
            points = sample(cfg)
            self.assertEqual(len(points), 1 if mode == "single" else 13)
            self.assertEqual(points, sample(cfg))
        cfg = validate({**DEFAULT, "spawn_mode": "cluster", "shuttle_count": 7})
        with tempfile.TemporaryDirectory() as td:
            placements = {f"yolo_shuttle_{i:03d}":(0.0,0.0,0.05,0.0,0.7071,0.0,0.7071)
                          for i in range(7)}
            _, manifest = world.build(modes.DEFAULT, cfg, Path(td)/"static.sdf",
                                      lighting=calibration(), settled_poses=placements)
            self.assertTrue(manifest["settled_static"])
            doc = ET.parse(Path(td)/"static.sdf")
            self.assertEqual(len(doc.findall(".//model[@static='true']")), 0)
            shuttles = [m for m in doc.findall(".//model")
                        if m.get("name", "").startswith("yolo_shuttle_")]
            self.assertEqual(len(shuttles), 7)
            self.assertTrue(all(m.findtext("static") == "true" for m in shuttles))
        pose_payload = ('pose { name: "yolo_shuttle_000" '
                        'position { x: 1.5 y: 2 z: 0.08 } '
                        'orientation { w: 1 } }')
        self.assertAlmostEqual(
            parse_poses(pose_payload, {"yolo_shuttle_000"})["yolo_shuttle_000"][0],
            1.5)

    def test_spawn_geometry_is_sourced_from_production_yaml(self):
        import yaml
        from distribution import geometry, sample
        source = ROOT/"src/scrobot_simulation/config/shuttle_spawn.yaml"
        documented = yaml.safe_load(source.read_text(encoding="utf-8"))
        g = geometry()
        self.assertEqual(g["court"]["length"], documented["court"]["length"])
        self.assertEqual(g["court"]["width"], documented["court"]["width"])
        self.assertEqual(g["court"]["margin"], documented["court"]["margin"])
        self.assertEqual(g["cluster"]["sigma_x"], documented["cluster"]["sigma_x"])
        self.assertEqual(g["cluster"]["sigma_y"], documented["cluster"]["sigma_y"])
        self.assertEqual(g["cluster"]["line_x"],
                         list(documented["cluster"]["line_x"].values()))
        self.assertEqual(g["single"]["pitch"], documented["single"]["pitch"])
        self.assertEqual(g["spawn"]["height"], documented["spawn"]["height"])
        self.assertEqual(DEFAULT["cluster_weights"], documented["cluster"]["weights"])
        # Old saved lab copies of dimensions are accepted, but ignored.
        migrated = validate({**DEFAULT, "single_x": 5.0,
                             "cluster_sigma_y": 3.0,
                             "cluster_line_x": [0]*7})
        self.assertNotIn("single_x", migrated)
        self.assertNotIn("cluster_line_x", migrated)
        self.assertNotIn("cluster_sigma_y", migrated)
        self.assertEqual(sample({**migrated, "spawn_mode": "single"})[0][:2],
                         (documented["single"]["x"], documented["single"]["y"]))
        with tempfile.TemporaryDirectory() as td:
            custom = dict(documented)
            custom["single"] = {**custom["single"], "x": 1.2, "y": -0.5}
            custom["court"] = {**custom["court"], "length": 14.0}
            path = Path(td)/"spawn.yaml"
            path.write_text(yaml.safe_dump(custom))
            custom_geometry = geometry(path)
            self.assertEqual(custom_geometry["court"]["length"], 14.0)
            self.assertEqual(sample({**migrated,"spawn_mode":"single"},
                                    custom_geometry)[0][:2], (1.2,-0.5))

    def test_scene_and_dataset_workspaces_follow_shared_lab_layout(self):
        page = (LAB/"index.html").read_text()
        spawn = page.index('<section class="card sc-span-2" id="shuttleSpawnCard">')
        cluster = page.index('<section class="card sc-span-2" id="clusterControls">')
        robot = page.index('<section class="card sc-span-4 sc-positioner" id="robotPositionerCard">')
        preview = page.index('<section class="card sc-span-4" id="robotRgbCard">')
        dataset = page.index('<section class="card" id="datasetCaptureCard">')
        dataset_preview = page.index('<section class="card" id="datasetPreviewCard">')
        self.assertLess(spawn, cluster)
        self.assertLess(cluster, robot)
        self.assertLess(robot, preview)
        self.assertLess(preview, dataset)
        self.assertLess(dataset, dataset_preview)
        self.assertIn('id="sceneWorkspace"', page)
        self.assertIn("loadSavedYolo(status)", page)
        self.assertIn("const loadedSavedYaml=loadSavedYolo(status)", page)
        self.assertIn("body.sc-yolo #shuttleSpawnCard .yolo-shuttle-fields", page)
        self.assertNotIn('id="configStatus"', page)
        self.assertNotIn('id="cameraFile"', page)
        self.assertNotIn("Configuration · Camera YAML", page)
        self.assertNotIn("/home/sea/scrobot_ws/tools/labs/configs/labs/camera_lab.yaml", page)
        self.assertIn('id="sceneStatus"', page)
        self.assertIn('id="loadYoloYaml"', page)
        self.assertIn('id="restartScene"', page)
        self.assertIn('id="robotPoseFields"', page)
        self.assertLess(page.index('<svg id="robotPoseMap"'), page.index('id="robotPoseFields"'))
        self.assertIn('class="map sc-court-viewport"', page)
        self.assertNotIn('<th>Line X (m)</th>', page)
        self.assertNotIn('id="scenePosePreview"', page)
        self.assertNotIn('<h2>Integrated workflow from the original', page)
        self.assertIn("renderSpawnGeometry(s.spawn_geometry)", page)
        self.assertIn("window.SCCourtMap.drawSurface($(\"courtSurface\")", page)
        self.assertIn("window.SCCourtMap.drawPoseMarker(", page)

    def test_dataset_metrics_inspection_and_training_use_card_layouts(self):
        page = (LAB/"index.html").read_text(encoding="utf-8")
        self.assertIn('id="captureTimingMetrics"', page)
        for key in ("timingTeleport", "timingTrigger", "timingWaitRgb",
                    "timingLabel", "timingWrite", "timingPreview"):
            self.assertIn(f'id="{key}"', page)
        self.assertIn('id="inspectionMetrics"', page)
        for key in ("inspectionOutcome", "inspectionTrainImages",
                    "inspectionValImages", "inspectionTestImages",
                    "inspectionNegativeImages"):
            self.assertIn(f'id="{key}"', page)
        self.assertIn('<div class="inspector-findings">', page)
        self.assertIn('<h3 id="inspectorFindingsHeading">Inspector findings</h3>', page)
        self.assertNotIn('<details class="inspector-findings"', page)
        self.assertIn('id="labelDetails"', page)
        self.assertIn('body.sc-yolo .inspector-findings>h3', page)
        self.assertIn('body.sc-yolo #inspectionWorkspace #labelDetails', page)
        self.assertIn('margin:0;padding:10px;overflow:auto;overscroll-behavior:contain', page)
        self.assertIn('<select id="inspectSamples">', page)
        self.assertNotIn('id="stopInspect"', page)
        self.assertIn('saveAndLoadStages', page)
        self.assertNotIn('Save Settings</button>', page)
        self.assertIn('id="trainingWorkspace"', page)
        self.assertIn('id="availableModelsCard"', page)
        self.assertIn('id="trainModel"', page)
        self.assertIn('<div class="trainer-findings">', page)
        self.assertIn('<h3 id="trainerFindingsHeading">Trainer / model import logs</h3>', page)
        self.assertNotIn('<summary>Trainer / model import logs</summary>', page)
        self.assertIn('id="trainingLog"', page)
        self.assertIn('body.sc-yolo .trainer-findings>h3', page)
        self.assertIn('body.sc-yolo #trainingWorkspace #trainingLog', page)
        self.assertIn('margin:0;padding:10px;overflow:auto;overscroll-behavior:contain', page)
        self.assertIn('#inspectionWorkspace>.card', page)
        self.assertIn('grid-column:span 6!important', page)
        self.assertIn('#trainingWorkspace>.card', page)
        # Fine-tuning and model management use compact 3/12 columns;
        # the training progress/log card gets the remaining 6/12 columns.
        self.assertIn(
            'body.sc-yolo #trainingWorkspace>.fine-tune-card,\n'
            'body.sc-yolo #trainingWorkspace>#availableModelsCard '
            '{grid-column:span 3!important}', page)
        self.assertIn(
            'body.sc-yolo #trainingWorkspace>.training-progress-card '
            '{grid-column:span 6!important}', page)
        self.assertIn('grid-template-columns:repeat(12,minmax(0,1fr))!important', page)
        self.assertIn('grid-column:1/-1!important', page)
        self.assertIn('grid-template-columns:repeat(6,minmax(0,1fr))', page)
        self.assertIn('grid-template-columns:repeat(5,minmax(0,1fr))', page)
        self.assertIn('overflow:auto;overscroll-behavior:contain', page)
        self.assertNotIn('"Structural PASS · "', page)

    def test_dataset_selection_is_shared_by_inspection_and_training(self):
        page = (LAB/"index.html").read_text()
        self.assertIn('id="deleteAllDatasets"', page)
        self.assertIn('id="datasetManagerStatus"', page)
        self.assertIn('id="trainingDatasetSelection"', page)
        self.assertIn('post("/api/dataset/select",{dataset:id})', page)
        self.assertIn('renderDatasetRows(w.datasets||[],w.selected_dataset||"",datasetBusy||busy)', page)
        self.assertIn('!last?.workflow?.selected_dataset', page)
        for removed in ('id="datasetList"','id="datasetSelectAll"','id="datasetRename"',
                        'id="renameDataset"','id="deleteDataset"'):
            self.assertNotIn(removed, page)

    def test_seed_reproducibility_and_independent_camera_fps(self):
        lights = calibration()
        with tempfile.TemporaryDirectory() as td:
            first, one = world.build(modes.DEFAULT, DEFAULT, Path(td)/"a/world.sdf",
                                     lighting=lights)
            second, two = world.build(modes.DEFAULT, DEFAULT, Path(td)/"b/world.sdf",
                                      lighting=lights)
            self.assertEqual(one["shuttles"],two["shuttles"])
            self.assertEqual(one["camera"],modes.DEFAULT)
            self.assertEqual(two["yolo"],validate(DEFAULT))

    def test_camera_stream_readiness_is_independent_of_scene_settling(self):
        camera = {**modes.DEFAULT, "color": "1920x1080", "color_fps": 30,
                  "depth_enabled": False}
        yolo = validate(DEFAULT)
        def source(name):
            return {"camera": camera, "yolo": yolo}.get(name)

        class Process:
            pid = 12345
            def poll(self):
                return None

        with tempfile.TemporaryDirectory() as td:
            output = Path(td)
            (output/"meter.json").write_text(json.dumps({
                "updated_wall": server.time.time(),
                "streams": {"color": {
                    "frames": 318, "last_age_s": 0.15,
                    "resolution": [1920, 1080], "wall_fps": 30.0,
                    "sim_fps": 7.5, "mb_s": 124.4,
                    "last_stamp_sim_s": 12.5,
                }},
            }))
            with (mock.patch.object(server, "OUTPUT", output),
                  mock.patch.object(server, "read_lab", side_effect=source),
                  mock.patch.object(server, "lighting_calibration",
                                    return_value=calibration())):
                lab = server.Lab()
                lab.phase = "settling"
                lab.started_at = server.time.time() - 75
                lab.started_monotonic = server.time.monotonic() - 75
                lab.processes = {
                    name: Process() for name in
                    ("gazebo", "image_bridge", "meter", "preview")
                }
                lab.workflow.progress = mock.Mock(return_value={})
                status = lab.status()

        self.assertEqual(status["phase"], "settling")
        self.assertTrue(status["runtime_contract"]["readiness"]["checks"]
                        ["camera_stream"]["ready"])
        self.assertEqual(status["runtime_contract"]["state"], "ready")
        self.assertFalse(status["runtime_contract"]["readiness"]["checks"]
                         ["scene_settle"]["required"])

    def test_camera_stream_readiness_requires_a_fresh_frame(self):
        camera = {**modes.DEFAULT, "depth_enabled": False}
        yolo = validate(DEFAULT)
        def source(name):
            return {"camera": camera, "yolo": yolo}.get(name)

        class Process:
            pid = 12345
            def poll(self):
                return None

        with tempfile.TemporaryDirectory() as td:
            output = Path(td)
            (output/"meter.json").write_text(json.dumps({
                "updated_wall": server.time.time(),
                "streams": {"color": {"frames": 318, "last_age_s": 3.4}},
            }))
            with (mock.patch.object(server, "OUTPUT", output),
                  mock.patch.object(server, "read_lab", side_effect=source),
                  mock.patch.object(server, "lighting_calibration",
                                    return_value=calibration())):
                lab = server.Lab()
                lab.phase = "streaming"
                lab.started_at = server.time.time() - 75
                lab.started_monotonic = server.time.monotonic() - 75
                lab.processes = {
                    name: Process() for name in
                    ("gazebo", "image_bridge", "meter", "preview")
                }
                lab.workflow.progress = mock.Mock(return_value={})
                status = lab.status()

        check = status["runtime_contract"]["readiness"]["checks"]["camera_stream"]
        self.assertFalse(check["ready"])
        self.assertIn("stale", check["message"].lower())
        self.assertEqual(status["phase"], "starting")
        self.assertEqual(status["runtime_contract"]["state"], "degraded")

    def test_dead_camera_meter_is_a_required_runtime_dependency(self):
        camera = {**modes.DEFAULT, "depth_enabled": False}
        yolo = validate(DEFAULT)
        def source(name):
            return {"camera": camera, "yolo": yolo}.get(name)

        class Process:
            pid = 12345
            def __init__(self, code=None):
                self.code = code
            def poll(self):
                return self.code

        with tempfile.TemporaryDirectory() as td:
            output = Path(td)
            (output/"meter.json").write_text(json.dumps({
                "updated_wall": server.time.time(),
                "streams": {"color": {"frames": 10, "last_age_s": 0.1}},
            }))
            with (mock.patch.object(server, "OUTPUT", output),
                  mock.patch.object(server, "read_lab", side_effect=source),
                  mock.patch.object(server, "lighting_calibration",
                                    return_value=calibration())):
                lab = server.Lab()
                lab.phase = "starting"
                lab.started_at = server.time.time() - 75
                lab.started_monotonic = server.time.monotonic() - 75
                lab.processes = {
                    "gazebo": Process(),
                    "image_bridge": Process(),
                    "meter": Process(1),
                    "preview": Process(),
                }
                lab.workflow.progress = mock.Mock(return_value={})
                status = lab.status()

        meter_check = status["runtime_contract"]["readiness"]["checks"]["camera_meter"]
        self.assertFalse(meter_check["ready"])
        self.assertIn("meter.log", meter_check["message"])
        self.assertEqual(status["runtime_contract"]["state"], "degraded")

    def test_dataset_capture_mode_does_not_require_inspection_meter_or_preview(self):
        camera = {**modes.DEFAULT, "depth_enabled": False}
        yolo = validate(DEFAULT)

        def source(name):
            return {"camera": camera, "yolo": yolo}.get(name)

        class Process:
            pid = 12345
            def poll(self):
                return None

        with tempfile.TemporaryDirectory() as td:
            with (mock.patch.object(server, "OUTPUT", Path(td)),
                  mock.patch.object(server, "read_lab", side_effect=source),
                  mock.patch.object(server, "lighting_calibration",
                                    return_value=calibration())):
                lab = server.Lab()
                lab.runtime_mode = "dataset"
                lab.phase = "generating_dataset"
                lab.processes = {
                    name: Process() for name in
                    ("gazebo", "image_bridge", "info_bridge", "pose_service_bridge", "capture")
                }
                lab.workflow.progress = mock.Mock(return_value={})
                status = lab.status()

        checks = status["runtime_contract"]["readiness"]["checks"]
        self.assertEqual(status["runtime_mode"], "dataset")
        self.assertEqual(status["runtime_contract"]["state"], "ready")
        self.assertFalse(checks["camera_meter"]["required"])
        self.assertFalse(checks["camera_stream"]["required"])
        self.assertTrue(checks["info_bridge"]["required"])
        self.assertTrue(checks["info_bridge"]["ready"])
        self.assertTrue(checks["pose_service_bridge"]["required"])
        self.assertTrue(checks["pose_service_bridge"]["ready"])
        self.assertTrue(checks["dataset_capture"]["required"])
        self.assertTrue(checks["dataset_capture"]["ready"])
        self.assertNotIn("meter", status["processes"])
        self.assertNotIn("preview", status["processes"])

    def test_dataset_capture_mode_requires_pose_service_bridge(self):
        camera = {**modes.DEFAULT, "depth_enabled": False}
        yolo = validate(DEFAULT)

        def source(name):
            return {"camera": camera, "yolo": yolo}.get(name)

        class Process:
            pid = 12345
            def __init__(self, code=None):
                self.code = code
            def poll(self):
                return self.code

        with tempfile.TemporaryDirectory() as td:
            with (mock.patch.object(server, "OUTPUT", Path(td)),
                  mock.patch.object(server, "read_lab", side_effect=source),
                  mock.patch.object(server, "lighting_calibration",
                                    return_value=calibration())):
                lab = server.Lab()
                lab.runtime_mode = "dataset"
                lab.phase = "generating_dataset"
                lab.started_at = server.time.time() - 75
                lab.started_monotonic = server.time.monotonic() - 75
                lab.processes = {
                    "gazebo": Process(),
                    "image_bridge": Process(),
                    "info_bridge": Process(),
                    "capture": Process(),
                }
                lab.workflow.progress = mock.Mock(return_value={})
                status = lab.status()

        check = status["runtime_contract"]["readiness"]["checks"]["pose_service_bridge"]
        self.assertTrue(check["required"])
        self.assertFalse(check["ready"])
        self.assertIn("pose_service_bridge.log", check["message"])
        self.assertEqual(status["runtime_contract"]["state"], "degraded")

    def test_dataset_capture_mode_reports_a_failed_collector(self):
        camera = {**modes.DEFAULT, "depth_enabled": False}
        yolo = validate(DEFAULT)

        def source(name):
            return {"camera": camera, "yolo": yolo}.get(name)

        class Process:
            pid = 12345
            def __init__(self, code=None):
                self.code = code
            def poll(self):
                return self.code

        with tempfile.TemporaryDirectory() as td:
            with (mock.patch.object(server, "OUTPUT", Path(td)),
                  mock.patch.object(server, "read_lab", side_effect=source),
                  mock.patch.object(server, "lighting_calibration",
                                    return_value=calibration())):
                lab = server.Lab()
                lab.runtime_mode = "dataset"
                lab.phase = "generating_dataset"
                lab.started_at = server.time.time() - 75
                lab.started_monotonic = server.time.monotonic() - 75
                lab.processes = {
                    "gazebo": Process(),
                    "image_bridge": Process(),
                    "info_bridge": Process(),
                    "capture": Process(2),
                }
                lab.workflow.progress = mock.Mock(return_value={})
                status = lab.status()

        check = status["runtime_contract"]["readiness"]["checks"]["dataset_capture"]
        self.assertFalse(check["ready"])
        self.assertIn("capture.log", check["message"])
        self.assertEqual(status["runtime_contract"]["state"], "degraded")

    def test_status_caches_spawn_geometry_and_reloads_changed_source(self):
        camera = {**modes.DEFAULT, "depth_enabled": False}
        yolo = validate(DEFAULT)

        def source(name):
            return {"camera": camera, "yolo": yolo}.get(name)

        with tempfile.TemporaryDirectory() as td:
            output = Path(td)
            spawn_config = output / "shuttle_spawn.yaml"
            spawn_config.write_text("initial source", encoding="utf-8")
            initial_geometry = {"revision": "initial"}
            changed_geometry = {"revision": "changed"}

            with (
                mock.patch.object(server, "OUTPUT", output),
                mock.patch.object(server, "SPAWN_CONFIG", spawn_config),
                mock.patch.object(
                    server, "spawn_geometry",
                    side_effect=[initial_geometry, changed_geometry],
                ) as load_geometry,
                mock.patch.object(server, "read_lab", side_effect=source),
                mock.patch.object(
                    server, "lighting_calibration",
                    return_value=calibration(),
                ),
            ):
                lab = server.Lab()
                lab.workflow.progress = mock.Mock(return_value={})

                first = lab.status()
                self.assertEqual(first["spawn_geometry"], initial_geometry)
                for _ in range(5):
                    repeated = lab.status()

                # The status endpoint polls the source-file metadata, but does
                # not reparse unchanged shuttle_spawn.yaml on every request.
                load_geometry.assert_called_once_with()
                self.assertEqual(repeated["spawn_geometry"], initial_geometry)

                spawn_config.write_text(
                    "changed source content with a new revision", encoding="utf-8")
                refreshed = lab.status()

                self.assertEqual(load_geometry.call_count, 2)
                self.assertEqual(refreshed["spawn_geometry"], changed_geometry)


    def test_run_uses_saved_yaml_only_and_raw_meter_not_apriltags(self):
        camera = {**modes.DEFAULT, "color":"1920x1080", "color_fps":30,
                  "depth_enabled":False}
        yolo = {**DEFAULT, "seed":111, "shuttle_count":3}
        def source(name):
            return {"camera":camera,"yolo":yolo}.get(name)
        calls = []
        with tempfile.TemporaryDirectory() as td:
            with (mock.patch.object(server,"OUTPUT",Path(td)),
                  mock.patch.object(server,"read_lab",side_effect=source)):
                lab = server.Lab()
                with mock.patch.object(
                    lab, "launch", side_effect=lambda name,cmd:calls.append((name,cmd))):
                    result = lab.start()
                self.assertEqual([name for name,_ in calls],
                    ["gazebo","image_bridge","meter","preview"])
                self.assertIn("gz",calls[0][1])
                self.assertEqual(calls[0][1][:3],["gz","sim","-r"])
                self.assertNotIn("apriltag",str(calls).lower())
                self.assertNotIn("yolo_shuttle_detector",str(calls).lower())
                self.assertEqual(result["camera"],camera)
                self.assertEqual(result["shuttles"],3)
                self.assertEqual(lab.runtime_mode,"inspection")
                self.assertEqual(lab.environment()["ROS_DOMAIN_ID"],"83")
                self.assertTrue(str(Path(td)/"world.sdf") in calls[0][1])
                lab.stop()
            with (mock.patch.object(server,"OUTPUT",Path(td)),
                  mock.patch.object(server,"read_lab",
                                    side_effect=lambda _:None)):
                lab=server.Lab()
                with self.assertRaisesRegex(ValueError,"Save Camera Lab YAML"):
                    lab.start()

    def test_tunable_settings_live_in_respective_tabs(self):
        page=(LAB/"index.html").read_text(encoding="utf-8")
        scene=page.split('<div id="yoloPane" hidden>',1)[1].split(
            '<div id="datasetPane" hidden>',1)[0]
        dataset=page.split('<div id="datasetPane" hidden>',1)[1].split(
            '<div id="trainPane" hidden>',1)[0]
        train=page.split('<div id="trainPane" hidden>',1)[1].split(
            '<div id="comparePane" hidden>',1)[0]
        comparison=page.split('<div id="comparePane" hidden>',1)[1]
        for setting in ("dataset_images","positive_fraction"):
            self.assertIn(f'id="{setting}"',dataset)
            self.assertNotIn(f'id="{setting}"',scene)
        for setting in ("epochs","batch","imgsz","learning_rate",
                        "optimizer","patience","mosaic","rect"):
            self.assertIn(f'id="{setting}"',train)
            self.assertNotIn(f'id="{setting}"',scene)
        for setting in ("validation_imgsz","validation_batch","confidence","live_imgsz"):
            self.assertIn(f'id="{setting}"',comparison)
        for control in ("loadYoloYaml","saveYolo","publishModelControl",
                        "publishModel","publishModelButton","datasetChecks",
                        "deleteAllDatasets","datasetManagerStatus",
                        "trainingDatasetSelection","modelChecks","deleteSelectedModels",
                        "deleteAllModels","modelManagerStatus","compareModelA","compareModelB",
                        "compareValidate","compareStartLive","compareStop",
                        "cmpAPlotConfusion","cmpAPlotConfusionNormalized",
                        "cmpAPlotPR","cmpAPlotF1","cmpAPlotPrecision","cmpAPlotRecall",
                        "cmpBPlotConfusion","cmpBPlotConfusionNormalized",
                        "cmpBPlotPR","cmpBPlotF1","cmpBPlotPrecision","cmpBPlotRecall"):
            self.assertIn(f'id="{control}"',page)
        for control in ("loadYoloYaml","saveYolo"):
            self.assertEqual(page.count(f'id="{control}"'),1)
        for obsolete in ("loadDatasetYaml","loadTrainingYaml","loadComparisonYaml",
                         "saveDatasetSettings","saveTrainingSettings",
                         "saveComparisonSettings"):
            self.assertNotIn(f'id="{obsolete}"',page)
        self.assertIn("const config=yoloForm()",page)
        self.assertIn('post("/api/config/yolo/save",config)',page)
        self.assertIn("const configGroup=group(null,[",page)
        self.assertIn("if(publishControl)actions.append(publishControl)",page)
        self.assertNotIn('id="saveValidationSettings"',page)
        self.assertNotIn('id="saveLiveSettings"',page)
        self.assertNotIn('id="comparisonPlot"',page)
        self.assertNotIn('id="confusionKind"',page)
        self.assertNotIn('id="curveKind"',page)
        self.assertNotIn("Dataset, training and inference defaults",page)
        self.assertNotIn('id="baselineChoice"',page)
        self.assertNotIn('id="tabLive"',page)
        self.assertNotIn('id="tabValidate"',page)
        self.assertIn('id="tabCompare"',page)
        self.assertIn("#comparePane .grid{grid-template-columns:repeat(2,minmax(0,1fr))",page)
        for route in ("/api/datasets/delete-selected","/api/dataset/rename",
                      "/api/models/delete-selected","/api/model/rename",
                      "/api/compare/live","/api/compare/validate",
                      "/api/compare-plot"):
            self.assertIn(route,page)

    def test_ui_tabs_and_browser_js_are_valid(self):
        page = (LAB/"index.html").read_text()
        ui = page.split("<!-- SCROBOT_LAB_LAYOUT_BEGIN -->",1)[0]
        for key in ("tabYolo","tabDataset","tabTrain","tabCompare",
                    "shuttle_count","saveYolo","startScene","stopScene",
                    "restartScene","rgbWall","rgbSim","preview","toggleGui",
                    "lightingInfo","courtSurface","robotPose","sceneStatus",
                    "loadYoloYaml","spawnSourceInfo"):
            self.assertIn(f'id="{key}"',ui)
        for removed in ('id="tabCamera"','id="cameraPane"',
                        "Shared D435i camera modes",'id="saveCamera"',
                        'id="depth_enabled"',"cameraForm(","loadCamera(",
                        "function fillSelect(","Lab controls"):
            self.assertNotIn(removed,ui)
        self.assertIn('"/api/config/yolo/save"',ui)
        self.assertNotIn('"/api/config/camera/save"',ui)
        self.assertIn('"/api/scene/start"',ui)
        self.assertIn('"/court-map.js"',ui)
        self.assertIn('window.SCCourtMap.drawSurface($("courtSurface")',ui)
        self.assertIn('window.SCCourtMap.drawPoseMarker(',ui)
        self.assertIn("dataset_labels_created", (LAB/"world.py").read_text())
        self.assertNotIn('id="trainButton"',page)
        subprocess.run(["bash","-n",str(LAB/"start.sh")],check=True)
        if shutil.which("node"):
            script = page.split("<script>",1)[1].split("</script>",1)[0]
            with tempfile.TemporaryDirectory() as td:
                path = Path(td)/"ui.js"
                path.write_text(script)
                subprocess.run(["node","--check",str(path)],check=True)


if __name__=="__main__":
    unittest.main()
