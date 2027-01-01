"""Build dataset capture from the saved YOLO Scene layout."""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from world import build
from yolo_settings import validate as validate_yolo
from modes import validate as validate_camera

HERE = Path(__file__).resolve().parent
RIG_SDF = HERE / "models/yolo_camera_rig/model.sdf"
SHUTTLE_SDF = HERE / "models/yolo_shuttle_visual/model.sdf"
CAMERA_HEIGHT = 0.28683059
CAMERA_PITCH = math.radians(15.0)
DISTRIBUTION_KEYS = (
    "spawn_mode", "shuttle_count", "seed", "random_density",
    "random_fraction", "cluster_weights",
)


def _pose_text(entry):
    values = (
        float(entry["x"]), float(entry["y"]), float(entry["z"]),
        float(entry["roll_rad"]), float(entry["pitch_rad"]),
        float(entry["yaw_rad"]),
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Scene manifest contains a non-finite shuttle pose")
    return " ".join(f"{value:.9f}" for value in values)


def _matching_scene_manifest(manifest, camera, yolo):
    if not isinstance(manifest, dict) or manifest.get("camera") != camera:
        return False
    scene_yolo = manifest.get("yolo")
    return (
        isinstance(scene_yolo, dict)
        and all(scene_yolo.get(key) == yolo.get(key) for key in DISTRIBUTION_KEYS)
    )


def build_dataset(camera, yolo, path, lighting=None, scene_manifest=None):
    """Create a triggered RGB world using the current matching Scene snapshot."""
    camera = validate_camera(camera)
    yolo = validate_yolo(yolo)
    target = Path(path)
    build(camera, yolo, target, lighting=lighting)

    source_manifest_path = target.parent / "scene_manifest.json"
    generated_manifest = json.loads(
        source_manifest_path.read_text(encoding="utf-8"))
    # A live matching Scene snapshot preserves the exact settled positions.
    selected_manifest = (
        scene_manifest if _matching_scene_manifest(scene_manifest, camera, yolo)
        else generated_manifest
    )
    shuttles = selected_manifest.get("shuttles")
    if (not isinstance(shuttles, list)
            or len(shuttles) != yolo["shuttle_count"]):
        raise ValueError("Scene manifest does not contain the configured shuttle layout")

    parsed = ET.parse(target)
    scene = parsed.getroot().find("world")
    if scene is None:
        raise ValueError("Dataset world has no SDF world element")
    scene.set("name", "yolo_dataset")
    for model in list(scene.findall("model")):
        name = model.get("name", "")
        if name.startswith("yolo_shuttle_") or name == "camera_rig":
            scene.remove(model)

    rig = ET.parse(RIG_SDF).getroot().find("model")
    if rig is None:
        raise ValueError("Triggered dataset camera rig is invalid")
    rig.set("name", "yolo_camera_rig")
    pose = rig.find("pose")
    if pose is None:
        pose = ET.SubElement(rig, "pose")
    pose_yolo = selected_manifest.get("yolo", {})
    robot_x = float(yolo["robot_x"])
    robot_y = float(yolo["robot_y"])
    robot_yaw = float(yolo["robot_yaw"])
    if selected_manifest is scene_manifest:
        robot_x = float(pose_yolo.get("robot_x", robot_x))
        robot_y = float(pose_yolo.get("robot_y", robot_y))
        robot_yaw = float(pose_yolo.get("robot_yaw", robot_yaw))
    pose.text = (
        f'{robot_x:.9f} {robot_y:.9f} {CAMERA_HEIGHT:.9f} '
        f'0 {CAMERA_PITCH:.12f} {math.radians(robot_yaw):.12f}'
    )

    sensor = rig.find("./link/sensor")
    if sensor is None:
        raise ValueError("Triggered dataset RGB sensor missing")
    update_rate = sensor.find("update_rate")
    if update_rate is None:
        update_rate = ET.SubElement(sensor, "update_rate")
    update_rate.text = str(camera["color_fps"])
    image = sensor.find("camera/image")
    if image is None:
        raise ValueError("Triggered dataset RGB image settings missing")
    width, height = camera["color"].split("x")
    image.find("width").text = width
    image.find("height").text = height
    scene.append(rig)

    shuttle_template = ET.parse(SHUTTLE_SDF).getroot().find("model")
    if shuttle_template is None:
        raise ValueError("Static visual shuttle model is invalid")
    for index, entry in enumerate(shuttles):
        expected_name = f"yolo_shuttle_{index:03d}"
        if entry.get("name") != expected_name:
            raise ValueError("Scene manifest shuttle names are invalid or duplicated")
        model = copy.deepcopy(shuttle_template)
        model.set("name", expected_name)
        static = model.find("static")
        if static is None:
            static = ET.SubElement(model, "static")
        static.text = "true"
        model_pose = model.find("pose")
        if model_pose is None:
            model_pose = ET.SubElement(model, "pose")
        model_pose.text = _pose_text(entry)
        scene.append(model)

    ET.indent(parsed.getroot(), space="  ")
    parsed.write(target, encoding="utf-8", xml_declaration=True)

    capture_manifest = {
        "schema_version": 1,
        "world": "yolo_dataset",
        "camera_entity": "yolo_camera_rig",
        "shuttle_count": len(shuttles),
        "shuttles": shuttles,
        "camera": camera,
        "source_scene_manifest": str(source_manifest_path),
        "scene_snapshot_reused": selected_manifest is scene_manifest,
        "scene_yolo": selected_manifest.get("yolo", yolo),
    }
    capture_path = target.parent / "dataset_scene_manifest.json"
    temporary_path = capture_path.with_suffix(".json.tmp")
    temporary_path.write_text(
        json.dumps(capture_manifest, indent=2, allow_nan=False) + "\n",
        encoding="utf-8")
    temporary_path.replace(capture_path)
    return str(target)
