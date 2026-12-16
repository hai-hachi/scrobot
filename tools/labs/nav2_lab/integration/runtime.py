"""Generate a single physical Planner + Tracker stack from existing lab owners.

No production YAML is overwritten. The SDF contains real collision geometry
for all configured scene objects, with the same animated cylinder plug-in as
the Planner Lab. The matching virtual occupancy is supplied to both costmaps.
"""
from copy import deepcopy
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET

import yaml

from integration.service import validate_settings, PLANNERS, DEFAULT
from planning.calibration import build_world, load_inputs
from planning.core import nav2_params as planner_nav2_params
from planning.map_builder import write_court_map
from planning.scene_grid import obstacle_positions
from tracking.configuration import generate as tracking_generate
from tracking.core import validate as tracker_validate
from shared.sim_speed import cap_world

ROOT = Path(__file__).resolve().parents[4]
PRODUCTION_NAV2 = ROOT / "src/scrobot_navigation/config/nav2_params.yaml"

# The actual control target remains (x, y, yaw) = goal exactly.
# Tolerances only determine when Nav2 may declare completion; exact zero
# is not physically achievable with sensor sampling and finite motors.
CONVERGENCE_POSITION_M = DEFAULT["completion_tolerance"]["position_m"]
CONVERGENCE_HEADING_DEG = DEFAULT["completion_tolerance"]["heading_deg"]


def configure_goal_convergence(params, completion_tolerance=None):
    """Apply Integration completion acceptance without changing Tracker tuning.

    The Tracker YAML is authoritative for RPP and all four SMC modes,
    including their optional initial/terminal heading controllers.
    """
    tolerance = completion_tolerance if completion_tolerance is not None else DEFAULT["completion_tolerance"]
    position_m = tolerance["position_m"]
    heading_rad = math.radians(tolerance["heading_deg"])
    values=params["controller_server"]["ros__parameters"]
    checker=values["goal_checker"]
    checker["xy_goal_tolerance"]=position_m
    checker["yaw_goal_tolerance"]=heading_rad
    checker["stateful"]=False
    # All RPP and SMC tuning (including rotate-to-heading, SMC initial
    # and terminal phase enable toggles, gains and phase tolerances) is
    # taken verbatim from the freshly saved Tracker Lab configuration.
    # Integration owns only its separate goal-checker acceptance criteria.
    # Silently forcing RPP or SMC heading options on would invalidate
    # the parameter comparison requested by the user.
    return params


def configure_rpp_collision_prediction(params, enabled):
    """Integration-only RPP override, never a saved Tracker parameter mutation."""
    if not isinstance(enabled, bool):
        raise ValueError("RPP collision prediction must be Boolean")
    params["controller_server"]["ros__parameters"]["RPP"][\
        "use_collision_detection"] = enabled
    return params


def world_with_wrench(world_path):
    """Load Gazebo Harmonic's persistent world-frame wrench system once."""
    document = ET.parse(world_path)
    world = document.getroot().find("world")
    if world is None or world.get("name") != "badminton_court":
        raise ValueError("Unexpected court world")
    if not any("ApplyLinkWrench" in (node.get("name") or "")
               for node in world.findall("plugin")):
        ET.SubElement(world, "plugin", {
            "filename": "gz-sim-apply-link-wrench-system",
            "name": "gz::sim::systems::ApplyLinkWrench",
        })
    # Instrument only the Integration world: each existing physical fixture
    # reports real Gazebo contacts. Planner and Tracker fixture models stay
    # untouched. All sensors share one ROS-bridged topic.
    for fixture in world.findall("model"):
        if not (fixture.get("name") or "").startswith("nav2_lab_"):
            continue
        link=fixture.find("link[@name='fixture']")
        if link is None or link.find("collision[@name='body_collision']") is None:
            raise ValueError("Integration fixture has no physical collision")
        if link.find("sensor[@name='fixture_contact']") is None:
            sensor=ET.SubElement(link,"sensor",{"name":"fixture_contact","type":"contact"})
            ET.SubElement(sensor,"always_on").text="true"
            ET.SubElement(sensor,"update_rate").text="100"
            ET.SubElement(sensor,"topic").text="/nav2_lab/integration/contacts"
            contact=ET.SubElement(sensor,"contact")
            ET.SubElement(contact,"collision").text="body_collision"
    # Required to publish actual fixture contact sensor messages in Gazebo.
    if not any("gz::sim::systems::Contact" in (node.get("name") or "")
               for node in world.findall("plugin")):
        ET.SubElement(world, "plugin", {
            "filename": "gz-sim-contact-system",
            "name": "gz::sim::systems::Contact",
        })
    ET.indent(document, space="  ")
    document.write(world_path, encoding="utf-8", xml_declaration=True)


def generate(settings, case, tracker, output, max_rtf):
    """Freeze all calibration and experiment inputs for a reproducible run."""
    checked = validate_settings(settings)
    tracker = tracker_validate(tracker)
    if case not in checked["cases"]:
        raise ValueError("Unknown environment case")
    if not 0.1 <= max_rtf <= 1.0:
        raise ValueError("RTF must be between 0.1 and 1.0")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    scene = {"robot": checked["start"], "obstacles": checked["cases"][case]}
    inputs = load_inputs()
    world = build_world(inputs, output, scene=scene)
    world_path = Path(world["world_path"])
    cap_world(world_path,world_path,max_rtf)
    world_with_wrench(world_path)
    map_yaml, geometry = write_court_map(
        world_path, world["landmarks_path"], output/"static_map", .05)
    planner_cfg = {
        "planning": {
            "start": checked["start"], "goal": checked["goal"],
            "planner": "all", "timeout_s": 45.0,
            "resolution_m": .05, "depth_obstacles": False,
        },
        "simulation": {
            "ros_domain_id": 78,
            "start_x": checked["start"]["x"], "start_y": checked["start"]["y"],
            "start_yaw": math.radians(checked["start"]["yaw_deg"]),
        },
    }
    generated = planner_nav2_params(
        yaml.safe_load(PRODUCTION_NAV2.read_text()), planner_cfg,
        map_yaml, geometry)
    controller = tracking_generate(tracker, output)
    tracking_yaml = yaml.safe_load(Path(controller["nav2_params"]).read_text())
    generated.update(tracking_yaml)
    # RPP retains cost speed regulation and all other Tracker settings.
    configure_rpp_collision_prediction(generated,checked["rpp_collision_detection"])
    configure_goal_convergence(generated, checked["completion_tolerance"])
    # Controller and Planner must see the SAME evolving scene grid.
    # Do not let the Tracker Lab's empty local obstacle layer silently
    # ignore cubes or moving cylinders during integrated navigation.
    local = generated["local_costmap"]["local_costmap"]["ros__parameters"]
    local.update({
        "use_sim_time": True, "global_frame": "map",
        "robot_base_frame": "base_footprint",
        "rolling_window": False, "width": int(math.ceil(geometry["floor_width_m"])),
        "height": int(math.ceil(geometry["floor_height_m"])),
        "origin_x": -geometry["floor_width_m"]/2,
        "origin_y": -geometry["floor_height_m"]/2,
        "resolution": .05,
        "track_unknown_space": False,
        "plugins": ["static_layer", "inflation_layer"],
        "always_send_full_costmap": True,
        "update_frequency": 10.0, "publish_frequency": 5.0,
    })
    local["static_layer"] = {
        "plugin": "nav2_costmap_2d::StaticLayer",
        "enabled": True, "map_topic": "/nav2_lab/scene_map",
        "map_subscribe_transient_local": True,
        "subscribe_to_updates": False,
        "footprint_clearing_enabled": False,
    }
    params_path = output/"integration_nav2.yaml"
    params_path.write_text(yaml.safe_dump(generated, sort_keys=False))
    # Moving obstacles start at this same simulated epoch for both paired runs.
    pose_snapshot = {
        "robot": checked["start"], "goal": checked["goal"],
        "obstacles": checked["cases"][case],
        "epochs": [0.0] * len(checked["cases"][case]),
        "revision": 0, "obstacle_revision": 0,
    }
    pose_file = output/"pose_display.json"
    pose_file.write_text(json.dumps(pose_snapshot))
    (output/"calibration_snapshot.yaml").write_text(
        yaml.safe_dump(inputs, sort_keys=False))
    return {
        "world": str(world_path), "nav2_params": str(params_path),
        "controller_params": controller["controller_params"],
        "map_status_file": str(output/"map_status.json"),
        "monitor_file": str(output/"monitor.json"),
        "pose_file": str(pose_file),
        "tag_resource_dir": world["tag_resource_dir"],
        "inputs": inputs,
        "motor": controller["inputs"]["mobility"]["motor"],
        "physics": controller["inputs"]["mobility"]["physics"],
        "odom": controller["inputs"]["odometry"],
        "rtf": max_rtf,
    }
