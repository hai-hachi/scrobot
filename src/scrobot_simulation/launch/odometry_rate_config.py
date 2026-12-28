"""Simulation-only sensor / wheel odometry / EKF frequency configuration.

This module is installed with scrobot_simulation/launch and can be imported
from main simulation or independent odometry_lab launch descriptions.
It NEVER edits the physical-robot controller or EKF source YAML.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile

import yaml

RATE_KEYS = (
    "wheel_odom_hz", "imu_hz", "magnetometer_hz",
    "ground_truth_hz", "ekf_hz",
)
DEFAULT_RATES = {name: 100.0 for name in RATE_KEYS}

# ODOMETRY Lab always respawns the robot at the Gazebo world origin. Keep this
# pose shared by the spawn launch and the EKF's initial_state parameter.
ODOMETRY_INITIAL_POSE = {"x": 0.0, "y": 0.0, "yaw": 0.0}


def validate_initial_pose(raw):
    """Validate a planar initial pose in the EKF world/odom frame."""
    if not isinstance(raw, dict) or set(raw) != {"x", "y", "yaw"}:
        raise ValueError("Initial pose requires exactly x, y and yaw")
    pose={}
    for key in ("x","y","yaw"):
        value=raw[key]
        if isinstance(value,bool) or not isinstance(value,(int,float)):
            raise ValueError("Initial pose "+key+" must be numeric")
        value=float(value)
        if not math.isfinite(value):
            raise ValueError("Initial pose "+key+" must be finite")
        pose[key]=value
    return pose


def ekf_initial_state(initial_pose):
    """Build robot_localization's 15-state seed from the known spawn pose."""
    pose=validate_initial_pose(initial_pose)
    return [
        pose["x"],pose["y"],0.0,
        0.0,0.0,pose["yaw"],
        0.0,0.0,0.0,
        0.0,0.0,0.0,
        0.0,0.0,0.0,
    ]


DEFAULT_PIPELINE = {
    "nodes": {
        "wheel": True,
        "madgwick": True,
        "heading": False,
        "magnetometer": True,
    },
    "wheel_fields": ["x", "y", "vy"],
    "imu_feedthrough": False,
    "wheel_source": "encoder_ticks",
}


def validate_pipeline(raw=None, *, publishable=False):
    """Validate the saved estimator topology before applying it to ROS.

    Direct magnetic heading is still a dashboard preview node: there is no
    production ROS publisher for that measurement yet, so it cannot be run or
    published as a simulation configuration.
    """
    if raw is None:
        raw = DEFAULT_PIPELINE
    required_keys = {"nodes", "wheel_fields", "imu_feedthrough"}
    allowed_keys = required_keys | {"wheel_source"}
    if (not isinstance(raw, dict) or
            not required_keys.issubset(raw) or
            not set(raw).issubset(allowed_keys)):
        raise ValueError(
            "Pipeline requires nodes, wheel_fields, imu_feedthrough "
            "and optional wheel_source"
        )
    nodes = raw["nodes"]
    required_nodes = {"wheel", "madgwick", "heading", "magnetometer"}
    if not isinstance(nodes, dict) or set(nodes) != required_nodes:
        raise ValueError("Pipeline nodes must define wheel, madgwick, heading and magnetometer")
    if any(type(nodes[key]) is not bool for key in required_nodes):
        raise ValueError("Pipeline node flags must be boolean")
    fields = raw["wheel_fields"]
    allowed_fields = {"x", "y", "yaw", "vx", "vy", "vyaw"}
    if not isinstance(fields, list) or len(fields) != len(set(fields)):
        raise ValueError("wheel_fields must be a unique list")
    if any(field not in allowed_fields for field in fields):
        raise ValueError("Unsupported wheel EKF field")
    if type(raw["imu_feedthrough"]) is not bool:
        raise ValueError("imu_feedthrough must be boolean")
    wheel_source = raw.get("wheel_source", "encoder_ticks")
    if wheel_source not in ("encoder_ticks", "rpm"):
        raise ValueError("wheel_source must be encoder_ticks or rpm")
    result = {
        "nodes": {key: nodes[key] for key in ("wheel", "madgwick", "heading", "magnetometer")},
        "wheel_fields": list(fields),
        "imu_feedthrough": raw["imu_feedthrough"],
        "wheel_source": wheel_source,
    }
    if publishable and result["nodes"]["heading"]:
        raise ValueError(
            "Direct Magnetic Heading is preview-only; the main simulation does not yet "
            "provide its PoseWithCovarianceStamped publisher."
        )
    return result


def load_pipeline(path):
    """Load published pipeline state, defaulting to the established EKF topology."""
    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or doc.get("schema_version") != 1:
        raise ValueError(f"Invalid odometry calibration schema: {path}")
    return validate_pipeline(doc.get("pipeline"))


def _apply_pipeline_to_ekf(ekf, pipeline):
    pipeline = validate_pipeline(pipeline, publishable=True)
    nodes = pipeline["nodes"]
    wheel_fields = set(pipeline["wheel_fields"])
    field_indices = {"x": 0, "y": 1, "yaw": 5, "vx": 6, "vy": 7, "vyaw": 11}
    wheel_config = [False] * 15
    if nodes["wheel"]:
        for field in wheel_fields:
            wheel_config[field_indices[field]] = True
    ekf["ekf_filter_node"]["ros__parameters"]["odom0_config"] = wheel_config

    imu_config = [False] * 15
    imu_topic = "/imu/data"
    if nodes["madgwick"]:
        imu_config[5] = True  # Madgwick orientation yaw.
        if pipeline["imu_feedthrough"]:
            imu_config[11] = True  # angular velocity z
            imu_config[12] = True  # linear acceleration x
            imu_config[13] = True  # linear acceleration y
    else:
        imu_topic = "/imu/data_raw"
        imu_config[11] = True
        imu_config[12] = True
        imu_config[13] = True
    ekf["ekf_filter_node"]["ros__parameters"]["imu0"] = imu_topic
    ekf["ekf_filter_node"]["ros__parameters"]["imu0_config"] = imu_config
    return pipeline


def validated_rates(raw):
    if not isinstance(raw, dict) or set(raw) != set(RATE_KEYS):
        raise ValueError("Odometry rates require exactly " + ", ".join(RATE_KEYS))
    rates = {}
    for key in RATE_KEYS:
        value = raw[key]
        if isinstance(value, bool) or not isinstance(value, (float, int)):
            raise ValueError(f"{key} must be numeric")
        value = float(value)
        upper = 100.0 if key == "wheel_odom_hz" else 200.0
        if not math.isfinite(value) or not 10.0 <= value <= upper:
            raise ValueError(f"{key} must be between 10 and {upper:g} Hz")
        rates[key] = value
    return rates


def load_rates(path):
    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or doc.get("schema_version") != 1:
        raise ValueError(f"Invalid odometry calibration schema: {path}")
    return validated_rates(doc.get("rates"))


def prepare_configurations(rates, controller_base, ekf_base,
                           directory=None, pipeline=None, initial_pose=None):
    """Return generated, versioned YAML paths without changing source files.

    Configs are content-addressed so concurrent ROS launch processes with
    different rates cannot overwrite one another.
    """
    rates = validated_rates(rates)
    controller = yaml.safe_load(Path(controller_base).read_text(encoding="utf-8"))
    ekf = yaml.safe_load(Path(ekf_base).read_text(encoding="utf-8"))
    if not isinstance(controller, dict) or not isinstance(ekf, dict):
        raise ValueError("Invalid baseline ROS controller or EKF YAML")
    if float(controller["controller_manager"]["ros__parameters"]["update_rate"]) < rates["wheel_odom_hz"]:
        raise ValueError("Cannot publish fresh wheel odometry faster than controller_manager")
    # The 100 Hz controller update rate remains unchanged: this tool changes
    # only diff_drive_controller's odom publication and the EKF output rates.
    controller["diff_drive_controller"]["ros__parameters"]["publish_rate"] = rates["wheel_odom_hz"]
    ekf["ekf_filter_node"]["ros__parameters"]["frequency"] = rates["ekf_hz"]
    if initial_pose is not None:
        ekf["ekf_filter_node"]["ros__parameters"]["initial_state"] = (
            ekf_initial_state(initial_pose)
        )
    # Absence of a published pipeline must preserve the source EKF YAML
    # exactly (including the legacy yaw-rate-only IMU fusion mask).
    if pipeline is not None:
        selected_pipeline = validate_pipeline(pipeline, publishable=True)
        _apply_pipeline_to_ekf(ekf, selected_pipeline)
        # diff_drive_controller reads joint position (encoder ticks) by default.
        # In RPM mode it derives odometry from joint velocity feedback instead.
        controller["diff_drive_controller"]["ros__parameters"]["position_feedback"] = (
            selected_pipeline["wheel_source"] == "encoder_ticks"
        )
    output = Path(directory) if directory is not None else (
        Path.home() / ".ros/scrobot_odometry_lab/rate_profiles"
    )
    output.mkdir(parents=True, exist_ok=True)
    def store(label, doc):
        payload = yaml.safe_dump(doc, sort_keys=False)
        digest = hashlib.sha256(payload.encode()).hexdigest()[:16]
        target = output / f"{label}_{digest}.yaml"
        if not target.exists():
            with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=output,
                prefix="." + label + "_", delete=False
            ) as f:
                temporary = Path(f.name)
                f.write(payload)
                f.flush()
                os.fsync(f.fileno())
            try:
                os.replace(temporary, target)
            finally:
                temporary.unlink(missing_ok=True)
        return str(target)
    return {
        "controller_params": store("controllers", controller),
        "ekf_params": store("ekf", ekf),
    }
