"""Read-only snapshot of configuration actually consumed by full simulation.

Prefer installed ROS package-share files because launch files read those files.
The source-checkout copy is included as a build-sync comparison, not as the
runtime value when an installed package is available.
"""
from __future__ import annotations

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[4]

PACKAGE_FILES = {
    "camera": ("scrobot_simulation", "config/camera_calibration.yaml"),
    "mobility": ("scrobot_simulation", "config/mobility_calibration.yaml"),
    "odometry": ("scrobot_simulation", "config/odometry_calibration.yaml"),
    "landmarks": ("scrobot_localization", "config/court_landmarks.yaml"),
    "perception": ("scrobot_perception", "config/perception.yaml"),
    "ekf": ("scrobot_localization", "config/ekf.yaml"),
}


def _read_package_config(key):
    package, relative = PACKAGE_FILES[key]
    source_path = ROOT / "src" / package / relative
    runtime_path = None
    try:
        from ament_index_python.packages import get_package_share_directory
        runtime_path = Path(get_package_share_directory(package)) / relative
    except Exception:
        runtime_path = None

    selected = runtime_path if runtime_path is not None and runtime_path.is_file() else source_path
    if not selected.is_file():
        raise FileNotFoundError(f"Missing {key} production configuration: {selected}")
    document = yaml.safe_load(selected.read_text(encoding="utf-8"))
    if not isinstance(document, dict):
        raise ValueError(f"Invalid YAML mapping in {selected}")

    installed = runtime_path is not None and selected == runtime_path
    synced = None
    if installed and source_path.is_file():
        source_doc = yaml.safe_load(source_path.read_text(encoding="utf-8"))
        synced = source_doc == document
    return document, {
        "path": str(selected),
        "mode": "installed package" if installed else "source workspace fallback",
        "build_matches_source": synced,
    }


def snapshot():
    """Return published full-simulation settings, not staged lab drafts."""
    loaded = {key: _read_package_config(key) for key in PACKAGE_FILES}
    docs = {key: value[0] for key, value in loaded.items()}
    sources = {key: value[1] for key, value in loaded.items()}

    camera = docs["camera"]
    mobility = docs["mobility"]
    odometry = docs["odometry"]
    landmarks = docs["landmarks"].get("tag_global_localizer", {}).get("ros__parameters", {})
    approach = docs["landmarks"].get("tag_approach_controller", {}).get("ros__parameters", {})
    detector = docs["perception"].get("apriltag", {}).get("ros__parameters", {})
    ekf = docs["ekf"].get("ekf_filter_node", {}).get("ros__parameters", {})

    color = camera.get("color", {})
    depth = camera.get("depth", {})
    rates = odometry.get("rates", {})
    physics = mobility.get("physics", {})
    motor = mobility.get("motor", {})

    return {
        "camera": {
            "color": {
                "resolution": f"{color.get('width', '—')} × {color.get('height', '—')}",
                "width_px": color.get("width"),
                "height_px": color.get("height"),
                "fps": color.get("fps"),
            },
            "depth": {
                "resolution": f"{depth.get('width', '—')} × {depth.get('height', '—')}",
                "width_px": depth.get("width"),
                "height_px": depth.get("height"),
                "fps": depth.get("fps"),
                "enabled": depth.get("enabled"),
            },
        },
        "apriltags": {
            "detector": {
                "family": detector.get("family"),
                "tag_size_m": detector.get("size"),
                "max_hamming": detector.get("max_hamming"),
                "threads": (detector.get("detector") or {}).get("threads"),
                "decimate": (detector.get("detector") or {}).get("decimate"),
                "blur": (detector.get("detector") or {}).get("blur"),
                "refine": (detector.get("detector") or {}).get("refine"),
                "sharpening": (detector.get("detector") or {}).get("sharpening"),
            },
            "localizer": {
                "tag_edge_size_m": landmarks.get("tag_edge_size"),
                "tag_height_m": landmarks.get("tag_height"),
                "tag_mount_radius_m": landmarks.get("tag_mount_radius"),
                "max_tag_distance_m": landmarks.get("max_tag_distance"),
                "relocalization_max_distance_m": landmarks.get("relocalization_max_distance"),
                "max_view_angle_deg": landmarks.get("max_view_angle_deg"),
                "min_decision_margin": landmarks.get("min_decision_margin"),
                "default_sample_count": landmarks.get("default_sample_count"),
                "default_timeout_s": landmarks.get("default_timeout"),
                "processing_rate_hz": landmarks.get("processing_rate"),
                "publish_rate_hz": landmarks.get("publish_rate"),
                "batch_outlier_position_m": landmarks.get("batch_outlier_position"),
                "batch_outlier_yaw_deg": landmarks.get("batch_outlier_yaw_deg"),
                "max_batch_position_std_m": landmarks.get("max_batch_position_std"),
                "max_batch_yaw_std_deg": landmarks.get("max_batch_yaw_std_deg"),
                "minimum_batch_keep_ratio": landmarks.get("minimum_batch_keep_ratio"),
                "stationary_settle_time_s": landmarks.get("stationary_settle_time"),
            },
            "approach": {
                "max_detection_distance_m": approach.get("max_detection_distance"),
                "target_standoff_m": approach.get("default_target_distance"),
                "search_angular_velocity_rad_s": approach.get("search_angular_velocity"),
                "search_rotation_rad": approach.get("search_rotation_rad"),
                "max_linear_velocity_m_s": approach.get("max_linear_velocity"),
                "max_angular_velocity_rad_s": approach.get("max_angular_velocity"),
            },
        },
        "odometry": {
            "wheel_odom_hz": rates.get("wheel_odom_hz"),
            "imu_hz": rates.get("imu_hz"),
            "magnetometer_hz": rates.get("magnetometer_hz"),
            "ground_truth_hz": rates.get("ground_truth_hz"),
            "ekf_hz": rates.get("ekf_hz"),
            "ekf_frequency_hz": ekf.get("frequency"),
        },
        "mobility": {
            "motor": motor,
            "physics": physics,
        },
        # Keep the complete published YAML documents available in the
        # advanced inspector; the summary cards above remain human-readable.
        "published_parameters": {
            "camera": camera,
            "mobility": mobility,
            "odometry": odometry,
            "localization": docs["landmarks"],
            "perception": docs["perception"],
            "ekf": docs["ekf"],
        },
        "sources": sources,
        "warnings": [
            f"{key}: installed config differs from source workspace; rebuild may be pending"
            for key, source in sources.items()
            if source["build_matches_source"] is False
        ],
        "configuration_basis": "Installed ROS package-share YAML used by launch files when available.",
    }
