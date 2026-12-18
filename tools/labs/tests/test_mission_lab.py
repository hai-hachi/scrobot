from copy import deepcopy
from pathlib import Path

import pytest

from tools.labs.mission_lab.backend.config import DEFAULTS, next_pose_name, validate
from tools.labs.mission_lab.backend import production_config
from tools.labs.mission_lab.backend.runtime import MissionRuntime


def test_default_mission_config_is_valid():
    settings = validate(deepcopy(DEFAULTS))
    assert settings["batch"]["trials"] == 1
    assert settings["pose_presets"] == {}


def test_legacy_mission_config_migrates_missing_pose_presets():
    legacy = deepcopy(DEFAULTS)
    legacy.pop("pose_presets")
    assert validate(legacy)["pose_presets"] == {}


@pytest.mark.parametrize("path,value", [
    (("spawn", "x"), 99),
    (("localization", "search_angular_speed"), 0),
    (("localization", "stable_samples"), 0),
    (("localization", "timeout_s"), float("nan")),
    (("batch", "trials"), 101),
])
def test_invalid_mission_config_is_rejected(path, value):
    settings = deepcopy(DEFAULTS)
    settings[path[0]][path[1]] = value
    with pytest.raises(ValueError):
        validate(settings)


def test_unknown_config_fields_are_rejected():
    settings = deepcopy(DEFAULTS)
    settings["production_publish"] = True
    with pytest.raises(ValueError):
        validate(settings)


def test_named_start_poses_are_validated_and_normalized():
    settings = deepcopy(DEFAULTS)
    settings["pose_presets"] = {
        "A": {"x": -1.25, "y": 2.5, "yaw_deg": 135},
        "B": {"x": 0, "y": 0, "yaw_deg": -90},
    }
    checked = validate(settings)
    assert checked["pose_presets"]["A"]["x"] == -1.25
    assert checked["pose_presets"]["B"]["yaw_deg"] == -90.0


@pytest.mark.parametrize("name,pose", [
    ("a", {"x": 0, "y": 0, "yaw_deg": 0}),
    ("AA", {"x": 0, "y": 0, "yaw_deg": 0}),
    ("A", {"x": 9, "y": 0, "yaw_deg": 0}),
    ("A", {"x": 0, "y": 0, "yaw_deg": 181}),
    ("B", {"x": True, "y": 0, "yaw_deg": 0}),
])
def test_invalid_named_start_poses_are_rejected(name, pose):
    settings = deepcopy(DEFAULTS)
    settings["pose_presets"] = {name: pose}
    with pytest.raises(ValueError):
        validate(settings)


def test_next_pose_name_selects_first_unused_letter():
    assert next_pose_name({}) == "A"
    assert next_pose_name({"A": {}, "B": {}}) == "C"
    with pytest.raises(ValueError):
        next_pose_name({chr(65 + index): {} for index in range(26)})


def test_unknown_config_fields_are_rejected_in_pose_records():
    settings = deepcopy(DEFAULTS)
    settings["pose_presets"] = {"A": {"x": 0, "y": 0, "yaw_deg": 0, "seed": 42}}
    with pytest.raises(ValueError):
        validate(settings)


def test_production_configuration_snapshot_uses_published_file_values(monkeypatch):
    docs = {
        "camera": {
            "color": {"width": 1920, "height": 1080, "fps": 30},
            "depth": {"width": 1280, "height": 720, "fps": 30, "enabled": True},
        },
        "mobility": {
            "motor": {"model": "first_order", "tau_left": 0.05, "tau_right": 0.05},
            "physics": {"drive_contact_mu": 5.0, "caster_contact_mu": 0.05},
        },
        "odometry": {"rates": {
            "wheel_odom_hz": 100, "imu_hz": 100, "magnetometer_hz": 100,
            "ground_truth_hz": 100, "ekf_hz": 100,
        }},
        "landmarks": {
            "tag_global_localizer": {"ros__parameters": {
                "max_tag_distance": 10.0, "relocalization_max_distance": 8.0,
                "max_view_angle_deg": 35, "min_decision_margin": 20,
                "default_sample_count": 15, "processing_rate": 20, "publish_rate": 30,
            }},
            "tag_approach_controller": {"ros__parameters": {
                "default_target_distance": 0.9, "search_angular_velocity": 0.45,
                "max_detection_distance": 10.0,
            }},
        },
        "perception": {"apriltag": {"ros__parameters": {
            "family": "16h5", "size": 0.15,
            "detector": {"threads": 2, "decimate": 1.0},
        }}},
        "ekf": {"ekf_filter_node": {"ros__parameters": {"frequency": 100}}},
    }

    def read(key):
        return docs[key], {
            "path": f"/installed/{key}.yaml",
            "mode": "installed package",
            "build_matches_source": True,
        }

    monkeypatch.setattr(production_config, "_read_package_config", read)
    snapshot = production_config.snapshot()
    assert snapshot["camera"]["color"]["resolution"] == "1920 × 1080"
    assert snapshot["camera"]["color"]["fps"] == 30
    assert snapshot["apriltags"]["localizer"]["relocalization_max_distance_m"] == 8.0
    assert snapshot["apriltags"]["localizer"]["max_tag_distance_m"] == 10.0
    assert snapshot["apriltags"]["approach"]["search_angular_velocity_rad_s"] == 0.45
    assert snapshot["odometry"]["ground_truth_hz"] == 100
    assert snapshot["published_parameters"]["camera"] == docs["camera"]
    assert snapshot["published_parameters"]["localization"] == docs["landmarks"]


def test_batch_aggregation_reports_only_successful_trial_metrics():
    frozen = {"batch_id": "20261219_010203_abcd", "git_sha": "deadbeef",
              "created_at_utc": "2026-12-19T01:02:03+00:00", "total_trials": 3}
    trials = [
        {"status": "success", "metrics": {
            "position_rmse_m": 0.03, "heading_rmse_deg": 1.5,
            "position_error_m": 0.04, "heading_error_deg": 2.0,
        }},
        {"status": "success", "metrics": {
            "position_rmse_m": 0.06, "heading_rmse_deg": 3.5,
            "position_error_m": 0.08, "heading_error_deg": 4.0,
        }},
        {"status": "error", "error": "action server unavailable"},
    ]
    summary = MissionRuntime._aggregate(trials, frozen)
    assert summary["status"] == "complete"
    assert summary["successes"] == 2
    assert summary["failures"] == 1
    assert summary["success_rate"] == pytest.approx(2 / 3)
    assert summary["execution_rate"] == pytest.approx(1.0)
    assert summary["position_rmse_mean_m"] == pytest.approx(0.045)
    assert summary["heading_rmse_max_deg"] == 3.5
    assert summary["final_position_error_mean_m"] == pytest.approx(0.06)


def test_production_global_localization_actions_are_optional_in_full_sim_launch():
    root = Path(__file__).resolve().parents[3]
    sim_launch = (root / "src/scrobot_bringup/launch/sim.launch.py").read_text()
    global_launch = (root / "src/scrobot_localization/launch/global_localization.launch.py").read_text()
    assert "DeclareLaunchArgument('global_localization_enabled', default_value='false'" in sim_launch
    assert "condition=IfCondition(global_localization_enabled)" in sim_launch
    assert "global_localization = include(" in sim_launch
    assert "'global_localization.launch.py'" in sim_launch
    assert "'search_angular_velocity': ParameterValue(" in global_launch

def test_case_a_trial_uses_production_actions_and_independent_truth():
    root = Path(__file__).resolve().parents[3]
    source = (root / "tools/labs/mission_lab/backend/trial_runner.py").read_text()
    assert 'ActionClient(self, ApproachTag, "/approach_tag")' in source
    assert 'ActionClient(self, Relocalize, "/relocalize")' in source
    assert '"/evaluation/ground_truth_odom"' in source
    assert '"map", "base_footprint", Time()' in source
    assert "position_tolerance_m" in source
    assert "heading_tolerance_deg" in source
    assert 'result["trajectory"] = observations' in source



def test_batch_status_keeps_large_trial_history_out_of_poll_payload():
    runtime = MissionRuntime()
    runtime.batch = {
        "state": "complete",
        "trial_results": [{"trial": 1, "status": "success", "metrics": {}}],
        "summary": {
            "successes": 1,
            "trials": [{"trial": 1, "status": "success", "trajectory": [1, 2, 3]}],
        },
    }
    payload = runtime.batch_status()
    assert payload["summary"] == {"successes": 1}
    assert payload["trial_results"][0]["trial"] == 1
    assert len(runtime.batch["summary"]["trials"]) == 1
