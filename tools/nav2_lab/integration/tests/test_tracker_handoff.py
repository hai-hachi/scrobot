"""Integration takes current saved Tracker gains and heading modes at each batch start."""
import copy
import math
import sys
from pathlib import Path
from unittest.mock import patch

import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from integration.service import IntegrationService
from integration.runtime import configure_goal_convergence
from tracking.core import defaults, validate
from tracking.configuration import generate as tracker_generate


def test_new_tracker_yaml_gain_reaches_generated_rpp_and_smc(tmp_path):
    first=defaults()
    first["rpp"]["rotate_to_heading_angular_vel"]=1.10
    first["heading_smc"]["initial_enabled"]=False
    first["heading_smc"]["terminal_enabled"]=False
    first["heading_smc"]["initial_gain"]=1.3
    first["heading_smc"]["terminal_gain"]=2.2
    first["smc_ex_2nd"]["k_a"]=1.5
    first["smc_ey_2nd"]["k_a"]=1.6
    service=IntegrationService(
        settings_path=tmp_path/"integration.yaml",
        results_path=tmp_path/"runs")

    with patch("integration.service.read_lab",return_value=first):
        snap_a=service._tracker_snapshot()
    changed=copy.deepcopy(first)
    changed["rpp"]["rotate_to_heading_angular_vel"]=2.15
    changed["heading_smc"]["initial_enabled"]=True
    changed["heading_smc"]["terminal_enabled"]=True
    changed["heading_smc"]["initial_gain"]=3.8
    changed["heading_smc"]["terminal_gain"]=4.1
    changed["heading_smc"]["initial_tolerance_deg"]=18.
    changed["smc_ex_2nd"]["k_a"]=2.75
    changed["smc_ey_2nd"]["k_a"]=2.85
    changed["shared"]["desired_speed_mps"]=0.31
    with patch("integration.service.read_lab",return_value=changed):
        snap_b=service._tracker_snapshot()
    assert snap_a["heading_smc"]["initial_enabled"] is False
    assert snap_b["heading_smc"]["initial_enabled"] is True
    assert snap_a["smc_ex_2nd"]["k_a"]!=snap_b["smc_ex_2nd"]["k_a"]
    assert snap_a["smc_ey_2nd"]["k_a"]!=snap_b["smc_ey_2nd"]["k_a"]
    assert snap_b==validate(changed)

    out=tracker_generate(snap_b,tmp_path/"generated")
    params=yaml.safe_load(Path(out["nav2_params"]).read_text())
    raw=params["controller_server"]["ros__parameters"]
    for mode in ("SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
        assert raw[mode]["heading_initial_enabled"] is True
        assert raw[mode]["heading_terminal_enabled"] is True
        assert raw[mode]["heading_initial_gain"]==3.8
        assert raw[mode]["heading_terminal_gain"]==4.1
        assert math.isclose(raw[mode]["heading_initial_tolerance_rad"],
                            math.radians(18.))
    assert raw["SMC_EX_2ND"]["k_a"]==2.75
    assert raw["SMC_EY_2ND"]["k_a"]==2.85
    assert raw["RPP"]["rotate_to_heading_angular_vel"]==2.15
    assert raw["RPP"]["desired_linear_vel"]==0.31
    rpp_before=copy.deepcopy(raw["RPP"])
    smc_before=copy.deepcopy(raw["SMC_EX_2ND"])
    y2_before=copy.deepcopy(raw["SMC_EY_2ND"])
    configure_goal_convergence(params,{"position_m":0.02,"heading_deg":1.0})
    final=params["controller_server"]["ros__parameters"]
    assert final["RPP"]==rpp_before
    assert final["SMC_EX_2ND"]==smc_before
    assert final["SMC_EY_2ND"]==y2_before
    assert math.isclose(final["goal_checker"]["yaw_goal_tolerance"],
                        math.radians(1.0))


def test_tracker_source_preview_uses_live_saved_yaml(tmp_path):
    service=IntegrationService(
        settings_path=tmp_path/"integration.yaml",
        results_path=tmp_path/"runs")
    current=defaults()
    current["heading_smc"]["initial_enabled"]=True
    with patch("integration.service.read_lab",return_value=None):
        profile=service.tracker_profile()
        assert profile["saved"] is False
        assert profile["heading_smc"]["initial_enabled"] is False
    with patch("integration.service.read_lab",return_value=current):
        profile=service.tracker_profile()
        assert profile["saved"] is True
        assert profile["heading_smc"]["initial_enabled"] is True
        assert profile["smc_ey_2nd"]==validate(current)["smc_ey_2nd"]
