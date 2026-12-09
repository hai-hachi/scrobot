"""Time weighted active-path regression tests, no ROS dependencies."""
import math
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from integration.metrics import ActivePathMetrics


def test_active_path_errors_use_current_reference_and_preserve_prior_ise():
    m=ActivePathMetrics({"x":4.0,"y":0.0,"yaw_deg":0.0},0.1)
    m.accept_path([(0,0),(4,0)],0.0)
    m.add(0.1,0.0,0.2,0.0)
    m.add(0.3,1.0,0.2,0.0)
    before=m.summary()
    assert before["replans"]==0
    assert before["crosstrack_rmse_m"]==0.2
    assert math.isclose(before["crosstrack_ise_m2s"],0.008)
    m.accept_path([(1.0,0.2),(4.0,0.2)],0.4)
    m.add(0.5,2.0,0.2,0.0)
    after=m.summary()
    assert after["replans"]==1
    assert after["crosstrack_ise_m2s"]>=before["crosstrack_ise_m2s"]
    assert after["crosstrack_rmse_m"]<before["crosstrack_rmse_m"]


def test_heading_only_goal_alignment_is_excluded_from_path_rmse():
    m=ActivePathMetrics({"x":1.0,"y":0.0,"yaw_deg":0.0},0.12)
    m.accept_path([(0,0),(1,0)],0)
    m.add(0.1,0,0.1,0.0)
    m.add(0.3,0.4,0.1,0.0)
    pre=m.summary()
    m.add(0.5,0.95,0.0,math.pi)
    m.add(0.7,1.0,0.0,0.0)
    final=m.summary(3)
    assert final["replans"]==0
    assert math.isclose(final["crosstrack_ise_m2s"],pre["crosstrack_ise_m2s"])
    assert math.isclose(final["final_position_m"],0.)
    assert math.isclose(final["final_heading_rad"],0.)


def test_smc_heading_phase_is_not_scored_as_tracking():
    m=ActivePathMetrics({"x":3,"y":0,"yaw_deg":0},0.1)
    m.accept_path([(0,0),(3,0)],0)
    m.add(0.1,0.1,0.4,math.pi/2,heading_phase=1)
    m.add(0.3,0.2,0.3,math.pi/2,heading_phase=1)
    assert m.summary()["crosstrack_rmse_m"] is None
    m.add(0.5,0.3,0.2,0,heading_phase=0)
    m.add(0.7,0.4,0.1,0,heading_phase=0)
    assert m.summary()["crosstrack_rmse_m"] is not None


def test_no_path_is_not_zero_quality():
    m=ActivePathMetrics({"x":1,"y":0,"yaw_deg":0},0.12)
    assert m.summary()["crosstrack_rmse_m"] is None
    assert m.summary()["distance_m"] is None



def test_rpp_and_smc_initial_turn_not_counted_as_tracking():
    start={"x":0.,"y":0.,"yaw_deg":0.}
    goal={"x":3.,"y":0.,"yaw_deg":0.}
    m=ActivePathMetrics(goal,0.1,start_pose=start)
    m.accept_path([(0.,0.),(3.,0.)],0.)
    m.add(0.1,0.,0.,math.pi/2,heading_phase=0)
    m.add(0.3,0.,0.,math.pi/4,heading_phase=0)
    assert m.summary()["heading_rmse_rad"] is None
    m.add(0.5,0.06,0.,0.,heading_phase=0)
    m.add(0.7,0.20,0.,0.,heading_phase=0)
    assert m.summary()["heading_rmse_rad"] is not None
    assert m.summary()["distance_m"]>0.15
