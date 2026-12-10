"""Goal-pose convergence metrics; no path RMSE or ISE."""
import math
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from integration.metrics import GoalPoseMetrics, goal_errors, within_goal_tolerance


def test_goal_heading_error_wraps_at_pi():
    goal={"x":1.0,"y":-2.0,"yaw_deg":179.0}
    position,heading=goal_errors(1.0,-2.0,math.radians(-179),goal)
    assert position==0.0
    assert math.isclose(math.degrees(heading),2.0,abs_tol=1e-9)


def test_pose_errors_keep_fixed_zero_goal_reference_across_replanning():
    goal={"x":3.0,"y":0.0,"yaw_deg":0.0}
    m=GoalPoseMetrics(goal)
    m.accept_path([(0,0),(3,0)],0.0)
    first=m.add(0.1,0.0,0.0,math.pi/2)
    second=m.add(0.3,1.0,0.0,math.pi/4)
    assert first["goal_position_error_m"]==3.0
    assert math.isclose(first["goal_heading_error_rad"],math.pi/2,abs_tol=1e-5)
    m.accept_path([(1,1),(3,1)],0.4)
    third=m.add(0.5,2.0,0.0,0.0)
    result=m.summary(completion=0.4)
    assert first["path_version"]==1
    assert third["path_version"]==2
    assert result["replans"]==1
    assert result["final_position_m"]==1.0
    assert result["final_heading_rad"]==0.0
    assert result["distance_m"]==2.0
    assert result["completion_s"]==0.4
    assert all("rmse" not in key and "ise" not in key for key in result)
    assert all("rmse" not in key and "ise" not in key for point in m.series for key in point)


def test_convergence_accepts_practical_tolerances_not_exact_zero():
    goal={"x":0.,"y":0.,"yaw_deg":0.}
    xy=0.02
    yaw=math.radians(1.)
    assert within_goal_tolerance(.01,0.,math.radians(.5),goal,xy,yaw)
    assert not within_goal_tolerance(.03,0.,0.,goal,xy,yaw)
    assert not within_goal_tolerance(.01,0.,math.radians(2.),goal,xy,yaw)


def test_final_errors_are_reported_even_after_heading_only_adjustment():
    m=GoalPoseMetrics({"x":1.,"y":0.,"yaw_deg":0.})
    m.accept_path([(0.,0.),(1.,0.)],0)
    m.add(.1,0.,0.,0.)
    m.add(.3,1.,0.,math.pi)
    m.add(.5,1.,0.,0.)
    result=m.summary(.4)
    assert result["final_position_m"]==0.
    assert result["final_heading_rad"]==0.
    assert result["distance_m"]==1.
    assert result["samples"]==3


def test_no_ground_truth_is_unavailable_not_zero():
    m=GoalPoseMetrics({"x":1.,"y":0.,"yaw_deg":0.})
    data=m.summary()
    assert data["final_position_m"] is None
    assert data["final_heading_rad"] is None
    assert data["distance_m"] is None
    assert data["replans"]==0


def test_duplicate_sim_time_cannot_inflate_travel_distance():
    m=GoalPoseMetrics({"x":2.,"y":0.,"yaw_deg":0.})
    m.accept_path([(0.,0.),(2.,0.)],0)
    m.add(.1,0.,0.,0.)
    assert m.add(.1,1.,0.,0.) is None
    m.add(.2,1.,0.,0.)
    assert m.summary()["distance_m"]==1.
