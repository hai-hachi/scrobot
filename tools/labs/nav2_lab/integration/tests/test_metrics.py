"""Goal-relative position/heading RMSE and ISE, including heading phases."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from integration.metrics import GoalPoseMetrics, goal_errors, within_goal_tolerance


def test_goal_heading_error_wraps_at_pi():
    goal={"x":1.0,"y":-2.0,"yaw_deg":179.0}
    position,heading=goal_errors(1.0,-2.0,math.radians(-179),goal)
    assert position==0.0
    assert math.isclose(math.degrees(heading),2.0,abs_tol=1e-9)


def test_rmse_ise_are_trapezoidal_in_simulation_time_against_fixed_goal():
    goal={"x":2.0,"y":0.0,"yaw_deg":0.0}
    m=GoalPoseMetrics(goal)
    m.accept_path([(0,0),(2,0)],0.0)
    m.add(0.1,0.0,0.0,math.pi/2)
    m.add(0.3,1.0,0.0,0.0)
    result=m.summary()
    assert math.isclose(result["error_duration_s"],0.2)
    # e_position = 2 -> 1; e_heading = pi/2 -> 0
    expected_pos_ise=0.5*(4+1)*0.2
    expected_heading_ise=0.5*((math.pi/2)**2+0)*0.2
    assert math.isclose(result["goal_position_ise_m2s"],expected_pos_ise)
    assert math.isclose(result["goal_position_rmse_m"],
                        math.sqrt(expected_pos_ise/0.2))
    assert math.isclose(result["goal_heading_ise_rad2s"],expected_heading_ise)
    assert math.isclose(result["goal_heading_rmse_rad"],
                        math.sqrt(expected_heading_ise/0.2))
    assert result["goal_error_reference"]=="fixed_goal_pose"


def test_replanning_and_carrot_do_not_change_goal_error_metrics():
    goal={"x":3.0,"y":0.0,"yaw_deg":0.0}
    a=GoalPoseMetrics(goal)
    b=GoalPoseMetrics(goal)
    a.accept_path([(0,0),(3,0)],0)
    b.accept_path([(0,2),(3,2)],0)
    trace=[(.1,0.,0.,math.pi/2),(.3,1.,0.,math.pi/4),
           (.5,2.,0.,0.)]
    for i,(t,x,y,yaw) in enumerate(trace):
        if i==2:
            a.accept_path([(1,1),(3,1)],.4)
        a.add(t,x,y,yaw)
        b.add(t,x,y,yaw)
    sa,sb=a.summary(.4),b.summary(.4)
    for metric in (
            "goal_position_rmse_m","goal_position_ise_m2s",
            "goal_heading_rmse_rad","goal_heading_ise_rad2s"):
        assert math.isclose(sa[metric],sb[metric])
    assert sa["replans"]==1
    assert sb["replans"]==0
    assert sa["final_position_m"]==1.0
    assert sa["final_heading_rad"]==0.0
    assert sa["distance_m"]==2.0


def test_initial_and_terminal_heading_are_included_in_full_run_scores():
    m=GoalPoseMetrics({"x":1.,"y":0.,"yaw_deg":0.},
                      start={"x":0.,"y":0.},xy_tolerance_m=.05)
    m.accept_path([(0,0),(1,0)],0)
    # Explicit initial SMC rotation, main tracking, terminal SMC rotation.
    for t,x,y,yaw,phase in [
        (.1,0.,0.,math.pi/2,1),(.3,0.,0.,math.pi/4,1),
        (.5,.1,0.,math.pi/4,0),(.7,.97,0.,math.pi/6,2),
        (.9,1.,0.,0.,2)]:
        m.add(t,x,y,yaw,phase=phase)
    result=m.summary(.8)
    assert math.isclose(result["error_duration_s"],.8)
    assert result["goal_position_ise_m2s"]>0
    assert result["goal_heading_ise_rad2s"]>0
    assert math.isclose(result["initial_heading_s"],.2)
    assert math.isclose(result["terminal_heading_s"],.2)
    assert math.isclose(result["smc_phase_durations_s"]["initial_heading"],.2)
    assert math.isclose(result["smc_phase_durations_s"]["terminal_heading"],.2)
    assert [x["heading_window"] for x in m.series]==[
        "initial","initial","tracking","terminal","terminal"]


def test_rpp_and_smc_have_same_ground_truth_phase_windows():
    goal={"x":1.,"y":0.,"yaw_deg":0.}
    start={"x":0.,"y":0.}
    a=GoalPoseMetrics(goal,start,.05)
    b=GoalPoseMetrics(goal,start,.05)
    for metrics in (a,b):
        metrics.accept_path([(0,0),(1,0)],0)
    for t,x,heading,smc_phase in [
        (.1,0.,math.pi/2,1),(.3,0.,0.,1),
        (.5,.2,0.,0),(.7,.97,math.pi/6,2),
        (.9,1.,0.,2)]:
        a.add(t,x,0.,heading)
        b.add(t,x,0.,heading,phase=smc_phase)
    for key in ("initial_heading_s","terminal_heading_s",
                "goal_position_rmse_m","goal_position_ise_m2s",
                "goal_heading_rmse_rad","goal_heading_ise_rad2s"):
        assert math.isclose(a.summary()[key],b.summary()[key])
    assert all(row["smc_phase"] is None for row in a.series)
    assert b.summary()["smc_phase_durations_s"]["initial_heading"]>0


def test_missing_gaps_do_not_inflate_integrated_error():
    m=GoalPoseMetrics({"x":2.,"y":0.,"yaw_deg":0.})
    m.accept_path([(0,0),(2,0)],0)
    m.add(.1,0.,0.,0.)
    m.add(.3,1.,0.,0.)
    ise=m.summary()["goal_position_ise_m2s"]
    m.add(2.,1.,0.,0.)
    assert m.summary()["goal_position_ise_m2s"]==ise
    assert m.summary()["excluded_time_gaps"]==1
    assert m.summary()["distance_m"]==1.


def test_convergence_accepts_practical_tolerances_not_exact_zero():
    goal={"x":0.,"y":0.,"yaw_deg":0.}
    assert within_goal_tolerance(.01,0.,math.radians(.5),
                                 goal,.02,math.radians(1.))
    assert not within_goal_tolerance(.03,0.,0.,goal,.02,math.radians(1.))
    assert not within_goal_tolerance(.01,0.,math.radians(2.),goal,.02,math.radians(1.))


def test_no_ground_truth_has_unavailable_scores_not_zero():
    m=GoalPoseMetrics({"x":1.,"y":0.,"yaw_deg":0.})
    result=m.summary()
    for key in ("goal_position_rmse_m","goal_position_ise_m2s",
                "goal_heading_rmse_rad","goal_heading_ise_rad2s",
                "final_position_m","final_heading_rad"):
        assert result[key] is None
    assert result["replans"]==0


def test_duplicate_sim_time_cannot_inflate_integral_or_distance():
    m=GoalPoseMetrics({"x":2.,"y":0.,"yaw_deg":0.})
    m.accept_path([(0.,0.),(2.,0.)],0)
    m.add(.1,0.,0.,0.)
    assert m.add(.1,1.,0.,0.) is None
    m.add(.2,1.,0.,0.)
    assert m.summary()["distance_m"]==1.
    assert math.isclose(m.summary()["error_duration_s"],.1)
