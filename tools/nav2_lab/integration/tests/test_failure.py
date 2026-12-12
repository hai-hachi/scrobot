"""Failure provenance and diagnostics are explicit and non-speculative."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from integration.failure import classify_failure


def test_steady_state_identifies_convergence_failure():
    detail="Robot remained in steady state outside completion tolerances for 5.00 simulated seconds"
    result=classify_failure(detail,stage="navigation")
    assert result["failure_reason"]=="steady_state_timeout"
    assert result["failure_source"]=="Convergence"
    assert result["failure_detail"]==detail


def test_controller_action_failure_preserves_code_and_original_message():
    msg="FollowPath failed (status 6, error 105): Invalid tracking path"
    result=classify_failure(msg,stage="navigation",nav2_status=6,nav2_error_code=105)
    assert result["failure_source"]=="Controller / FollowPath"
    assert result["failure_reason"]=="follow_path_failed"
    assert result["follow_path_status"]==6
    assert result["follow_path_error_code"]==105
    assert "Invalid tracking path" in result["failure_detail"]


def test_planner_and_missing_pair_failure_sources():
    planner=classify_failure("Planner failed (status 6)",stage="planning")
    assert planner["failure_source"]=="Nav2 planner"
    skipped=classify_failure("Paired initial path unavailable: missing RPP path",
                             stage="simulation_start")
    assert skipped["failure_source"]=="Experiment setup"
    assert skipped["failure_reason"]=="paired_path_missing"


def test_disturbance_failure_is_not_misattributed_to_controller():
    result=classify_failure("Gazebo wrench publish failed: publisher timeout",
                             stage="navigation")
    assert result["failure_source"]=="Gazebo disturbance"
    assert result["failure_reason"]=="disturbance_delivery_failed"


def test_timing_and_clock_failures_have_distinct_provenance():
    timeout=classify_failure("Integration simulated-time deadline exceeded",
                             stage="navigation")
    clock=classify_failure("Gazebo /clock stalled",stage="navigation")
    assert timeout["failure_source"]=="Run timer"
    assert timeout["failure_reason"]=="navigation_timeout"
    assert clock["failure_source"]=="Gazebo"
    assert clock["failure_reason"]=="gazebo_clock_stall"


def test_user_cancel_is_not_reported_as_controller_error():
    value=classify_failure("Integration run cancelled",stage="navigation",cancelled=True)
    assert value["failure_reason"]=="user_cancelled"
    assert value["failure_source"]=="User"


def test_unknown_runtime_issue_is_not_guessed_to_be_collision():
    value=classify_failure("unexpected stream closure",stage="runtime")
    assert value["failure_reason"]=="unexpected_runtime_error"
    assert value["failure_source"]=="Integration runner"
    assert "collision" not in value["failure_label"].lower()
    assert value["failure_detail"]=="unexpected stream closure"


def test_startup_and_goal_checker_classification():
    startup=classify_failure("Cannot initialize bridge",stage="simulation_start")
    checker=classify_failure(
        "Nav2 reported success outside measured ground-truth final pose tolerances",
        stage="navigation")
    assert startup["failure_source"]=="Simulation / ROS"
    assert checker["failure_source"]=="Goal validation"
    assert checker["failure_reason"]=="goal_validation_failed"
