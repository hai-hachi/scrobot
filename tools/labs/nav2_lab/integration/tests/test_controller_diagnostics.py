"""Diagnose ROS 2 Jazzy's generic FollowPath 100 using the real node log."""
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from integration.controller_diagnostics import (
    controller_error_lines, describe_follow_path, nav2_follow_path_name,
)


def test_unknown_error_100_does_not_guess_cause_without_logs(tmp_path):
    path=tmp_path/"stack.log"
    path.write_text("[controller_server-4] [INFO] [controller_server]: Received a goal\n")
    result=describe_follow_path(100,"",path)
    assert result["follow_path_error_name"]=="UNKNOWN"
    assert result["failure_reason"]=="follow_path_unknown"
    assert result["controller_log_evidence"]==[]
    assert "singular" not in result["failure_label"].lower()


def test_smc_exceptions_identified_from_real_controller_server_log(tmp_path):
    path=tmp_path/"stack.log"
    path.write_text(
        "[controller_server-9] [INFO] [controller_server]: Begin\n"
        "[controller_server-9] [ERROR] [controller_server]: "
        "Full SMC singular denominator D=1+lambda_y*e_x\n"
    )
    data=describe_follow_path(100,"",path)
    assert data["failure_reason"]=="smc_singularity"
    assert data["failure_source"]=="SMC controller"
    assert "singular denominator" in data["controller_log_excerpt"]
    assert data["follow_path_error_name"]=="UNKNOWN"


def test_controller_error_lines_skip_unrelated_ros_errors(tmp_path):
    path=tmp_path/"stack.log"
    path.write_text(
        "[planner_server-2] [ERROR] [planner_server]: no plan\n"
        "[controller_server-3] [WARN] [controller_server]: slow loop\n"
        "[controller_server-3] [ERROR] [controller_server]: "
        "Failed to find progress checker name: progress_checker\n")
    data=describe_follow_path(100,"",path)
    assert data["failure_reason"]=="progress_checker_not_found"
    assert len(data["controller_log_evidence"])==1


def test_only_current_trial_log_lines_are_examined(tmp_path):
    path=tmp_path/"stack.log"
    old="[controller_server-3] [ERROR] [controller_server]: SMC II.3 singular denominator D=e_x\n"
    path.write_text(old)
    offset=path.stat().st_size
    with path.open("a") as file:
        file.write("[controller_server-3] [ERROR] [controller_server]: "
                   "Failed to find goal checker name: goal_checker\n")
    data=describe_follow_path(100,"",path,offset)
    assert data["failure_reason"]=="goal_checker_not_found"
    assert "singular" not in data["controller_log_excerpt"].lower()


def test_source_specific_error_must_not_contaminate_other_results(tmp_path):
    path=tmp_path/"stack.log"
    path.write_text(
        "[controller_server-1] [ERROR] [controller_server]: failed to configure controller\n")
    result=describe_follow_path(106,"",path)
    assert result["follow_path_error_name"]=="NO_VALID_CONTROL"
    assert "failure_reason" not in result


def test_missing_file_does_not_raise_or_produce_fake_diagnosis(tmp_path):
    data=describe_follow_path(100,"",tmp_path/"missing.log")
    assert data["failure_reason"]=="follow_path_unknown"
    assert controller_error_lines(tmp_path/"missing.log")==[]


def test_known_nav2_jazzy_follow_path_error_codes():
    assert nav2_follow_path_name(100)=="UNKNOWN"
    assert nav2_follow_path_name(101)=="INVALID_CONTROLLER"
    assert nav2_follow_path_name(105)=="FAILED_TO_MAKE_PROGRESS"
    assert nav2_follow_path_name(106)=="NO_VALID_CONTROL"
