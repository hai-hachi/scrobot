"""Structured, source-specific explanations for Integration Lab run failures.

Preserve the original diagnostic text, Nav2 status, and Nav2 error code.
Only attribute a failure to a component when the error or execution stage
supports that attribution. Unknown errors are never guessed to be collisions.
"""


def classify_failure(message, *, stage="runtime", cancelled=False,
                     nav2_status=None, nav2_error_code=None):
    detail = str(message).strip() or "No diagnostic text reported."
    short = detail[:2000]
    if cancelled:
        reason, source, label = "user_cancelled", "User", "Cancelled"
    elif "steady state outside completion tolerances" in detail:
        reason, source, label = (
            "steady_state_timeout", "Convergence", "Steady state outside tolerance")
    elif "Integration simulated-time deadline exceeded" in detail:
        reason, source, label = (
            "navigation_timeout", "Run timer", "Navigation time limit exceeded")
    elif "wall-clock watchdog exceeded" in detail:
        reason, source, label = (
            "wall_watchdog", "Run watchdog", "Wall-clock watchdog expired")
    elif "Navigation startup timed out" in detail:
        reason, source, label = (
            "nav2_startup_timeout", "ROS / Nav2", "Navigation startup timed out")
    elif "Gazebo /clock stalled" in detail:
        reason, source, label = (
            "gazebo_clock_stall", "Gazebo", "Simulation clock stopped")
    elif "Gazebo simulation clock reset" in detail:
        reason, source, label = (
            "gazebo_clock_reset", "Gazebo", "Simulation clock reset")
    elif "Gazebo wrench publish failed" in detail:
        reason, source, label = (
            "disturbance_delivery_failed", "Gazebo disturbance", "Force / torque delivery failed")
    elif "wrench_clear_failed" in detail or "wrench clear failed" in detail.lower():
        reason, source, label = (
            "disturbance_clear_failed", "Gazebo disturbance", "Force / torque cleanup failed")
    elif "Nav2 reported success outside measured ground-truth" in detail:
        reason, source, label = (
            "goal_validation_failed", "Goal validation", "Nav2 success outside actual goal tolerance")
    elif "FollowPath failed" in detail:
        reason, source, label = (
            "follow_path_failed", "Controller / FollowPath", "FollowPath action failed")
    elif "FollowPath rejected" in detail:
        reason, source, label = (
            "follow_path_rejected", "Controller / FollowPath", "Controller rejected goal")
    elif "Planner failed" in detail or "Planner rejected" in detail:
        reason, source, label = (
            "planner_failed", "Nav2 planner", "Planning action failed")
    elif "Planner returned fewer than two poses" in detail:
        reason, source, label = (
            "planner_invalid_path", "Nav2 planner", "Planner returned unusable path")
    elif "Paired initial path unavailable" in detail:
        reason, source, label = (
            "paired_path_missing", "Experiment setup", "Paired initial path unavailable")
    elif "No valid ground-truth" in detail or "No Gazebo ground-truth" in detail:
        reason, source, label = (
            "ground_truth_missing", "Gazebo odometry", "Ground-truth feedback missing")
    elif "No trial summary" in detail:
        reason, source, label = (
            "trial_no_summary", "Integration runner", "Trial exited without result")
    elif stage in ("planning", "replanning"):
        reason, source, label = (
            "planner_runtime_error", "Nav2 planner", "Planning error")
    elif stage in ("follow_path", "navigation"):
        reason, source, label = (
            "controller_runtime_error", "Controller / navigation", "Navigation error")
    elif stage in ("startup", "simulation_start"):
        reason, source, label = (
            "simulation_start_error", "Simulation / ROS", "Simulation startup error")
    else:
        reason, source, label = (
            "unexpected_runtime_error", "Integration runner", "Unexpected runtime error")

    result = {"failure_reason": reason, "failure_source": source,
              "failure_label": label, "failure_detail": short}
    if nav2_status is not None:
        result["follow_path_status"] = nav2_status
    if nav2_error_code is not None:
        result["follow_path_error_code"] = nav2_error_code
    return result
