"""Steady-state failure tests: finite-sample, simulation-time, no ROS."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from integration.convergence import SteadyStateMonitor


GOAL = {"x": 2.0, "y": 0.0, "yaw_deg": 0.0}
TOL = {"position_m": 0.02, "heading_deg": 1.0}


def samples(monitor, poses, dt=0.1, start=0.0):
    outcome = None
    for i, (x, y, yaw) in enumerate(poses):
        outcome = monitor.add(round(start + i * dt, 6), x, y, yaw)
        if outcome:
            return outcome
    return outcome


def test_fixed_position_and_yaw_outside_goal_fail_after_five_sim_seconds():
    monitor = SteadyStateMonitor(GOAL, TOL, 5.0)
    assert samples(monitor, [(1.9, 0.0, 0.0)] * 50) is None
    failure = monitor.add(5.0, 1.9, 0.0, 0.0)
    assert failure is not None
    assert failure["reason"] == "steady_state_timeout"
    assert failure["timeout_s"] == 5.0
    assert failure["steady_duration_s"] >= 5.0


def test_terminal_yaw_offset_can_fail_even_inside_xy_tolerance():
    monitor = SteadyStateMonitor(GOAL, TOL, 2.0)
    poses = [(2.0, 0.0, math.radians(3.0))] * 21
    result = samples(monitor, poses)
    assert result is not None
    assert result["reason"] == "steady_state_timeout"


def test_goal_completion_prevents_stall_and_resets_history():
    monitor = SteadyStateMonitor(GOAL, TOL, 2.0)
    assert samples(monitor, [(1.9, 0.0, 0.0)] * 18) is None
    assert monitor.add(1.8, 2.0, 0.0, 0.0) is None
    assert len(monitor.history) == 0
    assert samples(monitor, [(1.9, 0.0, 0.0)] * 10, start=1.9) is None


def test_turning_initial_heading_or_driving_does_not_false_fail():
    monitor = SteadyStateMonitor(GOAL, TOL, 3.0)
    # Neither a long rotation nor meaningful translation is steady.
    poses = [(0.0, 0.0, 0.02*i) for i in range(70)]
    assert samples(monitor, poses) is None
    moving = SteadyStateMonitor(GOAL, TOL, 3.0)
    assert samples(moving, [(0.01*i, 0.0, 0.0) for i in range(70)]) is None


def test_returning_to_start_does_not_look_steady():
    monitor = SteadyStateMonitor(GOAL, TOL, 2.0)
    poses = [(1.5 + 0.05 * math.sin(i*math.pi/10), 0.0, 0.0)
             for i in range(45)]
    assert samples(monitor, poses) is None


def test_stall_only_after_full_window_following_motion():
    monitor = SteadyStateMonitor(GOAL, TOL, 2.0)
    assert samples(monitor, [(0.01*i, 0.0, 0.0) for i in range(20)]) is None
    assert samples(monitor, [(0.2, 0.0, 0.0)] * 19, start=2.0) is None
    result = monitor.add(4.0, 0.2, 0.0, 0.0)
    assert result is not None


def test_missing_ground_truth_interval_cannot_trigger_false_timeout():
    monitor = SteadyStateMonitor(GOAL, TOL, 2.0)
    assert samples(monitor, [(1.5, 0.0, 0.0)] * 12) is None
    assert monitor.add(4.0, 1.5, 0.0, 0.0) is None
    assert samples(monitor, [(1.5, 0.0, 0.0)] * 10, start=4.1) is None


def test_custom_duration_and_angular_wrap():
    monitor = SteadyStateMonitor(
        {"x": 1.0, "y": 0.0, "yaw_deg": 0.0}, TOL, 1.5)
    # The orientation crosses the -pi/+pi boundary without actual motion.
    poses = [(1.0, 0.0, math.radians(179.95 if i%2 else -179.95))
             for i in range(16)]
    failure = samples(monitor, poses)
    assert failure is not None
    assert failure["timeout_s"] == 1.5
    assert failure["heading_spread_deg"] < 0.5
