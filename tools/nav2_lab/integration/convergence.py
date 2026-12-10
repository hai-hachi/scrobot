"""Simulation-time steady-pose detection for goal convergence.

The controller's objective stays exactly zero pose error. A failed run is
declared only after the ground-truth pose stays essentially unchanged for
the configured period while either goal completion tolerance is unsatisfied.

This checks a full rolling time window, not just the first/last endpoints:
a robot that leaves and returns to the same pose is not called steady.
"""
from collections import deque
import math

from integration.metrics import within_goal_tolerance
from tracking.core import wrap


# Small fixed engineering thresholds for determining whether the robot
# actually stopped moving. These are NOT controller/goal tolerances.
STEADY_POSITION_SPREAD_M = 0.01
STEADY_HEADING_SPREAD_DEG = 0.5
MAX_GROUND_TRUTH_GAP_S = 0.5
MIN_STEADY_SAMPLES = 5


class SteadyStateMonitor:
    def __init__(self, goal, completion_tolerance, timeout_s):
        if (isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float))
                or not math.isfinite(timeout_s) or timeout_s <= 0):
            raise ValueError("Steady-state timeout must be positive and finite")
        self.goal = goal
        self.tolerance = completion_tolerance
        self.timeout_s = float(timeout_s)
        self.history = deque()
        self.previous_t = None
        self.triggered = None

    def reset(self):
        self.history.clear()
        self.triggered = None

    def add(self, t, x, y, yaw):
        """Return a failure record once, only after a full steady interval.

        Time is the Gazebo odometry timestamp (simulation seconds).
        In-goal samples always clear the stall candidate. Missing or
        out-of-order GT samples cannot manufacture a steady interval.
        """
        if not all(math.isfinite(v) for v in (t, x, y, yaw)):
            return None
        if self.previous_t is not None and t <= self.previous_t:
            return None
        if (self.previous_t is not None
                and t - self.previous_t > MAX_GROUND_TRUTH_GAP_S):
            self.reset()
        self.previous_t = t
        if self.triggered is not None:
            return self.triggered

        if within_goal_tolerance(
                x, y, yaw, self.goal, self.tolerance["position_m"],
                math.radians(self.tolerance["heading_deg"])):
            self.reset()
            return None

        self.history.append((t, x, y, yaw))
        cutoff = t - self.timeout_s
        # Retain the first sample on or just before the cutoff, ensuring
        # the window actually covers the configured number of seconds.
        while len(self.history) > 1 and self.history[1][0] <= cutoff:
            self.history.popleft()

        if (len(self.history) < MIN_STEADY_SAMPLES
                or t - self.history[0][0] < self.timeout_s):
            return None

        anchor = self.history[0]
        max_pos = max(math.hypot(px - anchor[1], py - anchor[2])
                      for _, px, py, _ in self.history)
        max_yaw = max(abs(wrap(pyaw - anchor[3]))
                      for _, _, _, pyaw in self.history)
        if (max_pos <= STEADY_POSITION_SPREAD_M
                and max_yaw <= math.radians(STEADY_HEADING_SPREAD_DEG)):
            self.triggered = {
                "reason": "steady_state_timeout",
                "sim_s": t,
                "steady_duration_s": t - anchor[0],
                "timeout_s": self.timeout_s,
                "position_spread_m": max_pos,
                "heading_spread_deg": math.degrees(max_yaw),
            }
            return self.triggered
        return None
