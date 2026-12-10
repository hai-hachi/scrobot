"""Goal-relative, simulation-time error metrics for physical Nav2 trials.

Both controllers are scored against the SAME stationary goal pose, never
against a carrot, moving path tangent, or current accepted path. The full
trial includes initial heading, path following, and terminal heading.
"""
import math

from tracking.core import wrap


def distance_to_goal(x, y, goal):
    return math.hypot(x-goal["x"], y-goal["y"])


def goal_errors(x, y, yaw, goal):
    return distance_to_goal(x, y, goal), abs(wrap(
        yaw-math.radians(goal["yaw_deg"])))


def within_goal_tolerance(x, y, yaw, goal, xy_tolerance_m, yaw_tolerance_rad):
    position, heading = goal_errors(x, y, yaw, goal)
    return position <= xy_tolerance_m and heading <= yaw_tolerance_rad


class GoalPoseMetrics:
    """Trapezoidal ISE and time-weighted RMSE over every valid GT interval.

    Heading error is in radians internally. RPP and SMC share the same
    ground-truth-derived phase windows, so those comparisons do not depend
    on the implementation-specific SMC diagnostic topic:
    - initial: before the robot has translated 4 cm from its start pose;
    - terminal: after the robot first enters the configured XY goal zone.
    Both are INCLUDED in RMSE/ISE and total completion time.
    """

    def __init__(self, goal, start=None, xy_tolerance_m=0.02):
        self.goal = goal
        self.start = start
        self.xy_tolerance_m = xy_tolerance_m
        self.path = None
        self.version = 0
        self.path_history = []
        self.series = []
        self.previous = None
        self.start_t = None
        self.end_t = None
        self.distance = 0.0
        self.samples = 0
        self.last_pose = None
        self.position_ise = 0.0
        self.heading_ise = 0.0
        self.error_duration_s = 0.0
        self.initial_heading_s = 0.0
        self.terminal_heading_s = 0.0
        self.left_start = start is None
        self.reached_xy = False
        self.excluded_time_gaps = 0
        self.smc_phase_durations_s = {
            "initial_heading": 0.0,
            "main": 0.0,
            "terminal_heading": 0.0,
            "legacy_terminal": 0.0,
        }

    def accept_path(self, points, stamp):
        if len(points) < 2 or not all(len(p) == 2 for p in points):
            raise ValueError("Active path must contain at least two waypoints")
        path = [(float(x), float(y)) for x, y in points]
        if not all(math.isfinite(v) for p in path for v in p):
            raise ValueError("Non-finite path waypoint")
        if not any(math.dist(a, b) > 1e-6 for a, b in zip(path, path[1:])):
            raise ValueError("Active path has no nonzero segment")
        self.path = path
        self.version += 1
        self.path_history.append({
            "version": self.version, "stamp": float(stamp), "points": path.copy()})

    def add(self, t, x, y, yaw, phase=None):
        if self.path is None:
            return None
        if not all(math.isfinite(v) for v in (t, x, y, yaw)):
            return None
        if self.previous is not None and t <= self.previous["t"]:
            return None
        if self.start_t is None:
            self.start_t = t
        position, heading = goal_errors(x, y, yaw, self.goal)
        if self.start is not None and not self.left_start:
            self.left_start = math.hypot(
                x-self.start["x"], y-self.start["y"]) >= 0.04
        if position <= self.xy_tolerance_m:
            self.reached_xy = True
        window = ("initial" if not self.left_start else
                  "terminal" if self.reached_xy else "tracking")
        phase_name = {0: "main", 1: "initial_heading", 2: "terminal_heading",
                      3: "legacy_terminal"}.get(phase)
        if self.previous is not None:
            previous = self.previous
            dt = t-previous["t"]
            self.distance += math.hypot(x-previous["x"], y-previous["y"])
            # A long GT gap is not assumed constant or linear. No ISE
            # credit, no extrapolation and no fabricated heading time.
            if 0 < dt <= 0.5:
                self.position_ise += 0.5*(previous["position"]**2 +
                                         position**2)*dt
                self.heading_ise += 0.5*(previous["heading"]**2 +
                                        heading**2)*dt
                self.error_duration_s += dt
                if window == previous["window"] == "initial":
                    self.initial_heading_s += dt
                if window == previous["window"] == "terminal":
                    self.terminal_heading_s += dt
                if phase_name is not None and phase_name == previous["phase"]:
                    self.smc_phase_durations_s[phase_name] += dt
            else:
                self.excluded_time_gaps += 1
        self.last_pose = {"x": x, "y": y, "yaw": yaw}
        self.end_t = t
        self.samples += 1
        self.previous = {
            "t": t, "x": x, "y": y, "position": position,
            "heading": heading, "window": window, "phase": phase_name,
        }
        record = {
            "t": round(t-self.start_t, 5),
            "x": round(x, 5), "y": round(y, 5), "yaw": round(yaw, 5),
            "goal_position_error_m": round(position, 6),
            "goal_heading_error_rad": round(heading, 6),
            "path_version": self.version, "heading_window": window,
            "smc_phase": phase_name,
        }
        self.series.append(record)
        return record

    def summary(self, completion=None):
        pose = self.last_pose
        position, heading = (goal_errors(
            pose["x"], pose["y"], pose["yaw"], self.goal)
            if pose else (None, None))
        duration = self.error_duration_s
        return {
            "goal_position_rmse_m": math.sqrt(self.position_ise/duration)
                if duration > 0 else None,
            "goal_position_ise_m2s": self.position_ise
                if duration > 0 else None,
            "goal_heading_rmse_rad": math.sqrt(self.heading_ise/duration)
                if duration > 0 else None,
            "goal_heading_ise_rad2s": self.heading_ise
                if duration > 0 else None,
            "final_position_m": position, "final_heading_rad": heading,
            "distance_m": self.distance if self.samples >= 2 else None,
            "completion_s": completion,
            "replans": max(0, self.version-1),
            "samples": self.samples,
            "active_path_versions": self.version,
            "initial_heading_s": self.initial_heading_s if duration > 0 else None,
            "terminal_heading_s": self.terminal_heading_s if duration > 0 else None,
            "smc_phase_durations_s": dict(self.smc_phase_durations_s),
            "error_duration_s": duration,
            "excluded_time_gaps": self.excluded_time_gaps,
            "time_basis": "ROS simulation time",
            "goal_error_reference": "fixed_goal_pose",
            "phase_window_definition": (
                "initial before 0.04m translation; terminal after first "
                "entry to position tolerance; full-run errors include both"),
            "final_pose": dict(pose) if pose else None,
        }
