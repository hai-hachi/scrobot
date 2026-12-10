"""Goal-pose convergence and travelled distance using Gazebo ground truth.

Integration Lab compares terminal errors, not integrated path errors.
The latest accepted Nav2 path is retained only for inspection/replanning
count. All pose-error samples use the fixed goal as the zero reference.
"""
import math
from tracking.core import wrap


def distance_to_goal(x,y,goal):
    return math.hypot(x-goal["x"],y-goal["y"])


def goal_errors(x,y,yaw,goal):
    position=distance_to_goal(x,y,goal)
    heading=abs(wrap(yaw-math.radians(goal["yaw_deg"])))
    return position,heading


def within_goal_tolerance(x,y,yaw,goal,xy_tolerance_m,yaw_tolerance_rad):
    position,heading=goal_errors(x,y,yaw,goal)
    return position<=xy_tolerance_m and heading<=yaw_tolerance_rad


class GoalPoseMetrics:
    def __init__(self,goal):
        self.goal=goal
        self.path=None
        self.version=0
        self.path_history=[]
        self.series=[]
        self.previous=None
        self.start_t=None
        self.end_t=None
        self.distance=0.0
        self.samples=0
        self.last_pose=None

    def accept_path(self,points,stamp):
        if len(points)<2 or not all(len(p)==2 for p in points):
            raise ValueError("Active path must contain at least two waypoints")
        path=[(float(x),float(y)) for x,y in points]
        if not all(math.isfinite(v) for p in path for v in p):
            raise ValueError("Non-finite path waypoint")
        if not any(math.dist(a,b)>1e-6 for a,b in zip(path,path[1:])):
            raise ValueError("Active path has no nonzero segment")
        self.path=path
        self.version+=1
        self.path_history.append({
            "version":self.version,"stamp":float(stamp),"points":path.copy()})

    def add(self,t,x,y,yaw):
        if self.path is None:return None
        if not all(math.isfinite(v) for v in (t,x,y,yaw)):return None
        if self.previous and t<=self.previous["t"]:return None
        if self.start_t is None:self.start_t=t
        if self.previous is not None:
            self.distance+=math.hypot(x-self.previous["x"],y-self.previous["y"])
        position,heading=goal_errors(x,y,yaw,self.goal)
        self.last_pose={"x":x,"y":y,"yaw":yaw}
        self.end_t=t
        self.samples+=1
        self.previous={"t":t,"x":x,"y":y}
        record={
            "t":round(t-self.start_t,5),
            "x":round(x,5),"y":round(y,5),"yaw":round(yaw,5),
            "goal_position_error_m":round(position,6),
            "goal_heading_error_rad":round(heading,6),
            "path_version":self.version,
        }
        self.series.append(record)
        return record

    def summary(self,completion=None):
        pose=self.last_pose
        position,heading=(goal_errors(pose["x"],pose["y"],pose["yaw"],self.goal)
                          if pose else (None,None))
        return {
            "final_position_m":position,
            "final_heading_rad":heading,
            "distance_m":self.distance if self.samples>=2 else None,
            "completion_s":completion,
            "replans":max(0,self.version-1),
            "samples":self.samples,
            "active_path_versions":self.version,
            "time_basis":"ROS simulation time",
            "goal_error_reference":"fixed_goal_pose",
            "final_pose":dict(pose) if pose else None,
        }
