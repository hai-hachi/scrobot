"""Simulation-time, active-path metrics for the physical Integration Lab.

On a replan, previous ISE is retained and future samples reference the
new FollowPath-accepted path. Cross-reference interpolation is intentionally
not performed across a path switch, avoiding artificial spikes or resets.
"""
import math

from tracking.core import projection, wrap


def heading_degrees(error_rad):
    return math.degrees(abs(wrap(error_rad)))


def distance_to_goal(x,y,goal):
    return math.hypot(x-goal["x"],y-goal["y"])


class ActivePathMetrics:
    def __init__(self,goal,xy_tolerance,start_pose=None):
        self.goal=goal
        self.xy_tolerance=xy_tolerance
        self.start_pose=start_pose
        self.translated=start_pose is None
        self.path=None
        self.version=0
        self.path_history=[]
        self.series=[]
        self.previous=None
        self.start_t=None
        self.end_t=None
        self.distance=0.
        self.tracking_duration=0.
        self.cross_ise=0.
        self.heading_ise=0.
        self.samples=0
        self.tracking_samples=0
        self.last_pose=None
        self.max_error_m=0.
        self.gaps=0

    def accept_path(self,points,stamp):
        if len(points)<2 or not all(len(p)==2 for p in points):
            raise ValueError("Active path must contain at least two waypoints")
        self.path=[(float(x),float(y)) for x,y in points]
        if not any(math.dist(a,b)>1e-6 for a,b in zip(self.path,self.path[1:])):
            raise ValueError("Active path has no nonzero segment")
        self.version+=1
        self.path_history.append({"version":self.version,"stamp":float(stamp),
                                  "points":self.path.copy()})

    def add(self,t,x,y,yaw,heading_phase=0):
        if self.path is None:return None
        if not all(math.isfinite(v) for v in (t,x,y,yaw)):return None
        if self.previous and t<=self.previous["t"]:return None
        if self.start_t is None:self.start_t=t
        projection_data=projection(self.path,x,y)
        e=float(projection_data["cross_track_m"])
        h=wrap(yaw-projection_data["heading_rad"])
        # During terminal alignment the path tangent is deliberately not
        # the objective. The Tracker SMC diagnostics reports phase 1/2.
        near_goal=distance_to_goal(x,y,self.goal)<=self.xy_tolerance
        if self.start_pose is not None and not self.translated:
            self.translated=(math.hypot(x-self.start_pose["x"],
                                        y-self.start_pose["y"])>=0.04)
        # Exclude initial in-place alignment for RPP and SMC equally.
        main=heading_phase not in (1,2) and not near_goal and self.translated
        if self.previous is not None:
            dt=t-self.previous["t"]
            # Travel distance uses all monotonic GT samples, even where
            # missing updates make the interval unsuitable for integrating
            # squared error. Sim/teleport resets are excluded upstream.
            if dt>0:
                self.distance+=math.hypot(x-self.previous["x"],y-self.previous["y"])
            if 0<dt<.6:
                if main and self.previous["main"]:
                    # An accepted path switch cannot retroactively change
                    # the preceding segment's reference error. Keep the
                    # prior integral, attribute the new interval to the new
                    # path only (zero-order hold on the latest reference).
                    if self.version==self.previous["version"]:
                        self.cross_ise+=.5*(self.previous["e"]**2+e**2)*dt
                        self.heading_ise+=.5*(self.previous["h"]**2+h**2)*dt
                    else:
                        self.cross_ise+=e*e*dt
                        self.heading_ise+=h*h*dt
                    self.tracking_duration+=dt
            else:self.gaps+=1
        self.last_pose={"x":x,"y":y,"yaw":yaw}
        self.end_t=t
        self.samples+=1
        if main:self.tracking_samples+=1
        self.max_error_m=max(self.max_error_m,abs(e))
        self.previous={"t":t,"x":x,"y":y,"e":e,"h":h,
                       "version":self.version,"main":main}
        record={"t":round(t-self.start_t,5),"x":round(x,5),"y":round(y,5),
                "yaw":round(yaw,5),"crosstrack_m":round(e,6),
                "heading_rad":round(h,6),"path_version":self.version,
                "phase":"tracking" if main else "heading"}
        self.series.append(record)
        return record

    def summary(self,completion=None):
        pose=self.last_pose
        result={
            "crosstrack_rmse_m":math.sqrt(self.cross_ise/self.tracking_duration)
                if self.tracking_duration>0 else None,
            "crosstrack_ise_m2s":self.cross_ise
                if self.tracking_duration>0 else None,
            "heading_rmse_rad":math.sqrt(self.heading_ise/self.tracking_duration)
                if self.tracking_duration>0 else None,
            "heading_ise_rad2s":self.heading_ise
                if self.tracking_duration>0 else None,
            "distance_m":self.distance if self.samples>=2 else None,
            "completion_s":completion,
            "replans":max(0,self.version-1),
            "final_position_m":distance_to_goal(pose["x"],pose["y"],self.goal)
                if pose else None,
            "final_heading_rad":abs(wrap(
                pose["yaw"]-math.radians(self.goal["yaw_deg"]))) if pose else None,
            "tracking_duration_s":self.tracking_duration,
            "samples":self.samples,"tracking_samples":self.tracking_samples,
            "max_abs_cross_track_m":self.max_error_m,
            "excluded_time_gaps":self.gaps,
            "active_path_versions":self.version,
            "time_basis":"ROS simulation time",
        }
        return result
