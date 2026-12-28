"""ROS-independent odometry, timing, and trajectory evaluation math."""
from __future__ import annotations
from collections import deque
from copy import deepcopy
from pathlib import Path
import bisect
import math
import statistics
import sys
import time

_LABS=Path(__file__).resolve().parents[1]
if str(_LABS) not in sys.path:
    sys.path.insert(0,str(_LABS))
from shared.drive_limits import (
    MAX_WHEEL_MPS,MAX_WHEEL_ACCEL_MPS2,MAX_LINEAR_MPS,
    MAX_ANGULAR_RADPS,WHEEL_SEPARATION,WheelCommandLimiter,
    speed_envelope,wheel_speeds,chassis_speeds,SIM_COMMAND_PERIOD_S,
)

DEFAULTS = {
    "profile": "straight",
    # Fixed nominal targets. The physical wheel limiter applies the shared
    # Nav2 speed and acceleration envelopes without changing command curvature.
    "linear_m_s": 0.40,
    "angular_rad_s": 2.00,
    "pre_s": 0.6,
    "use_magnetometer": True,
    "wheel_odom_hz": 100.0,
    "imu_hz": 100.0,
    "magnetometer_hz": 100.0,
    "ground_truth_hz": 100.0,
    "ekf_hz": 100.0,
}
RATE_NAMES = (
    "wheel_odom_hz", "imu_hz", "magnetometer_hz",
    "ground_truth_hz", "ekf_hz",
)
PROFILE_NAMES = ("stationary", "straight", "reverse", "spin90", "spin180",
                 "spin360", "square", "figure8")
NOMINAL_LINEAR_MPS=0.40
NOMINAL_ANGULAR_RADPS=2.00
WHEEL_RADIUS=0.05
WHEEL_RIM_LIMIT=MAX_WHEEL_MPS


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def validate(raw):
    if not isinstance(raw, dict):
        raise ValueError("Expected JSON settings object")
    unknown = set(raw) - set(DEFAULTS)
    if unknown:
        raise ValueError("Unknown settings: " + ", ".join(sorted(unknown)))
    obj = {**DEFAULTS, **raw}
    if obj["profile"] not in PROFILE_NAMES:
        raise ValueError("Unknown odometry test profile")
    if not isinstance(obj["use_magnetometer"], bool):
        raise ValueError("use_magnetometer must be boolean")
    bounds = {
        **{key:(10.0,100.0 if key=="wheel_odom_hz" else 200.0)
           for key in RATE_NAMES},
    }
    for key,(low,high) in bounds.items():
        value=obj[key]
        if isinstance(value,bool):
            raise ValueError(key+" must be a number")
        try:
            value=float(value)
        except (TypeError,ValueError) as exc:
            raise ValueError(key+" must be numeric") from exc
        if not math.isfinite(value) or not low<=value<=high:
            raise ValueError(f"{key} must be between {low} and {high}")
        obj[key]=value
    # These are fixed nominal inputs, not per-run sliders. Legacy YAML values
    # are normalized so every saved estimator configuration uses identical
    # motion. The wheel-space limiter derives the physically feasible twist.
    obj["linear_m_s"]=NOMINAL_LINEAR_MPS
    obj["angular_rad_s"]=NOMINAL_ANGULAR_RADPS
    obj["pre_s"]=0.6
    return obj


def profile_wheel_limit(config):
    """Peak *requested* wheel-rim speed before the shared physical limiter."""
    v,yaw=float(config["linear_m_s"]),float(config["angular_rad_s"])
    profile=config["profile"]
    turn_rim=WHEEL_SEPARATION*yaw/2
    if profile=="stationary":
        return 0.0
    if profile in ("straight","reverse"):
        return abs(v)
    if profile.startswith("spin"):
        return abs(turn_rim)
    if profile=="square":
        return max(abs(v),abs(turn_rim))
    if profile=="figure8":
        return abs(v*0.6)+abs(turn_rim)
    raise ValueError("Unknown odometry test profile")



def segments(settings):
    """A preplanned open-loop trajectory in body coordinates.

    Timings are measured against Gazebo /clock. Realized paths are evaluated
    against ground truth rather than assuming exact geometric tracking.
    """
    s = validate(settings)
    v, w = s["linear_m_s"], s["angular_rad_s"]
    kind = s["profile"]
    if kind == "stationary":
        return [(30.0, 0.0, 0.0)]
    if kind == "straight":
        return [(4.0, v, 0.0), (0.8, 0.0, 0.0)]
    if kind == "reverse":
        return [(4.0, -v, 0.0), (0.8, 0.0, 0.0)]
    if kind.startswith("spin"):
        angle = math.radians(int(kind[4:]))
        return [(angle / w, 0.0, w), (1.0, 0.0, 0.0)]
    if kind == "square":
        # 4 x 0.5 m legs with 90-degree corners.
        return sum(([(0.5 / v, v, 0.0), (math.pi / (2 * w), 0.0, w)]
                    for _ in range(4)), []) + [(1.0, 0.0, 0.0)]
    if kind == "figure8":
        # Symmetric bounded-rate coupled translation / rotation.
        duration = math.pi / w
        return [(duration, v * 0.6, w),
                (2 * duration, v * 0.6, -w),
                (duration, v * 0.6, w),
                (1.0, 0.0, 0.0)]
    raise ValueError(kind)


def sequence_command(config, elapsed):
    if elapsed < 0:
        return 0.0, 0.0, False
    for duration, v, yaw in segments(config):
        if elapsed < duration:
            return v, yaw, False
        elapsed -= duration
    return 0.0, 0.0, True


def duration(settings):
    return sum(seg[0] for seg in segments(settings))


def reference_path(settings,samples_per_segment=24,start_time=0.0):
    """Simulate the limited command path, optionally cropped to a shared time.

    The path uses the exact NAV2 wheel-speed and acceleration limiter at the
    shared 100 sim-Hz cadence. start_time lets a result begin at the first
    timestamp shared by the estimator and ground-truth streams when one
    publisher starts slightly after the scheduled motion start.
    """
    if (isinstance(samples_per_segment,bool) or
            not isinstance(samples_per_segment,int) or samples_per_segment<1):
        raise ValueError("samples_per_segment must be a positive integer")
    try:
        start_time=float(start_time)
    except (TypeError,ValueError) as exc:
        raise ValueError("start_time must be finite and non-negative") from exc
    if not math.isfinite(start_time) or start_time<0:
        raise ValueError("start_time must be finite and non-negative")
    config=validate(settings)
    planned=segments(config)
    if config["profile"]=="stationary":
        return [[0.0,0.0]]
    dt=SIM_COMMAND_PERIOD_S
    pre_steps=max(1,round(config["pre_s"]/dt))
    limiter=WheelCommandLimiter()
    # The live node runs zero commands throughout pre-run. Its final zero
    # output is at -dt; the first motion request is evaluated at t=0.
    limiter.step(0.0,0.0,-config["pre_s"])
    for step in range(1,pre_steps):
        limiter.step(0.0,0.0,-config["pre_s"]+step*dt)

    x=y=theta=0.0
    dense=[(0.0,0.0,0.0,0.0)]
    total=duration(config)
    intervals=math.ceil(total/dt)
    for index in range(intervals):
        elapsed=index*dt
        if elapsed>=total:
            break
        requested_v,requested_w,done=sequence_command(config,elapsed)
        if done:
            break
        v,w=limiter.step(requested_v,requested_w,elapsed)
        interval=min(dt,total-elapsed)
        next_theta=theta+w*interval
        if abs(w)<1e-12:
            x+=v*math.cos(theta)*interval
            y+=v*math.sin(theta)*interval
        else:
            x+=(v/w)*(math.sin(next_theta)-math.sin(theta))
            y-=(v/w)*(math.cos(next_theta)-math.cos(theta))
        theta=next_theta
        dense.append((elapsed+interval,x,y,theta))

    if start_time>0:
        if start_time>=total:
            return []
        first=next((i for i,row in enumerate(dense) if row[0]>=start_time),None)
        if first is None:
            return []
        if dense[first][0]==start_time:
            cropped=dense[first:]
        else:
            previous=dense[first-1]
            following=dense[first]
            fraction=(start_time-previous[0])/(following[0]-previous[0])
            origin=tuple(
                previous[axis]+(following[axis]-previous[axis])*fraction
                for axis in (1,2,3)
            )
            cropped=[(start_time,*origin),*dense[first:]]
        dense=cropped

    origin_x,origin_y,origin_yaw=dense[0][1:]
    c,s=math.cos(origin_yaw),math.sin(origin_yaw)
    points=[]
    for _,sample_x,sample_y,_ in dense:
        dx,dy=sample_x-origin_x,sample_y-origin_y
        points.append([
            round(c*dx+s*dy,6),
            round(-s*dx+c*dy,6),
        ])
    limit=max(2,samples_per_segment*len(planned)+1)
    if len(points)<=limit:
        return points
    indices=sorted({
        round(i*(len(points)-1)/(limit-1))
        for i in range(limit)
    })
    return [points[i] for i in indices]

def quaternion_yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y),
                      1 - 2 * (y*y + z*z))


class StreamTiming:
    """Constant-memory timing statistics over a complete recording."""

    def __init__(self):
        self.count=0
        self.last_wall=None
        self.last_stamp=None
        self.wall_interval_count=0
        self.wall_interval_sum=0.0
        self.sim_interval_count=0
        self.sim_interval_sum=0.0
        self.sim_interval_mean=0.0
        self.sim_interval_m2=0.0
        self.age_count=0
        self.age_sum=0.0
        self.stamp_nonmonotonic=0

    def add(self, wall, sim_recv, stamp):
        if not all(math.isfinite(value) for value in (wall,sim_recv,stamp)):
            return
        self.count+=1
        if self.last_wall is not None:
            interval=wall-self.last_wall
            if interval>0:
                self.wall_interval_count+=1
                self.wall_interval_sum+=interval
        if self.last_stamp is not None:
            interval=stamp-self.last_stamp
            if interval>0:
                self.sim_interval_count+=1
                self.sim_interval_sum+=interval
                delta=interval-self.sim_interval_mean
                self.sim_interval_mean+=delta/self.sim_interval_count
                self.sim_interval_m2+=delta*(interval-self.sim_interval_mean)
            else:
                self.stamp_nonmonotonic+=1
        self.age_count+=1
        self.age_sum+=sim_recv-stamp
        self.last_wall=wall
        self.last_stamp=stamp

    def summary(self):
        return {
            "count":self.count,
            "wall_hz":(
                self.wall_interval_count/self.wall_interval_sum
                if self.wall_interval_count and self.wall_interval_sum>0 else None
            ),
            "sim_hz":(
                self.sim_interval_count/self.sim_interval_sum
                if self.sim_interval_count and self.sim_interval_sum>0 else None
            ),
            "jitter_ms":(
                math.sqrt(max(0.0,self.sim_interval_m2/self.sim_interval_count))*1000
                if self.sim_interval_count else None
            ),
            "mean_age_sim_s":self.age_sum/self.age_count if self.age_count else None,
            "stamp_nonmonotonic":self.stamp_nonmonotonic,
        }


class StreamMeter:
    """Actual header stamp rate (Hz), interval jitter and arrival freshness."""
    def __init__(self):
        self.times = deque(maxlen=250)
        self.arrivals = deque(maxlen=250)
        self.last_wall = None
        self.count = 0
        self.frame = ""
        self.nonmonotonic = 0

    def add(self, stamp, frame=""):
        if not math.isfinite(stamp):
            return
        if self.times and stamp <= self.times[-1]:
            self.nonmonotonic += 1
        else:
            self.times.append(stamp)
        self.count += 1
        self.last_wall = time.monotonic()
        self.arrivals.append(self.last_wall)
        self.frame = frame

    def status(self):
        steps = [b-a for a,b in zip(self.times, list(self.times)[1:]) if b>a]
        age = None if self.last_wall is None else time.monotonic()-self.last_wall
        recent=[t for t in self.arrivals if self.last_wall is not None and t>=time.monotonic()-5.0]
        wall_span=recent[-1]-recent[0] if len(recent)>=2 else 0.0
        wall_hz=round((len(recent)-1)/wall_span,2) if wall_span>0 else None
        return {
            "count": self.count,
            "wall_hz":wall_hz,
            "sim_hz": (round((len(steps) / sum(steps)), 2)
                       if len(steps) >= 3 and sum(steps) > 0 else None),
            "hz": (round((len(steps) / sum(steps)), 2)
                   if len(steps) >= 3 and sum(steps) > 0 else None),
            "jitter_ms": (round(statistics.pstdev(steps)*1000, 3)
                          if len(steps) >= 3 else None),
            "last_age_wall_s": None if age is None else round(age, 3),
            "frame_id": self.frame,
            "stamp_nonmonotonic": self.nonmonotonic,
        }


def finite_pose_rows(rows):
    """Return finite, strictly time-ordered XY-yaw samples."""
    clean=[]
    for row in rows or []:
        if not isinstance(row,dict):
            continue
        try:
            sample={key:float(row[key]) for key in ("t","x","y","yaw")}
        except (KeyError,TypeError,ValueError):
            continue
        if all(math.isfinite(value) for value in sample.values()):
            clean.append(sample)
    clean.sort(key=lambda row:row["t"])
    return [row for i,row in enumerate(clean)
            if i==0 or row["t"]>clean[i-1]["t"]]


def pose_alignment(estimated,truth,start_time=0.0):
    """Find the first timestamp shared by both pose streams at/after start_time.

    Scheduled t=0 is preferred. If one publisher begins a few samples late,
    the comparison starts at the first common timestamp instead of aborting
    the entire run or applying an unrelated coordinate origin.
    """
    try:
        start_time=float(start_time)
    except (TypeError,ValueError):
        return None
    if not math.isfinite(start_time):
        return None
    estimates=finite_pose_rows(estimated)
    references=finite_pose_rows(truth)
    if len(estimates)<2 or len(references)<2:
        return None
    aligned_at=max(start_time,estimates[0]["t"],references[0]["t"])
    if aligned_at>min(estimates[-1]["t"],references[-1]["t"]):
        return None
    estimate_origin=interpolate_pose(estimates,aligned_at)
    truth_origin=interpolate_pose(references,aligned_at)
    if estimate_origin is None or truth_origin is None:
        return None
    return {
        "time":aligned_at,
        "estimated":estimates,
        "truth":references,
        "estimate_origin":estimate_origin,
        "truth_origin":truth_origin,
    }


def interpolate_pose(rows, t):
    if len(rows) < 2 or t < rows[0]["t"] or t > rows[-1]["t"]:
        return None
    stamps = [r["t"] for r in rows]
    j = bisect.bisect_left(stamps, t)
    if j == len(rows):
        return None
    if stamps[j] == t:
        return rows[j]
    if j == 0:
        return None
    a, b = rows[j-1], rows[j]
    delta = b["t"]-a["t"]
    if delta <= 0:
        return None
    k = (t-a["t"])/delta
    return {
        "t": t,
        "x": a["x"] + (b["x"]-a["x"])*k,
        "y": a["y"] + (b["y"]-a["y"])*k,
        "yaw": wrap(a["yaw"] + wrap(b["yaw"]-a["yaw"])*k),
    }


def relative(p, origin):
    """Transform absolute input into the shared Gazebo initial-pose frame."""
    dx,dy=p["x"]-origin["x"],p["y"]-origin["y"]
    c,s=math.cos(origin["yaw"]),math.sin(origin["yaw"])
    return (c*dx+s*dy,-s*dx+c*dy,wrap(p["yaw"]-origin["yaw"]))


def relative_xy_path(rows,origin=None,start_time=0.0):
    """Return XY samples in the supplied or source-local initial-pose frame.

    Samples before the scheduled motion start are intentionally excluded.
    When origin is omitted, it is interpolated from this trajectory at t=0.
    """
    clean=[]
    for row in rows or []:
        if not isinstance(row,dict):
            continue
        try:
            sample={key:float(row[key]) for key in ("t","x","y","yaw")}
        except (KeyError,TypeError,ValueError):
            continue
        if all(math.isfinite(value) for value in sample.values()):
            clean.append(sample)
    clean.sort(key=lambda row:row["t"])
    clean=[row for i,row in enumerate(clean)
           if i==0 or row["t"]>clean[i-1]["t"]]
    at_start=interpolate_pose(clean,start_time)
    if at_start is None:
        return []
    if origin is None:
        origin=at_start
    points=[]
    # Include the exact interpolated alignment pose even when this stream's
    # publisher did not emit a sample at the selected common timestamp.
    x,y,_=relative(at_start,origin)
    points.append([round(x,4),round(y,4)])
    for row in clean:
        if row["t"]<=start_time:
            continue
        x,y,_=relative(row,origin)
        points.append([round(x,4),round(y,4)])
    return points


def _integral_squared_error(rows):
    """Trapezoidal integral of squared error over simulation time."""
    if len(rows) < 2:
        return None
    total = 0.0
    for a, b in zip(rows, rows[1:]):
        dt = float(b["t"]) - float(a["t"])
        if dt > 0:
            total += 0.5 * (float(a["error"])**2 + float(b["error"])**2) * dt
    return total


def pose_error_series(estimated, truth):
    """Compare relative pose change after each stream's first shared sample."""
    alignment=pose_alignment(estimated,truth,0.0)
    if alignment is None:
        return {"position":[],"yaw":[]}
    estimated=alignment["estimated"]
    truth=alignment["truth"]
    aligned_at=alignment["time"]
    estimate_origin=alignment["estimate_origin"]
    truth_origin=alignment["truth_origin"]
    overlap=[row for row in estimated
             if aligned_at<=row["t"]<=truth[-1]["t"]]
    if len(overlap)<5:
        return {"position":[],"yaw":[]}
    position,yaw=[],[]
    for estimate in overlap:
        reference=interpolate_pose(truth,estimate["t"])
        if reference is None:
            continue
        estimate_relative=relative(estimate,estimate_origin)
        reference_relative=relative(reference,truth_origin)
        position_error=math.hypot(
            estimate_relative[0]-reference_relative[0],
            estimate_relative[1]-reference_relative[1],
        )
        yaw_error=math.degrees(wrap(
            estimate_relative[2]-reference_relative[2]
        ))
        stamp=round(float(estimate["t"]),6)
        position.append({"t":stamp,"error":position_error})
        yaw.append({"t":stamp,"error":yaw_error})
    return {"position":position,"yaw":yaw}

def pose_metrics(estimated, truth):
    """Time-align filtered pose to Gazebo truth and score relative motion.

    Each stream is transformed into its own pose frame at the first shared
    timestamp at/after t=0. This removes arbitrary world/odom origin
    differences and measures odometry drift after initialization. Position
    ISE is in m²·s; yaw ISE is in deg²·s.
    """
    series = pose_error_series(estimated, truth)
    position = series["position"]
    yaw = series["yaw"]
    if len(position) < 5 or len(yaw) < 5:
        return None
    position_sq = [row["error"]**2 for row in position]
    yaw_sq = [row["error"]**2 for row in yaw]
    final_position = position[-1]["error"]
    final_yaw = abs(yaw[-1]["error"])
    return {
        "samples": len(position),
        "position_rmse_m": round(math.sqrt(statistics.fmean(position_sq)), 5),
        "position_ise_m2_s": round(_integral_squared_error(position), 8),
        "yaw_rmse_deg": round(math.sqrt(statistics.fmean(yaw_sq)), 3),
        "yaw_ise_deg2_s": round(_integral_squared_error(yaw), 8),
        "final_position_error_m": round(final_position, 5),
        "final_yaw_error_deg": round(final_yaw, 3),
        "initial_pose_aligned": True,
    }


def imu_heading_metrics(estimated, truth):
    if len(estimated)<5 or len(truth)<5:
        return None
    # Madgwick attitude is generally relative; normalize both starts.
    return pose_metrics([{"t":x["t"],"x":0.0,"y":0.0,"yaw":x["yaw"]}
                         for x in estimated],
                        [{"t":x["t"],"x":0.0,"y":0.0,"yaw":x["yaw"]}
                         for x in truth])


def scalar_error_series(estimated, truth, estimate_key, truth_key=None):
    """Time-align one filtered scalar channel to the matching Gazebo channel."""
    truth_key = truth_key or estimate_key
    def finite_samples(rows,key):
        clean=[]
        for row in rows:
            if not isinstance(row,dict):
                continue
            try:
                stamp=float(row["t"])
                value=float(row[key])
            except (KeyError,TypeError,ValueError):
                continue
            if math.isfinite(stamp) and math.isfinite(value):
                clean.append({"t":stamp,key:value})
        return sorted(clean,key=lambda row:row["t"])

    source=finite_samples(truth,truth_key)
    estimates=[row for row in finite_samples(estimated,estimate_key)
               if row["t"]>=0.0]
    source = [row for i, row in enumerate(source)
              if i == 0 or row["t"] > source[i-1]["t"]]
    if len(estimates) < 5 or len(source) < 5:
        return []
    times = [row["t"] for row in source]
    samples = []
    for sample in estimates:
        t = float(sample["t"])
        j = bisect.bisect_left(times, t)
        if j == 0 and t != times[0] or j == len(times):
            continue
        if times[j] == t:
            target = float(source[j][truth_key])
        else:
            p, q = source[j-1], source[j]
            dt = float(q["t"]) - float(p["t"])
            if dt <= 0:
                continue
            target = float(p[truth_key]) + (
                float(q[truth_key]) - float(p[truth_key])
            ) * (t - float(p["t"])) / dt
        samples.append({
            "t": round(t, 6),
            "error": float(sample[estimate_key]) - target,
        })
    return [row for i, row in enumerate(samples)
            if i == 0 or row["t"] > samples[i-1]["t"]]


def velocity_error_metrics(estimated, truth, estimate_key, truth_key=None):
    """Time-align a filtered velocity channel to Gazebo and score RMSE + ISE."""
    series = scalar_error_series(estimated, truth, estimate_key, truth_key)
    if len(series) < 5:
        return None
    squared = [row["error"]**2 for row in series]
    return {
        "samples": len(series),
        "rmse": round(math.sqrt(statistics.fmean(squared)), 5),
        "ise": round(_integral_squared_error(series), 8),
    }


def magnetic_relative_heading_metrics(magnetometer, truth):
    """Evaluate raw magnetic-vector rotation without claiming compass north.

    The atan2(Y,X) magnetic angle must be expected to move with *opposite*
    sign from the robot's ENU heading when field is approximately horizontal
    and the sensor is co-aligned. Both signals are compared relative to their
    respective first time-aligned measurements; this is NOT an absolute
    north-heading or calibrated hard/soft-iron accuracy measurement.
    """
    if len(magnetometer) < 5 or len(truth) < 5:
        return None
    samples = [{"t": x["t"], "yaw": -math.radians(x["raw_field_xy_deg"])}
               for x in magnetometer
               if "raw_field_xy_deg" in x]
    if len(samples) < 5:
        return None
    # Exclude very weak horizontal fields where angle is indeterminate.
    samples = [p for p, m in zip(samples, [
        x for x in magnetometer if "raw_field_xy_deg" in x
    ]) if math.hypot(m["field_x_t"], m["field_y_t"]) > 1e-9]
    if len(samples) < 5:
        return None
    result = imu_heading_metrics(samples, truth)
    return {
        "yaw_rmse_deg": result["yaw_rmse_deg"],
        "samples": result["samples"],
        "reference": "relative magnetic-vector rotation; NOT absolute north",
    } if result else None


def stationary_gyro_stats(raw_imu):
    if len(raw_imu) < 10:
        return None
    rates = [x["gyro_z"] for x in raw_imu if "gyro_z" in x]
    if len(rates) < 10:
        return None
    return {
        "samples": len(rates),
        "gyro_mean_rad_s": round(statistics.fmean(rates), 6),
        "gyro_stddev_rad_s": round(statistics.pstdev(rates), 6),
        "gyro_mean_deg_s": round(math.degrees(statistics.fmean(rates)), 5),
    }


def _downsample_series(rows, limit=350):
    """Keep plot payloads small while preserving the first and last samples."""
    if len(rows) <= limit:
        return rows
    indices = sorted({
        round(index * (len(rows) - 1) / (limit - 1))
        for index in range(limit)
    })
    return [rows[index] for index in indices]


def analyse(snapshot):
    """Score only final filtered odometry against independent Gazebo truth."""
    truth = snapshot.get("ground_truth", [])
    filtered = snapshot.get("ekf", [])
    pose = pose_metrics(filtered, truth)
    linear = velocity_error_metrics(filtered, truth, "vx")
    angular = velocity_error_metrics(filtered, truth, "omega")
    pose_series = pose_error_series(filtered, truth)
    linear_series = scalar_error_series(filtered, truth, "vx")
    angular_series = scalar_error_series(filtered, truth, "omega")

    def metric(rmse, ise, samples):
        if rmse is None or ise is None:
            return None
        return {"rmse": rmse, "ise": ise, "samples": samples}

    return {
        "filtered": {
            "position": metric(
                pose.get("position_rmse_m") if pose else None,
                pose.get("position_ise_m2_s") if pose else None,
                pose.get("samples") if pose else 0,
            ),
            "yaw": metric(
                pose.get("yaw_rmse_deg") if pose else None,
                pose.get("yaw_ise_deg2_s") if pose else None,
                pose.get("samples") if pose else 0,
            ),
            "linear_velocity": metric(
                linear.get("rmse") if linear else None,
                linear.get("ise") if linear else None,
                linear.get("samples") if linear else 0,
            ),
            "angular_velocity": metric(
                angular.get("rmse") if angular else None,
                angular.get("ise") if angular else None,
                angular.get("samples") if angular else 0,
            ),
        },
        "series": {
            "position": _downsample_series(pose_series["position"]),
            "yaw": _downsample_series(pose_series["yaw"]),
            "linear_velocity": _downsample_series(linear_series),
            "angular_velocity": _downsample_series(angular_series),
        },
    }
