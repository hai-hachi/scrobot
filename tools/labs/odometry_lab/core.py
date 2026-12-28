"""ROS-independent odometry, timing, and trajectory evaluation math."""
from __future__ import annotations
from collections import deque
from copy import deepcopy
from pathlib import Path
import bisect
import math
from functools import lru_cache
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


def _rate_profile(distance,max_rate,max_accel,dt=SIM_COMMAND_PERIOD_S):
    """Discrete trapezoidal rate profile with exact integrated displacement."""
    distance=float(distance)
    max_rate=float(max_rate)
    max_accel=float(max_accel)
    if not all(math.isfinite(value) for value in (distance,max_rate,max_accel,dt)):
        raise ValueError("Motion profile values must be finite")
    if distance<=0 or max_rate<=0 or max_accel<=0 or dt<=0:
        raise ValueError("Motion profile inputs must be positive")
    ramp_ticks=max(1,int(math.ceil(max_rate/(max_accel*dt)-1e-12)))
    max_delta=min(max_accel*dt,max_rate/ramp_ticks)
    cruise_ticks=max(0,int(math.ceil(
        distance/(dt*ramp_ticks*max_delta)-ramp_ticks-1e-12
    )))
    delta=distance/(dt*ramp_ticks*(ramp_ticks+cruise_ticks))
    peak=ramp_ticks*delta
    values=[0.0]
    values.extend(index*delta for index in range(1,ramp_ticks+1))
    values.extend([peak]*cruise_ticks)
    values.extend(index*delta for index in range(ramp_ticks-1,-1,-1))
    return values


def _figure8_geometry(u,a=0.5,b=0.5):
    """Rotated Gerono lemniscate starting at the crossing, facing +X."""
    angle=math.atan2(b,a)
    c,s=math.cos(angle),math.sin(angle)
    xb=a*math.sin(u)
    yb=b*math.sin(u)*math.cos(u)
    xpb=a*math.cos(u)
    ypb=b*math.cos(2.0*u)
    xppb=-a*math.sin(u)
    yppb=-2.0*b*math.sin(2.0*u)
    x=c*xb+s*yb
    y=-s*xb+c*yb
    xp=c*xpb+s*ypb
    yp=-s*xpb+c*ypb
    xpp=c*xppb+s*yppb
    ypp=-s*xppb+c*yppb
    tangent_speed=math.hypot(xp,yp)
    curvature=(xp*ypp-yp*xpp)/(tangent_speed**3)
    heading=math.atan2(yp,xp)
    if abs(x)<1e-12:
        x=0.0
    if abs(y)<1e-12:
        y=0.0
    return x,y,heading,tangent_speed,curvature


def _interpolate_table(xs,ys,value):
    index=bisect.bisect_right(xs,value)
    if index<=0:
        return ys[0]
    if index>=len(xs):
        return ys[-1]
    left=index-1
    span=xs[index]-xs[left]
    fraction=(value-xs[left])/span if span>0 else 0.0
    return ys[left]+(ys[index]-ys[left])*fraction


def _figure8_schedule():
    """Build smooth forward commands along a curvature-limited Gerono curve."""
    count=4000
    us=[2.0*math.pi*i/count for i in range(count+1)]
    geometry=[_figure8_geometry(u) for u in us]
    arc=[0.0]
    for i in range(count):
        arc.append(arc[-1]+0.5*(geometry[i][3]+geometry[i+1][3])*(us[i+1]-us[i]))
    curvature=[item[4] for item in geometry]
    curvature_rate=[0.0]*(count+1)
    for i in range(1,count):
        curvature_rate[i]=(curvature[i+1]-curvature[i-1])/(arc[i+1]-arc[i-1])
    curvature_rate[0]=(curvature[1]-curvature[0])/(arc[1]-arc[0])
    curvature_rate[-1]=(curvature[-1]-curvature[-2])/(arc[-1]-arc[-2])

    half=WHEEL_SEPARATION/2.0
    speed_limit=[]
    for k,dk in zip(curvature,curvature_rate):
        ak,adk=abs(k),abs(dk)
        angular_cap=NOMINAL_ANGULAR_RADPS/ak if ak>1e-10 else NOMINAL_LINEAR_MPS
        wheel_cap=MAX_WHEEL_MPS/(1.0+half*ak)
        curve_accel_cap=(
            math.sqrt(0.25*MAX_WHEEL_ACCEL_MPS2/(half*adk))
            if adk>1e-10 else NOMINAL_LINEAR_MPS
        )
        speed_limit.append(min(
            NOMINAL_LINEAR_MPS,angular_cap,wheel_cap,curve_accel_cap
        ))

    tangential_accel=0.4
    speed_profile=list(speed_limit)
    speed_profile[0]=0.0
    speed_profile[-1]=0.0
    for i in range(1,count+1):
        ds=arc[i]-arc[i-1]
        speed_profile[i]=min(
            speed_profile[i],
            math.sqrt(max(0.0,speed_profile[i-1]**2+2*tangential_accel*ds)),
        )
    for i in range(count-1,-1,-1):
        ds=arc[i+1]-arc[i]
        speed_profile[i]=min(
            speed_profile[i],
            math.sqrt(max(0.0,speed_profile[i+1]**2+2*tangential_accel*ds)),
        )

    dt=SIM_COMMAND_PERIOD_S
    total=arc[-1]
    commands=[(0.0,0.0)]
    progress=[0.0]
    travelled=0.0
    previous_speed=0.0
    for _ in range(20000):
        remaining=total-travelled
        if remaining<=1e-6:
            break
        lookahead=travelled+min(0.01,max(1e-6,remaining*0.5))
        local_limit=_interpolate_table(arc,speed_profile,lookahead)
        speed=min(
            local_limit,
            previous_speed+tangential_accel*dt,
            math.sqrt(2*tangential_accel*remaining),
        )
        if speed<=1e-9:
            break
        for _attempt in range(4):
            step=min(remaining,speed*dt)
            k=_interpolate_table(arc,curvature,travelled+0.5*step)
            scale=min(
                1.0,
                NOMINAL_ANGULAR_RADPS/(speed*abs(k)) if abs(k)>1e-9 else 1.0,
                MAX_WHEEL_MPS/(speed*(1.0+half*abs(k))),
            )
            updated=speed*scale
            if abs(updated-speed)<1e-12:
                break
            speed=updated
        step=min(remaining,speed*dt)
        speed=step/dt
        k=_interpolate_table(arc,curvature,travelled+0.5*step)
        commands.append((speed,speed*k))
        travelled+=step
        progress.append(travelled)
        previous_speed=speed

    if progress[-1]<total:
        progress[-1]=total
    commands.append((0.0,0.0))
    progress.append(total)
    return tuple(commands),tuple(progress),tuple(us),tuple(arc)


def _integrate_ideal_commands(commands):
    """Integrate ideal body commands without the physical wheel limiter."""
    x=y=yaw=0.0
    dt=SIM_COMMAND_PERIOD_S
    rows=[(0.0,x,y,yaw,0.0,0.0)]
    for index,(linear,angular) in enumerate(commands):
        if abs(angular)<1e-12:
            x+=linear*math.cos(yaw)*dt
            y+=linear*math.sin(yaw)*dt
        elif abs(linear)<1e-12:
            yaw+=angular*dt
        else:
            next_yaw=yaw+angular*dt
            x+=(linear/angular)*(math.sin(next_yaw)-math.sin(yaw))
            y-=(linear/angular)*(math.cos(next_yaw)-math.cos(yaw))
            yaw=next_yaw
        rows.append((round((index+1)*dt,6),x,y,yaw,linear,angular))
    return tuple(rows)


@lru_cache(maxsize=8)
def _profile_data(profile):
    """Cached ideal commands and time-indexed poses for a motion profile."""
    dt=SIM_COMMAND_PERIOD_S
    if profile=="stationary":
        commands=tuple((0.0,0.0) for _ in range(round(30.0/dt)))
        return commands,_integrate_ideal_commands(commands)

    if profile in ("straight","reverse"):
        direction=1.0 if profile=="straight" else -1.0
        values=_rate_profile(1.6,NOMINAL_LINEAR_MPS,MAX_WHEEL_ACCEL_MPS2,dt)
        commands=tuple((direction*value,0.0) for value in values)
        return commands,_integrate_ideal_commands(commands)

    if profile.startswith("spin"):
        angle=math.radians(int(profile[4:]))
        accel=2.0*MAX_WHEEL_ACCEL_MPS2/WHEEL_SEPARATION
        values=_rate_profile(angle,NOMINAL_ANGULAR_RADPS,accel,dt)
        commands=tuple((0.0,value) for value in values)
        return commands,_integrate_ideal_commands(commands)

    if profile=="square":
        commands=[]
        angular_accel=2.0*MAX_WHEEL_ACCEL_MPS2/WHEEL_SEPARATION
        for _side in range(4):
            commands.extend(
                (value,0.0) for value in _rate_profile(
                    0.5,NOMINAL_LINEAR_MPS,MAX_WHEEL_ACCEL_MPS2,dt
                )
            )
            commands.extend(
                (0.0,value) for value in _rate_profile(
                    math.pi/2.0,NOMINAL_ANGULAR_RADPS,angular_accel,dt
                )
            )
        commands=tuple(commands)
        return commands,_integrate_ideal_commands(commands)

    if profile=="figure8":
        commands,progress,us,arc=_figure8_schedule()
        rows=[(0.0,0.0,0.0,0.0,0.0,0.0)]
        for index,(distance,command) in enumerate(zip(progress,commands)):
            u=_interpolate_table(arc,us,distance)
            x,y,yaw,_,_=_figure8_geometry(u)
            rows.append((
                round((index+1)*dt,6),x,y,yaw,command[0],command[1]
            ))
        return commands,tuple(rows)

    raise ValueError("Unknown odometry test profile: "+str(profile))


def profile_wheel_limit(config):
    """Peak wheel-rim speed in the ideal command schedule."""
    schedule,_=_profile_data(validate(config)["profile"])
    half=WHEEL_SEPARATION/2.0
    return max(
        (max(abs(v-half*w),abs(v+half*w)) for v,w in schedule),
        default=0.0,
    )


def command_schedule(settings):
    """Return the sampled, time-parameterized robot command schedule."""
    return _profile_data(validate(settings)["profile"])[0]


def reference_trajectory(settings,start_time=0.0):
    """Return ideal time-indexed poses and velocities, independent of Gazebo."""
    config=validate(settings)
    try:
        start_time=float(start_time)
    except (TypeError,ValueError) as exc:
        raise ValueError("start_time must be finite and non-negative") from exc
    if not math.isfinite(start_time) or start_time<0:
        raise ValueError("start_time must be finite and non-negative")
    rows=_profile_data(config["profile"])[1]
    if start_time==0.0:
        return [
            {"t":t,"x":x,"y":y,"yaw":yaw,"vx":vx,"omega":omega}
            for t,x,y,yaw,vx,omega in rows
        ]
    times=[row[0] for row in rows]
    pose_rows=[
        {"t":row[0],"x":row[1],"y":row[2],"yaw":row[3]} for row in rows
    ]
    if start_time>times[-1]:
        return []
    origin=interpolate_pose(pose_rows,start_time)
    if origin is None:
        return []
    output=[]
    start_index=bisect.bisect_left(times,start_time)
    for row in rows[start_index:]:
        local=relative(
            {"x":row[1],"y":row[2],"yaw":row[3]},origin
        )
        output.append({
            "t":round(row[0]-start_time,6),
            "x":local[0],"y":local[1],"yaw":local[2],
            "vx":row[4],"omega":row[5],
        })
    if not output or output[0]["t"]>1e-9:
        output.insert(0,{
            "t":0.0,"x":0.0,"y":0.0,"yaw":0.0,
            "vx":_interpolate_table(times,[row[4] for row in rows],start_time),
            "omega":_interpolate_table(times,[row[5] for row in rows],start_time),
        })
    else:
        output[0].update({"t":0.0,"x":0.0,"y":0.0,"yaw":0.0})
    return output


def segments(settings):
    """Expose the sampled command schedule as 100 Hz motion segments."""
    return [
        (SIM_COMMAND_PERIOD_S,v,w)
        for v,w in command_schedule(settings)
    ]


def sequence_command(config,elapsed):
    schedule=command_schedule(config)
    if elapsed<0:
        return 0.0,0.0,False
    index=int(math.floor(float(elapsed)/SIM_COMMAND_PERIOD_S+1e-9))
    if index>=len(schedule):
        return 0.0,0.0,True
    linear,angular=schedule[index]
    return linear,angular,False


def duration(settings):
    return len(command_schedule(settings))*SIM_COMMAND_PERIOD_S


def reference_path(settings,samples_per_segment=24,start_time=0.0):
    """Return the ideal XY reference, never the limiter-shaped command path."""
    if (isinstance(samples_per_segment,bool) or
            not isinstance(samples_per_segment,int) or samples_per_segment<1):
        raise ValueError("samples_per_segment must be a positive integer")
    if validate(settings)["profile"]=="stationary":
        return [[0.0,0.0]]
    rows=reference_trajectory(settings,start_time=start_time)
    if not rows:
        return []
    points=[[round(row["x"],6),round(row["y"],6)] for row in rows]
    limit=max(512,samples_per_segment*16)
    if len(points)>limit:
        indices=sorted({
            round(index*(len(points)-1)/(limit-1))
            for index in range(limit)
        })
        points=[points[index] for index in indices]
    return points

def quaternion_yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y),
                      1 - 2 * (y*y + z*z))


class SimulationClockGuard:
    """Distinguish an expected managed-Gazebo restart from a clock fault.

    The ROS bridge stays alive while the managed Gazebo process is replaced.
    During that interval /clock may retain the old time and then jump back to
    zero. A restart is acknowledged only after the new process is launched
    and the clock either visibly rewinds or starts advancing from an initial
    near-zero epoch. Any later backward jump is unexpected and aborts a run.
    """

    def __init__(self):
        self.last_time=None
        self.restart_time=None
        self.awaiting_restart=False
        self.process_started=False

    @property
    def ready(self):
        return not self.awaiting_restart

    def expect_restart(self,current_time):
        current_time=float(current_time)
        if not math.isfinite(current_time):
            raise ValueError("Simulation clock must be finite")
        self.restart_time=current_time
        self.awaiting_restart=True
        self.process_started=False
        self.last_time=current_time

    def mark_process_started(self):
        if self.awaiting_restart:
            self.process_started=True

    def observe(self,current_time):
        """Return normal, waiting, expected_reset or unexpected_reset."""
        current_time=float(current_time)
        if not math.isfinite(current_time):
            raise ValueError("Simulation clock must be finite")

        if self.awaiting_restart:
            if not self.process_started:
                return "waiting"
            baseline=self.restart_time or 0.0
            if baseline>0.02:
                if current_time>=baseline-0.02:
                    return "waiting"
            elif current_time<=0.02:
                return "waiting"

            self.awaiting_restart=False
            self.restart_time=None
            self.last_time=current_time
            return "expected_reset"

        if (self.last_time is not None and
                current_time<self.last_time-0.02):
            self.last_time=current_time
            return "unexpected_reset"

        self.last_time=current_time
        return "normal"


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
    """Compare both pose streams in the same Gazebo initial-pose frame.

    The EKF is seeded with the known ODOMETRY spawn pose. Re-zeroing the EKF
    to its own first sample would hide an incorrect initial x/y/yaw seed, so
    both streams use the Gazebo pose at the first shared timestamp as the
    common comparison origin.
    """
    alignment=pose_alignment(estimated,truth,0.0)
    if alignment is None:
        return {"position":[],"yaw":[]}
    estimated=alignment["estimated"]
    truth=alignment["truth"]
    aligned_at=alignment["time"]
    shared_origin=alignment["truth_origin"]
    overlap=[row for row in estimated
             if aligned_at<=row["t"]<=truth[-1]["t"]]
    if len(overlap)<5:
        return {"position":[],"yaw":[]}
    position,yaw=[],[]
    for estimate in overlap:
        reference=interpolate_pose(truth,estimate["t"])
        if reference is None:
            continue
        estimate_relative=relative(estimate,shared_origin)
        reference_relative=relative(reference,shared_origin)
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
    """Score filtered pose against truth in the known initial-pose frame.

    Both streams use the Gazebo pose at the first shared timestamp as their
    common origin. The EKF is pre-seeded from the same spawn pose, so an
    incorrect initial x/y/yaw estimate remains visible instead of being
    independently re-zeroed. Position ISE is in m²·s; yaw ISE is in deg²·s.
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
    """Score ideal-to-ground-truth tracking and estimator-to-truth accuracy."""
    truth=snapshot.get("ground_truth",[])
    filtered=snapshot.get("ekf",[])
    reference=snapshot.get("reference",[])

    physical_pose=pose_metrics(truth,reference) if reference else None
    physical_linear=(
        velocity_error_metrics(truth,reference,"vx") if reference else None
    )
    physical_angular=(
        velocity_error_metrics(truth,reference,"omega") if reference else None
    )
    physical_pose_series=(
        pose_error_series(truth,reference) if reference else
        {"position":[],"yaw":[]}
    )
    physical_linear_series=(
        scalar_error_series(truth,reference,"vx") if reference else []
    )
    physical_angular_series=(
        scalar_error_series(truth,reference,"omega") if reference else []
    )

    pose=pose_metrics(filtered,truth)
    linear=velocity_error_metrics(filtered,truth,"vx")
    angular=velocity_error_metrics(filtered,truth,"omega")
    pose_series=pose_error_series(filtered,truth)
    linear_series=scalar_error_series(filtered,truth,"vx")
    angular_series=scalar_error_series(filtered,truth,"omega")

    def metric(rmse,ise,samples):
        if rmse is None or ise is None:
            return None
        return {"rmse":rmse,"ise":ise,"samples":samples}

    def pose_group(result):
        return {
            "position":metric(
                result.get("position_rmse_m") if result else None,
                result.get("position_ise_m2_s") if result else None,
                result.get("samples") if result else 0,
            ),
            "yaw":metric(
                result.get("yaw_rmse_deg") if result else None,
                result.get("yaw_ise_deg2_s") if result else None,
                result.get("samples") if result else 0,
            ),
        }

    def velocity_group(linear_result,angular_result):
        return {
            "linear_velocity":metric(
                linear_result.get("rmse") if linear_result else None,
                linear_result.get("ise") if linear_result else None,
                linear_result.get("samples") if linear_result else 0,
            ),
            "angular_velocity":metric(
                angular_result.get("rmse") if angular_result else None,
                angular_result.get("ise") if angular_result else None,
                angular_result.get("samples") if angular_result else 0,
            ),
        }

    return {
        "physical":{
            **pose_group(physical_pose),
            **velocity_group(physical_linear,physical_angular),
        },
        "filtered":{
            **pose_group(pose),
            **velocity_group(linear,angular),
        },
        "physical_series":{
            "position":_downsample_series(physical_pose_series["position"]),
            "yaw":_downsample_series(physical_pose_series["yaw"]),
            "linear_velocity":_downsample_series(physical_linear_series),
            "angular_velocity":_downsample_series(physical_angular_series),
        },
        "series":{
            "position":_downsample_series(pose_series["position"]),
            "yaw":_downsample_series(pose_series["yaw"]),
            "linear_velocity":_downsample_series(linear_series),
            "angular_velocity":_downsample_series(angular_series),
        },
    }
