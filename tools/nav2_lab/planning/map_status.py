#!/usr/bin/env python3
"""One low-overhead monitor: actual topic Hz, TF readiness and RViz scene overlays.

Court lines are extracted from the calibrated Gazebo SDF (not invented).
Robot and goal are ARROW markers; only a small camera-frame cube is drawn,
not the heavy robot mesh. Pose display updates from a tiny JSON file.
"""
import argparse
import ast
from collections import deque
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import time
import yaml

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from court_visual import court_lines
from scene_grid import obstacle_positions, rasterize


TOPICS = (
    ("/clock", Clock, "best_effort"),
    ("/map", OccupancyGrid, "latched"),
    ("/nav2_lab/scene_map", OccupancyGrid, "latched"),
    ("/global_costmap/costmap", OccupancyGrid, "latched"),
    ("/global_costmap/costmap_updates", OccupancyGridUpdate, "latched"),
)


def frequency(times, now):
    """Wall-time reception Hz over the last ~5s, not configured ROS rates."""
    recent=[stamp for stamp in times if stamp>=now-5.0]
    if len(recent)<2:return None
    span=recent[-1]-recent[0]
    return round((len(recent)-1)/span,1) if span>0.04 else None


def marker(ns,mid,kind,frame="map",color=(.85,.90,.95,1.0)):
    m=Marker()
    m.header.frame_id=frame
    m.ns=ns;m.id=mid;m.type=kind;m.action=Marker.ADD
    m.pose.orientation.w=1.
    m.color.r,m.color.g,m.color.b,m.color.a=color
    return m


def court_box_markers(geometry):
    """Solid, fixed-orientation CUBE markers. No viewer-facing ribbon strips."""
    result=MarkerArray()
    styles=(
        ("court_line_boxes",(1.0,1.0,.94,1.0)),
        ("court_outline_boxes",(.55,1.0,.25,1.0)),
        ("clearance_outline_boxes",(1.0,.32,.65,1.0)),
    )
    for group,color in styles:
        for item in geometry[group]:
            solid=marker("fixed_"+group,len(result.markers),
                         Marker.CUBE,frame="map",color=color)
            solid.pose.position.x=float(item["x"])
            solid.pose.position.y=float(item["y"])
            solid.pose.position.z=.09  # fixed plane just above Nav2 occupancy
            angle=float(item["yaw"])
            solid.pose.orientation.z=math.sin(angle/2)
            solid.pose.orientation.w=math.cos(angle/2)
            solid.scale.x=float(item["length"])
            solid.scale.y=float(item["width"])
            solid.scale.z=.016
            result.markers.append(solid)
    return result


def scene_markers(geometry,robot,goal,footprint=None):
    """Robot and goal poses remain independent of fixed court geometry."""
    results=MarkerArray()
    for mid,name,pose,color in (
        (0,"robot",robot,(1.,.73,.28,1.)),
        (1,"goal",goal,(.28,.80,1.,1.)),
    ):
        arrow=marker("poses",mid,Marker.ARROW,color=color)
        yaw=math.radians(float(pose["yaw_deg"]))
        x,y=float(pose["x"]),float(pose["y"])
        # Explicit end points select RViz's arrow geometry where the scales
        # mean shaft diameter, head diameter and head LENGTH (not xyz axes).
        # Two equal 0.35 m segments: shaft length == pointed taper length.
        shaft_length=.35
        head_length=.35
        arrow.points=[
            Point(x=x,y=y,z=.20),
            Point(x=x+(shaft_length+head_length)*math.cos(yaw),
                  y=y+(shaft_length+head_length)*math.sin(yaw),z=.20),
        ]
        arrow.scale.x=.10     # former 0.15 m thickness reduced by one third
        arrow.scale.y=.16     # slim, distinguishable triangular head
        arrow.scale.z=head_length
        results.markers.append(arrow)
    if footprint:
        # Production Nav2 global footprint is the true 2-D collision zone;
        # rotate it with robot heading, do not infer from visual meshes.
        perimeter=marker("robot_footprint",0,Marker.LINE_STRIP,
                         color=(1.,.25,.85,1.))
        perimeter.scale.x=.025
        angle=math.radians(float(robot["yaw_deg"]))
        ca,sa=math.cos(angle),math.sin(angle)
        px,py=float(robot["x"]),float(robot["y"])
        for bx,by in list(footprint)+[footprint[0]]:
            perimeter.points.append(Point(
                x=px+ca*bx-sa*by,y=py+sa*bx+ca*by,z=.24))
        results.markers.append(perimeter)
    return results


def read_footprint(config_path):
    """Extract actual global collision footprint from the generated Nav2 YAML."""
    params=yaml.safe_load(Path(config_path).read_text())
    value=params["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"]
    coords=ast.literal_eval(value) if isinstance(value,str) else value
    if not isinstance(coords,list) or len(coords)<3:
        raise ValueError("Nav2 collision footprint needs >= 3 vertices")
    result=[]
    for pair in coords:
        if not isinstance(pair,(list,tuple)) or len(pair)!=2:
            raise ValueError("Invalid footprint vertex")
        x,y=map(float,pair)
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("Non-finite footprint vertex")
        result.append((x,y))
    return result


def camera_link_marker():
    # Camera frame only: no RobotModel mesh or chassis links.
    body=marker("camera_link",0,Marker.CUBE,frame="camera_depth_frame",
                color=(.29,.77,1.,.95))
    body.scale.x=.12
    body.scale.y=.08
    body.scale.z=.055
    body.pose.orientation.w=1.
    return body


class Monitor(Node):
    def __init__(self,output,world,pose_file,nav2_params):
        super().__init__("nav2_lab_map_status",
            parameter_overrides=[Parameter("use_sim_time",Parameter.Type.BOOL,True)],
            automatically_declare_parameters_from_overrides=True)
        self.output=Path(output)
        self.pose_file=Path(pose_file)
        self.geometry=court_lines(world)
        self.footprint=read_footprint(nav2_params)
        self.started=time.monotonic()
        self.sim_time_s=None
        self.clock_marks=deque(maxlen=1024)
        self.records={}
        self.base_map=None
        self.scene_revision=-1
        self.obstacle_revision=-1
        self.last_grid=None
        self.last_obstacle_count=0
        self.topic_times={name:deque(maxlen=256) for name,_,_ in TOPICS}
        self.topic_sim_times={name:deque(maxlen=256) for name,_,_ in TOPICS}
        self.buffer=Buffer()
        self.listener=TransformListener(self.buffer,self)
        qos_map=QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        qos_live=QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)
        for topic, msgtype, qos_name in TOPICS:
            qos={"best_effort":qos_profile_sensor_data,
                 "reliable":qos_live,"latched":qos_map}[qos_name]
            # Avoid fully deserializing ~10 MB depth clouds just for Hz:
            # raw=True gives serialized bytes and reduces monitor CPU load.
            self.create_subscription(
                msgtype,topic,
                lambda msg, topic=topic:self.received(topic,msg),qos,
                raw=(topic=="/camera/camera/depth/points"))
        self.court_pub=self.create_publisher(MarkerArray,
            "/nav2_lab/court_lines",qos_map)
        self.poses_pub=self.create_publisher(MarkerArray,
            "/nav2_lab/pose_arrows",qos_map)
        self.scene_map_pub=self.create_publisher(OccupancyGrid,"/nav2_lab/scene_map",qos_map)
        self.create_timer(.05,self.tick)
        self.last_write=0.
        self.last_publish=0.
        self.court_published=False
        self.fixed_court=court_box_markers(self.geometry)

    def received(self,topic,msg):
        now=time.monotonic()
        if topic=="/clock":
            self.sim_time_s=msg.clock.sec+msg.clock.nanosec*1e-9
            self.clock_marks.append((now,self.sim_time_s))
        self.topic_times[topic].append(now)
        self.topic_sim_times[topic].append(self.sim_time_s)
        if topic=="/global_costmap/costmap_updates":
            self.records[topic]={
                "received":True,
                "frame":msg.header.frame_id,
                "width":int(msg.width),"height":int(msg.height),
                "_wall_time":now,
            }
        if topic=="/map":
            self.base_map=msg
            self.last_grid=None
        if topic in ("/map","/nav2_lab/scene_map","/global_costmap/costmap"):
            # Count occupied cells only on full-map events, not updates.
            self.records[topic]={
                "received":True,"frame":msg.header.frame_id,
                "width":int(msg.info.width),"height":int(msg.info.height),
                "resolution_m":float(msg.info.resolution),
                "occupied_cells":sum(1 for value in msg.data if value>=99),
                "_wall_time":now,
            }

    def publish_visuals(self):
        try: scene=json.loads(self.pose_file.read_text())
        except (OSError,ValueError):return
        objects=obstacle_positions(scene["obstacles"],self.sim_time_s or 0.,scene["epochs"])
        poses=scene_markers(self.geometry,scene["robot"],scene["goal"],self.footprint)
        if not self.court_published:
            self.court_pub.publish(self.fixed_court)
            self.court_published=True
        stamp=self.get_clock().now().to_msg()
        for i,obj in enumerate(objects):
            box=obj["kind"]=="box"
            item=marker("virtual_obstacles",i,Marker.CUBE if box else Marker.CYLINDER,
                        color=(.8,.55,.3,.95) if box else (.35,.62,.95,.95))
            item.pose.position.x=obj["x"]
            item.pose.position.y=obj["y"]
            item.scale.x=item.scale.y=obj["size"] if box else .48
            item.scale.z=obj["size"] if box else 1.74
            item.pose.position.z=item.scale.z/2.
            poses.markers.append(item)
        for i in range(len(objects),self.last_obstacle_count):
            item=marker("virtual_obstacles",i,Marker.CUBE)
            item.action=Marker.DELETE
            poses.markers.append(item)
        self.last_obstacle_count=len(objects)
        for item in poses.markers:item.header.stamp=stamp
        self.poses_pub.publish(poses)
        if self.base_map is None:return
        info=self.base_map.info
        grid=rasterize(self.base_map.data,info.width,info.height,info.resolution,
                       info.origin.position.x,info.origin.position.y,objects)
        if grid!=self.last_grid or scene["obstacle_revision"]!=self.obstacle_revision:
            msg=OccupancyGrid()
            msg.header.frame_id="map"
            msg.header.stamp=stamp
            msg.info=deepcopy(info)
            msg.data=grid
            self.scene_map_pub.publish(msg)
            self.last_grid=grid
        self.scene_revision=scene["revision"]
        self.obstacle_revision=scene["obstacle_revision"]

    def real_time_factor(self,now):
        """Measure sim seconds / wall seconds from /clock over a recent window."""
        if not self.clock_marks:
            return None
        if now-self.clock_marks[-1][0]>1.5:
            return 0.0  # Gazebo stopped or paused
        marks=[item for item in self.clock_marks if item[0]>=now-3.]
        if len(marks)<2:return None
        wall=marks[-1][0]-marks[0][0]
        if wall<=.1:return None
        sim=max(0.0,marks[-1][1]-marks[0][1])
        return round(sim/wall,2)

    def tick(self):
        now=time.monotonic()
        if now-self.last_publish>=.08:
            self.publish_visuals()
            self.last_publish=now
        if now-self.last_write<.12:return
        self.last_write=now
        status={"scene_revision":self.scene_revision,"obstacle_revision":self.obstacle_revision}
        for label,topic in (("static_map","/nav2_lab/scene_map"),
                            ("global_costmap","/global_costmap/costmap"),
                            ("global_costmap_updates","/global_costmap/costmap_updates")):
            data=self.records.get(topic)
            if not data:
                status[label]={"received":False}
            else:
                status[label]={key:value for key,value in data.items()
                               if not key.startswith("_")}
                status[label]["last_wall_age_s"]=round(
                    now-data["_wall_time"],2)
        transforms={}
        for target,source in (("map","odom"),("map","base_footprint")):
            transforms[target+"_to_"+source]=self.buffer.can_transform(
                target,source,Time())
        status["tf"]=transforms
        status["ready"]=bool(
            status["static_map"]["received"] and
            status["global_costmap"]["received"] and
            transforms["map_to_base_footprint"])
        status["topic_hz"]={}
        for topic,_,qos in TOPICS:
            samples=self.topic_times[topic]
            age=round(now-samples[-1],2) if samples else None
            recent=[(wall,sim) for wall,sim in
                    zip(samples,self.topic_sim_times[topic])
                    if wall>=now-5. and sim is not None]
            sim_span=recent[-1][1]-recent[0][1] if len(recent)>=2 else 0.
            # Full OccupancyGrid publications are change/latch events, not
            # periodic targets; do not report a misleading low Hz.
            event_topic=(topic in ("/map","/nav2_lab/scene_map","/global_costmap/costmap",
                                  "/global_costmap/costmap_updates"))
            wall_hz=None if event_topic else frequency(samples,now)
            sim_hz=(round((len(recent)-1)/sim_span,1)
                    if not event_topic and sim_span>1e-6 else None)
            status["topic_hz"][topic]={
                "hz":wall_hz,  # Legacy display/API compatibility.
                "wall_hz":wall_hz,"sim_hz":sim_hz,
                "rate_basis":"arrival /clock progression",
                "received":bool(samples),
                "samples":len(samples),
                "age_s":age,
                "latched":event_topic,
            }
        status["uptime_wall_s"]=round(now-self.started,1)
        status["sim_time_s"]=self.sim_time_s
        status["real_time_factor"]=self.real_time_factor(now)
        if not status["static_map"]["received"]:
            status["hint"]="No /map: map_server must be active with the generated court YAML."
        elif not status["global_costmap"]["received"]:
            status["hint"]="No full global costmap received: check planner lifecycle and transient-local QoS."
        elif status["global_costmap_updates"]["received"]:
            status["hint"]="Full map and incremental costmap updates observed. An old full-map timestamp does not mean the costmap is stale."
        elif not transforms["map_to_base_footprint"]:
            status["hint"]="Missing TF map -> odom -> base_footprint."
        else:
            status["hint"]="Virtual scene and global costmap ready."
        self.output.parent.mkdir(parents=True,exist_ok=True)
        temp=self.output.with_suffix(".tmp")
        temp.write_text(json.dumps(status,indent=2))
        os.replace(temp,self.output)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--output",required=True,type=Path)
    p.add_argument("--world",required=True,type=Path)
    p.add_argument("--pose-file",required=True,type=Path)
    p.add_argument("--nav2-params",required=True,type=Path)
    args=p.parse_args()
    rclpy.init()
    node=Monitor(args.output,args.world,args.pose_file,args.nav2_params)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=="__main__":main()
