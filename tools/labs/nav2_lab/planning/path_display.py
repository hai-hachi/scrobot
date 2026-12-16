#!/usr/bin/env python3
"""Persistent Nav2-path overlays for RViz, one topic/color per planner."""
import argparse
import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from core import PLANNERS


class Overlay(Node):
    def __init__(self, cache, scene_file):
        super().__init__("nav2_lab_path_display",
            parameter_overrides=[Parameter("use_sim_time",Parameter.Type.BOOL,True)],
            automatically_declare_parameters_from_overrides=True)
        self.cache=Path(cache)
        self.scene_file=Path(scene_file)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        self.pubs={p:self.create_publisher(NavPath,"/nav2_lab/paths/"+p,qos)
                   for p in PLANNERS}
        self.seen={}
        self.create_timer(.10,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def clear(self,name,publisher):
        if name in self.seen:
            empty=NavPath()
            empty.header.frame_id="map"
            empty.header.stamp=self.get_clock().now().to_msg()
            publisher.publish(empty)
            self.seen.pop(name,None)

    def tick(self):
        try: revision=json.loads(self.scene_file.read_text())["revision"]
        except (OSError,ValueError,KeyError):return
        for name,publisher in self.pubs.items():
            filepath=self.cache/(name+".json")
            try:
                stat=filepath.stat()
                key=(revision,stat.st_mtime_ns,stat.st_size)
                if self.seen.get(name)==key:continue
                data=json.loads(filepath.read_text())
                if data.get("scene_revision")!=revision:
                    self.clear(name,publisher)
                    continue
                msg=NavPath()
                msg.header.frame_id=data.get("frame_id","map")
                msg.header.stamp=self.get_clock().now().to_msg()
                for i,(px,py) in enumerate(data["points"]):
                    pose=PoseStamped()
                    pose.header=msg.header
                    pose.pose.position.x=float(px)
                    pose.pose.position.y=float(py)
                    yaw=data.get("yaws",[])[i] if i<len(data.get("yaws",[])) else 0.
                    pose.pose.orientation.z=math.sin(yaw/2.)
                    pose.pose.orientation.w=math.cos(yaw/2.)
                    msg.poses.append(pose)
                publisher.publish(msg)
                self.seen[name]=key
            except FileNotFoundError:
                self.clear(name,publisher)
            except (OSError,ValueError,KeyError,TypeError) as exc:
                self.get_logger().warn(f"Bad overlay {name}: {exc}")


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--cache",required=True,type=Path)
    p.add_argument("--scene-file",required=True,type=Path)
    a=p.parse_args()
    rclpy.init()
    node=Overlay(a.cache,a.scene_file)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=="__main__":
    main()
