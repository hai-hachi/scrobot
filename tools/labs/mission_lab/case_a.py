"""Simulation-only Case A evaluator. Run against an isolated localization_check launch."""
import argparse
import json
import math
import time
from pathlib import Path


def errors(estimate, truth):
    return (math.hypot(estimate[0]-truth[0], estimate[1]-truth[1]),
            abs(math.atan2(math.sin(estimate[2]-truth[2]), math.cos(estimate[2]-truth[2]))))


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=60)
    parser.add_argument('--speed', type=float, default=.3)
    parser.add_argument('--position-tolerance', type=float, default=.1)
    parser.add_argument('--heading-tolerance', type=float, default=5)
    parser.add_argument('--hold', type=float, default=2)
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.timeout,args.speed,args.position_tolerance,args.heading_tolerance,args.hold)) or args.speed > .6:
        parser.error('positive finite parameters required; speed <= 0.6 rad/s')
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from apriltag_msgs.msg import AprilTagDetectionArray
    from scrobot_interfaces.action import Relocalize
    from tf2_ros import Buffer, TransformListener, TransformException

    rclpy.init()
    node = rclpy.create_node('mission_case_a', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pub = node.create_publisher(TwistStamped, '/cmd_vel_relocalization', 10)
    client = ActionClient(node, Relocalize, '/relocalize')
    state = {'truth': None, 'tags': [], 'tag_time': 0.0}
    def truth_cb(msg):
        p = msg.pose.pose
        state['truth'] = (msg.header.stamp, (p.position.x,p.position.y,yaw(p.orientation)))
    def tags_cb(msg):
        state['tags'] = [int(d.id) for d in msg.detections]
        state['tag_time'] = time.monotonic()
    node.create_subscription(Odometry,'/evaluation/ground_truth_odom',truth_cb,qos_profile_sensor_data)
    node.create_subscription(AprilTagDetectionArray,'/apriltag/detections',tags_cb,qos_profile_sensor_data)
    def command(speed):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.angular.z = speed
        pub.publish(msg)
    def spin():
        rclpy.spin_once(node, timeout_sec=.05)
    def sim():
        return node.get_clock().now().nanoseconds / 1e9
    rows = []
    result = {'status':'error','samples':rows}
    handle = None
    pending = None
    start = None
    try:
        deadline = time.monotonic()+30
        while not (client.server_is_ready() and state['truth'] and sim()>0):
            if time.monotonic()>deadline:
                raise RuntimeError('localization action, truth or clock unavailable')
            spin()
        start = sim()
        wall_deadline = time.monotonic()+max(120,args.timeout*5)
        def expired():
            return sim()-start >= args.timeout or time.monotonic() >= wall_deadline
        while not expired():
            spin()
            if state['tags'] and time.monotonic()-state['tag_time']<.5:
                result['acquisition_s']=sim()-start
                break
            command(args.speed)
        else:
            raise TimeoutError('tag acquisition timed out')
        command(0.)
        settle = sim()+1
        while sim()<settle and not expired():
            command(0.)
            spin()
        if expired():
            raise TimeoutError('stationary settling timed out')
        goal = Relocalize.Goal()
        goal.preferred_tag_id=-1
        goal.sample_count=15
        goal.timeout_sec=max(.1,args.timeout-(sim()-start))
        pending=client.send_goal_async(goal)
        while not pending.done() and not expired():
            spin()
        if not pending.done():
            raise TimeoutError('action acceptance timed out')
        handle=pending.result()
        if not handle.accepted:
            raise RuntimeError('relocalization goal rejected')
        future=handle.get_result_async()
        while not future.done() and not expired():
            spin()
        if not future.done():
            raise TimeoutError('relocalization timed out')
        correction=future.result().result
        if not correction.success:
            raise RuntimeError(correction.message)
        result['used_tag_ids']=list(correction.used_tag_ids)
        result['correction_s']=sim()-start
        stable=None
        last_stamp=None
        while not expired():
            spin()
            stamp,truth=state['truth']
            key=(stamp.sec,stamp.nanosec)
            if key==last_stamp:
                continue
            try:
                tf=buffer.lookup_transform('map','base_footprint',Time.from_msg(stamp)).transform
            except TransformException:
                continue
            last_stamp=key
            t=stamp.sec+stamp.nanosec/1e9-start
            if t<0:
                continue
            estimate=(tf.translation.x,tf.translation.y,yaw(tf.rotation))
            p,h=errors(estimate,truth)
            rows.append({'t':t,'position_error_m':p,'heading_error_deg':math.degrees(h),'estimate':estimate,'truth':truth})
            if p<=args.position_tolerance and math.degrees(h)<=args.heading_tolerance:
                if stable is None:
                    stable=t
                if t-stable>=args.hold:
                    result.update(status='success',convergence_s=stable)
                    break
            else:
                stable=None
        else:
            raise TimeoutError('pose convergence timed out')
    except (Exception, KeyboardInterrupt) as exc:
        result.update(status='cancelled' if isinstance(exc,KeyboardInterrupt) else 'error',message=str(exc))
    finally:
        if handle is None and pending is not None:
            deadline=time.monotonic()+2
            while not pending.done() and time.monotonic()<deadline:
                spin()
            if pending.done():
                handle=pending.result()
        if handle is not None and handle.accepted and result['status']!='success':
            handle.cancel_goal_async()
        for _ in range(5):
            command(0.)
            spin()
        if rows:
            for key in ('position_error_m','heading_error_deg'):
                result[key+'_rmse']=math.sqrt(sum(r[key]**2 for r in rows)/len(rows))
                result[key+'_ise']=sum((b['t']-a['t'])*(a[key]**2+b[key]**2)/2 for a,b in zip(rows,rows[1:]))
        args.output.parent.mkdir(parents=True,exist_ok=True)
        temp=args.output.with_suffix('.tmp')
        temp.write_text(json.dumps(result,indent=2))
        temp.replace(args.output)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result['status']=='success' else 1


if __name__=='__main__':
    raise SystemExit(main())
