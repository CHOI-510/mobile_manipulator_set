"""Drive measurements, precise parking, and optional Nav2 staging."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

from .pick_place import MotionFailure, stamped_pose
from .traction import model_pose


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def yaw(pose):
    return Rotation.from_quat(pose[3:]).as_euler('xyz')[2]


class Drive(Node):
    def __init__(self, mecanum=True, nav2=False):
        super().__init__('testbed_drive')
        self.topic = '/drive_controller/reference' if mecanum else '/drive_controller/cmd_vel'
        self.odom_topic = '/drive_controller/odometry' if mecanum else '/drive_controller/odom'
        self.mecanum = mecanum
        self.publisher = self.create_publisher(TwistStamped, self.topic, 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pose = None
        self.pose_wall = 0.
        self.recent = deque(maxlen=60)
        self.odom = None
        self.nav_active = False
        self.command_wall = 0.
        self.nav = None
        self.create_subscription(TFMessage, '/model/ridgeback/pose', self.on_pose, 20)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        if nav2:
            from nav2_msgs.action import NavigateToPose

            self.nav_type = NavigateToPose
            self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.create_subscription(TwistStamped, '/testbed/nav_cmd_vel', self.on_nav_command, 10)

    def on_pose(self, msg):
        update = model_pose(msg, 'ridgeback')
        if update is not None:
            self.pose = update[1]
            self.pose_wall = time.monotonic()
            self.recent.append((self.pose_wall, self.pose))

    def on_odom(self, msg):
        self.odom = msg

    def on_nav_command(self, msg):
        if self.nav_active:
            twist = msg.twist
            self.command(twist.linear.x, twist.linear.y, twist.angular.z)

    def command(self, x=0., y=0., rotation=0.):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = float(x), float(y), float(rotation)
        self.publisher.publish(msg)
        self.command_wall = time.monotonic()

    def stream(self, x=0., y=0., rotation=0.):
        if time.monotonic() - self.command_wall >= .035:
            self.command(x, y, rotation)

    def wait(self, condition, guard):
        while not condition():
            guard()
            rclpy.spin_once(self, timeout_sec=.02)
        guard()

    def settle(self, duration=.5, timeout=6.):
        if not rclpy.ok():
            return False
        end = time.monotonic() + duration
        deadline = end + timeout
        self.command()
        while rclpy.ok() and time.monotonic() < deadline:
            if time.monotonic() >= end and self.stopped():
                return True
            self.stream()
            rclpy.spin_once(self, timeout_sec=.02)
        return self.stopped()

    def navigate(self, x, y, heading, guard):
        if self.nav is None:
            return
        ready_end = time.monotonic() + 15.

        def available():
            if time.monotonic() > ready_end:
                raise MotionFailure('nav2_unavailable', 'NavigateToPose action is unavailable')
            return self.nav.server_is_ready()

        self.wait(available, guard)
        # Stop short of the precise endpoint, then use the simulation pose
        # feedback to close the final few centimetres.
        x -= .12 * math.cos(heading)
        y -= .12 * math.sin(heading)
        goal = self.nav_type.Goal()
        goal.pose = stamped_pose('map', [x, y, 0., 0., 0., math.sin(heading / 2), math.cos(heading / 2)])
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        response = self.nav.send_goal_async(goal)
        handle = None
        self.nav_active = True
        try:
            self.wait(response.done, guard)
            handle = response.result()
            if not handle.accepted:
                raise MotionFailure('nav2_rejected', 'Nav2 rejected the staging pose')
            outcome = handle.get_result_async()
            self.wait(outcome.done, guard)
            if outcome.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise MotionFailure('nav2_failed', 'Nav2 staging goal did not succeed')
        except MotionFailure:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            else:
                def cancel_late(future):
                    if future.result().accepted:
                        future.result().cancel_goal_async()
                response.add_done_callback(cancel_late)
            raise
        finally:
            self.nav_active = False
            self.command()

    def ready(self, guard):
        deadline = time.monotonic() + 12.

        def check():
            if time.monotonic() >= deadline:
                raise MotionFailure('sim_unavailable', 'Gazebo clock, odometry or base pose is unavailable')
            guard()

        self.wait(lambda: self.pose is not None and self.odom is not None
                  and self.get_clock().now().nanoseconds > 0, check)

    def park(self, x, y, heading, guard, progress):
        if not np.isfinite([x, y, heading]).all():
            raise MotionFailure('invalid_target', 'target must be finite')
        try:
            self.ready(guard)
            if self.nav is not None:
                progress('nav2_staging')
                self.navigate(x, y, heading, guard)
            progress('precision_parking')
            steady_since = None
            while True:
                guard()
                rclpy.spin_once(self, timeout_sec=.02)
                if time.monotonic() - self.pose_wall > .4:
                    self.stream()
                    steady_since = None
                    continue
                theta = yaw(self.pose)
                dx, dy = x - self.pose[0], y - self.pose[1]
                distance = math.hypot(dx, dy)
                heading_error = angle(heading - theta)
                if distance <= .014 and abs(heading_error) <= .035:
                    self.stream()
                    steady_since = steady_since or time.monotonic()
                    if time.monotonic() - steady_since > .3:
                        return {'parking_error_m': distance, 'parking_yaw_error_rad': heading_error}
                    continue
                steady_since = None
                forward = math.cos(theta) * dx + math.sin(theta) * dy
                lateral = -math.sin(theta) * dx + math.cos(theta) * dy
                if not self.mecanum:
                    heading_error = angle(math.atan2(dy, dx) - theta) if distance > .014 else heading_error
                    forward = 0. if distance <= .014 or abs(heading_error) > .45 else forward
                    lateral = 0.
                self.stream(np.clip(1.5 * forward, -.18, .18), np.clip(1.5 * lateral, -.18, .18),
                             np.clip(2. * heading_error, -.45, .45))
        finally:
            self.settle()

    def stopped(self):
        now = time.monotonic()
        poses = [pose for stamp, pose in self.recent if now - stamp < .2]
        if self.odom is None or len(poses) < 3 or now - self.pose_wall > .15:
            return False
        twist = self.odom.twist.twist
        return (abs(twist.linear.x) < .015 and abs(twist.linear.y) < .015 and abs(twist.angular.z) < .03
                and np.linalg.norm(poses[-1][:2] - poses[0][:2]) < .004
                and abs(angle(yaw(poses[-1]) - yaw(poses[0]))) < .01)


def probe():
    parser = argparse.ArgumentParser(description='Measure forward, reverse, lateral and yaw base motion')
    parser.add_argument('--report', type=Path)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Drive()

    def deadline(seconds):
        end = time.monotonic() + seconds

        def check():
            if time.monotonic() > end:
                raise RuntimeError('drive probe timed out')
        return check

    try:
        node.wait(lambda: node.pose is not None and node.odom is not None
                  and node.tf.can_transform('odom', 'chassis_link', rclpy.time.Time())
                  and any(pub.node_name == 'mecanum_traction'
                          for pub in node.get_publishers_info_by_topic('/world/workcell/wrench')), deadline(30))
        node.settle(.9)
        rows = []
        for name, command, axis, sign in [
            ('forward', (.12, 0., 0.), 0, 1), ('reverse', (-.12, 0., 0.), 0, -1),
            ('strafe_left', (0., .12, 0.), 1, 1), ('strafe_right', (0., -.12, 0.), 1, -1),
            ('rotate', (0., 0., .30), 2, 1),
        ]:
            start = node.pose.copy()
            odom_start = node.odom.pose.pose
            end = node.get_clock().now().nanoseconds + 1_250_000_000

            def pulse():
                node.stream(*command)
                return node.get_clock().now().nanoseconds >= end

            node.wait(pulse, deadline(15))
            node.settle()
            final = node.pose
            delta = Rotation.from_euler('z', -yaw(start)).apply(final[:3] - start[:3])
            result = [float(delta[0]), float(delta[1]), angle(yaw(final) - yaw(start))]
            p = node.odom.pose.pose
            oq = odom_start.orientation
            pq = p.orientation
            initial_heading = math.atan2(2 * (oq.w * oq.z + oq.x * oq.y), 1 - 2 * (oq.y**2 + oq.z**2))
            final_heading = math.atan2(2 * (pq.w * pq.z + pq.x * pq.y), 1 - 2 * (pq.y**2 + pq.z**2))
            odom_xy = Rotation.from_euler('z', -initial_heading).apply(
                [p.position.x - odom_start.position.x, p.position.y - odom_start.position.y, 0.])
            frames = node.odom.header.frame_id == 'odom' and node.odom.child_frame_id == 'chassis_link'
            odom = [*odom_xy[:2].tolist(), angle(final_heading - initial_heading)]
            tracking = abs(result[axis] - odom[axis])
            rows.append({'motion': name, 'actual_delta_xy_yaw': result, 'odom_delta_xy_yaw': odom,
                         'odom_axis_error': tracking,
                         'odom_tf': bool(frames and node.tf.can_transform('odom', 'chassis_link', rclpy.time.Time())),
                         'stopped': node.stopped(), 'passed': sign * result[axis] > (.12 if axis == 2 else .055)
                         and tracking < (.08 if axis == 2 else .04)})
        payload = json.dumps(rows, indent=2)
        if args.report:
            args.report.write_text(payload + '\n', encoding='utf-8')
        print(payload)
        return 0 if all(r['passed'] and r['odom_tf'] and r['stopped'] for r in rows) else 1
    finally:
        node.command()
        node.destroy_node()
        rclpy.try_shutdown()
