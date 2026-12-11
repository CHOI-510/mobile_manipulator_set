"""Park one robot, execute MoveIt trajectories, and record the accepted goals."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import Pose, TwistStamped
from moveit_msgs.msg import (
    AllowedCollisionEntry, CollisionObject, Constraints, JointConstraint,
    PlanningScene, PlanningSceneComponents,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionIK,
)
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_msgs.msg import TFMessage

from .model import ARM, CLOSE, GRIP, HOLD_S, MIN_RISE, PADS, PART_SIZE, SCHEMA, TABLE_CENTER, TABLE_SIZE

FRAME = 'chassis_link'


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def pose_msg(xyz, xyzw):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, xyzw)
    return pose


def save(path, value):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    tmp.replace(path)


class Recorder(Node):
    def __init__(self):
        super().__init__('ridgeback_record_pick')
        self.joints = {}
        self.poses = {}
        self.contacts = []
        self.contact_time = -1.
        self.samples = []
        self.phase = None
        self.origin = 0.
        self.base = None
        self.check_operation = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        for name in ('ridgeback', 'part'):
            self.create_subscription(TFMessage, f'/model/{name}/pose', self.on_pose, 20)
        self.create_subscription(Contacts, '/ridgeback/part_contacts', self.on_contacts, 20)
        self.drive = self.create_publisher(TwistStamped, '/drive_controller/cmd_vel', 10)
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.cart_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.controllers = {group: ActionClient(self, FollowJointTrajectory,
                            f'/{group}_controller/follow_joint_trajectory') for group in ('arm', 'gripper')}

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_pose(self, msg):
        for item in msg.transforms:
            name = item.child_frame_id.split('::')[-1].lstrip('/')
            if name in ('ridgeback', 'part'):
                p, q = item.transform.translation, item.transform.rotation
                self.poses[name] = (seconds(item.header.stamp), [p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def on_contacts(self, msg):
        self.contact_time = seconds(msg.header.stamp) or self.now()
        self.contacts = sorted({collision.name for contact in msg.contacts
                                for collision in (contact.collision1, contact.collision2)})

    def spin(self):
        rclpy.spin_once(self, timeout_sec=.02)
        if self.phase is None or 'part' not in self.poses:
            return
        pose_time, part = self.poses['part']
        if self.samples and self.samples[-1]['pose_time_s'] == pose_time:
            return
        self.samples.append({
            'phase': self.phase, 'time_s': self.now() - self.origin, 'pose_time_s': pose_time,
            'part_pose': part, 'base_pose': self.poses['ridgeback'][1],
            'positions_rad': [self.joints[name] for name in ARM + [GRIP]],
            'contacts': self.contacts if abs(self.now() - self.contact_time) < .05 else [],
        })

    def wait(self, condition, label, timeout=40):
        deadline = time.monotonic() + timeout
        while True:
            if self.check_operation is not None:
                self.check_operation()
            if condition():
                return
            if time.monotonic() >= deadline:
                raise RuntimeError(f'timed out waiting for {label}')
            self.spin()

    def pause(self, duration):
        end = self.now() + duration
        self.wait(lambda: self.now() >= end, 'simulation clock')

    def request(self, client, request):
        self.wait(client.service_is_ready, f'service {client.srv_name}', timeout=30)
        future = client.call_async(request)
        self.wait(future.done, client.srv_name)
        return future.result()

    def velocity(self, linear=0., angular=0., lateral=0.):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = linear
        msg.twist.linear.y = lateral
        msg.twist.angular.z = angular
        self.drive.publish(msg)

    def park(self):
        """Close the loop on Gazebo ground truth for this straight, obstacle-free lane."""
        initial = self.poses['ridgeback'][1]
        deadline = time.monotonic() + 90
        last = -1.
        try:
            while True:
                self.spin()
                if time.monotonic() >= deadline:
                    raise RuntimeError('parking timed out')
                stamp, pose = self.poses['ridgeback']
                if stamp == last:
                    continue
                last = stamp
                x, y = pose[:2]
                yaw = Rotation.from_quat(pose[3:]).as_euler('xyz')[2]
                if abs(x) <= .008 and abs(y) <= .025 and abs(yaw) <= .035:
                    break
                heading = max(-.22, min(.22, -1.5 * y))
                velocity = max(-.18, min(.18, -1.25 * x))
                self.velocity(velocity, max(-.45, min(.45, 2. * (heading - yaw))))
        finally:
            self.velocity()
        self.pause(.55)
        self.base = self.poses['ridgeback'][1]
        x, y = self.base[:2]
        yaw = Rotation.from_quat(self.base[3:]).as_euler('xyz')[2]
        if math.hypot(x, y) > .027 or abs(yaw) > .04 or self.base[0] - initial[0] < .45:
            raise RuntimeError(f'parking pose outside tolerance: {self.base}')
        return initial

    def to_base(self, xyz, orientation):
        inverse = Rotation.from_quat(self.base[3:]).inv()
        return pose_msg(inverse.apply(np.asarray(xyz) - self.base[:3]),
                        (inverse * orientation).as_quat())

    def scene(self, allow_grasp=False):
        component = PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        matrix = self.request(self.get_scene, GetPlanningScene.Request(components=component)).scene.allowed_collision_matrix
        if 'part' not in matrix.entry_names:
            matrix.entry_names.append('part')
            for row in matrix.entry_values:
                row.enabled.append(False)
            matrix.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names)))
        # The goal is a free-space width narrower than the part. Allow
        # penetration in the planning model only on the closing finger assemblies.
        fingers = [f'gripper_{side}_{link}' for side in ('left', 'right')
                   for link in ('inner_finger', 'inner_knuckle')]
        for name in PADS + fingers:
            a, b = matrix.entry_names.index('part'), matrix.entry_names.index(name)
            matrix.entry_values[a].enabled[b] = matrix.entry_values[b].enabled[a] = allow_grasp
        scene = PlanningScene(is_diff=True, allowed_collision_matrix=matrix)
        for name, size, xyz, orientation in [
            ('bench', TABLE_SIZE, TABLE_CENTER, Rotation.identity()),
            ('part', PART_SIZE, self.part[:3], Rotation.from_quat(self.part[3:])),
        ]:
            item = CollisionObject(id=name, operation=CollisionObject.ADD)
            item.header.frame_id = FRAME
            item.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
            item.primitive_poses = [self.to_base(xyz, orientation)]
            scene.world.collision_objects.append(item)
        if not self.request(self.apply_scene, ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError('MoveIt rejected the planning scene')

    def start_state(self, state):
        state.is_diff = True
        state.joint_state.name = ARM + [GRIP]
        state.joint_state.position = [self.joints[name] for name in state.joint_state.name]

    def target(self, height):
        xyz = self.part[:3].copy()
        xyz[2] += height
        yaw = Rotation.from_quat(self.part[3:]).as_euler('xyz')[2]
        return self.to_base(xyz, Rotation.from_euler('xyz', [math.pi, 0., math.pi + yaw]))

    def ik(self, target):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = 'arm'
        ik.ik_link_name = 'gripper_center'
        ik.pose_stamped.header.frame_id = FRAME
        ik.pose_stamped.pose = target
        ik.timeout = Duration(seconds=.8).to_msg()
        ik.avoid_collisions = True
        self.start_state(ik.robot_state)
        answer = self.request(self.ik_client, request)
        if answer.error_code.val != 1:
            raise RuntimeError(f'MoveIt IK failed with {answer.error_code.val}')
        return dict(zip(answer.solution.joint_state.name, answer.solution.joint_state.position))

    def plan(self, group, goals):
        request = GetMotionPlan.Request()
        spec = request.motion_plan_request
        spec.group_name, spec.pipeline_id = group, 'ompl'
        spec.allowed_planning_time, spec.num_planning_attempts = 5., 2
        spec.max_velocity_scaling_factor = spec.max_acceleration_scaling_factor = .35
        spec.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=value, tolerance_above=.0001,
                            tolerance_below=.0001, weight=1.) for name, value in goals.items()
        ])]
        # A sampled path may pass planning and then fail validation after time
        # parameterization. Replan from the current state before moving.
        for _ in range(3):
            self.start_state(spec.start_state)
            response = self.request(self.plan_client, request).motion_plan_response
            if response.error_code.val == 1:
                return response.trajectory.joint_trajectory
        raise RuntimeError(f'MoveIt {group} plan failed with {response.error_code.val}')

    def cartesian(self, target):
        request = GetCartesianPath.Request()
        request.header.frame_id = FRAME
        self.start_state(request.start_state)
        request.group_name, request.link_name = 'arm', 'gripper_center'
        request.waypoints, request.max_step = [target], .008
        request.avoid_collisions = True
        request.revolute_jump_threshold = .28
        request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = 1.
        response = self.request(self.cart_client, request)
        if response.error_code.val != 1 or response.fraction < .999:
            raise RuntimeError(f'MoveIt Cartesian path incomplete ({response.fraction:.2%}, '
                               f'code {response.error_code.val})')
        trajectory = response.solution.joint_trajectory
        # Slow the time-parameterized Cartesian trajectory while preserving its geometry.
        for point in trajectory.points:
            point.time_from_start = Duration(seconds=2. * seconds(point.time_from_start)).to_msg()
            point.velocities = [value / 2. for value in point.velocities]
            point.accelerations = [value / 4. for value in point.accelerations]
        return trajectory

    def execute(self, group, trajectory, accepted=None, close=False):
        if len(trajectory.points) < 2 or seconds(trajectory.points[-1].time_from_start) <= 0.:
            raise RuntimeError(f'{group} trajectory has no timed motion')
        client = self.controllers[group]
        self.wait(client.server_is_ready, f'{group} controller', timeout=20)
        trajectory.header.stamp = (self.get_clock().now() + Duration(seconds=.2)).to_msg()
        goal = FollowJointTrajectory.Goal(trajectory=trajectory)
        if close:
            # Object contact can mechanically block the free-space closing target.
            goal.goal_tolerance = [JointTolerance(name=GRIP, position=-1.)]
        future = client.send_goal_async(goal)
        try:
            self.wait(future.done, f'{group} goal acceptance')
        except RuntimeError:
            guard, self.check_operation = self.check_operation, None
            try:
                self.wait(future.done, f'{group} late goal acceptance', timeout=3)
                handle = future.result()
                if handle.accepted:
                    cancellation = handle.cancel_goal_async()
                    self.wait(cancellation.done, f'{group} late goal cancellation', timeout=3)
            except RuntimeError:
                def cancel_late(result):
                    late = result.result()
                    if late.accepted:
                        late.cancel_goal_async()
                future.add_done_callback(cancel_late)
            finally:
                self.check_operation = guard
            raise
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError(f'{group} controller rejected trajectory')
        if accepted:
            accepted(trajectory)
        future = handle.get_result_async()
        try:
            self.wait(future.done, f'{group} action result', timeout=90)
        except RuntimeError:
            cancel = handle.cancel_goal_async()
            guard, self.check_operation = self.check_operation, None
            try:
                self.wait(cancel.done, f'{group} goal cancellation', timeout=5)
            finally:
                self.check_operation = guard
            raise
        outcome = future.result()
        if outcome.status != GoalStatus.STATUS_SUCCEEDED or outcome.result.error_code != 0:
            raise RuntimeError(f'{group} control failed ({outcome.status}): {outcome.result.error_string}')


def run(node, output):
    command_path = output / 'trajectory.json'
    command = {'schema': SCHEMA, 'complete': False, 'phases': []}
    report = {'simulator': 'Gazebo', 'stage': 'startup', 'trajectory_complete': False,
              'grasp_success': False, 'samples': node.samples}
    try:
        if not node.get_parameter('use_sim_time').value:
            raise RuntimeError('set use_sim_time:=true')
        node.wait(lambda: node.now() > 0 and node.poses.keys() >= {'ridgeback', 'part'}
                  and node.joints.keys() >= set(ARM + [GRIP]), 'Gazebo clock, poses and joint states')
        report['stage'] = 'parking'
        initial_base = node.park()
        node.part = node.poses['part'][1]
        report.update(initial_base_pose=initial_base, parked_base_pose=node.base)
        report['stage'] = 'pregrasp'
        node.scene()
        ik = node.ik(node.target(.155))
        node.execute('arm', node.plan('arm', {name: ik[name] for name in ARM}))
        node.pause(.2)
        node.origin = node.now()
        command.update(base_pose_xyzw=node.base, part_pose_xyzw=node.part,
                       initial_positions_rad={name: node.joints[name] for name in ARM + [GRIP]})
        for name, group in [('approach', 'arm'), ('close', 'gripper'), ('lift', 'arm')]:
            report['stage'] = name
            node.phase = name
            if name == 'close':
                node.scene(allow_grasp=True)
                trajectory = node.plan(group, {GRIP: CLOSE})
            else:
                trajectory = node.cartesian(node.target(.003 if name == 'approach' else .145))

            def accepted(trajectory):
                command['phases'].append({
                    'name': name, 'joint_names': list(trajectory.joint_names),
                    'start_s': seconds(trajectory.header.stamp) - node.origin,
                    'points': [{
                        'time_s': seconds(point.time_from_start), 'positions_rad': list(point.positions),
                        'velocities_rad_s': list(point.velocities),
                        'accelerations_rad_s2': list(point.accelerations),
                    } for point in trajectory.points],
                })
                save(command_path, command)

            node.execute(group, trajectory, accepted, close=name == 'close')
            node.pause(.4 if name == 'close' else .18)
        report['trajectory_complete'] = command['complete'] = True
        command['hold_start_s'] = node.now() - node.origin
        command['hold_duration_s'] = HOLD_S
        save(command_path, command)
        node.phase = report['stage'] = 'hold'
        node.pause(HOLD_S)
        rows = [row for row in node.samples if row['phase'] == 'hold']
        rise = min((row['part_pose'][2] - node.part[2] for row in rows), default=0.)
        duration = rows[-1]['pose_time_s'] - rows[0]['pose_time_s'] if rows else 0.
        gap = max((b['pose_time_s'] - a['pose_time_s'] for a, b in zip(rows, rows[1:])), default=1.)
        contact = all(all(any(pad in collision for collision in row['contacts']) for pad in PADS)
                      for row in rows) and bool(rows)
        drift = max((math.dist(row['base_pose'][:2], node.base[:2]) for row in node.samples), default=0.)
        report.update(stage='complete', hold_min_rise_m=rise, hold_span_s=duration,
                      max_pose_gap_s=gap, bilateral_during_hold=contact, base_drift_m=drift,
                      grasp_success=rise >= MIN_RISE and duration >= 1. and gap < .055 and contact and drift <= .025)
    except (RuntimeError, ValueError, KeyError) as error:
        report['error'] = str(error)
    finally:
        if command_path.exists():
            report['trajectory_sha256'] = hashlib.sha256(command_path.read_bytes()).hexdigest()
        save(output / 'gazebo.json', report)
        print(json.dumps({key: value for key, value in report.items() if key != 'samples'}))
    return 0 if report['grasp_success'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args, ros_args = parser.parse_known_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=ros_args)
    node = Recorder()
    try:
        return run(node, args.output)
    finally:
        node.destroy_node()
        rclpy.shutdown()
