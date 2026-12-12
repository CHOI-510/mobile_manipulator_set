"""Pick and place a loose Gazebo part with the shared MoveIt planner."""
import math

import numpy as np
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformException, TransformListener

from .model import ARM, ARM_FORWARD, CLOSE, GRIP, MIN_RISE, PADS, PART_CENTER, PART_SIZE
from .recorder import FRAME, Recorder, pose_msg

TCP = 'gripper_center'

# World-frame part center on the existing workbench. Gazebo provides the
# support surface. The gripper releases the physical part under gravity.
PRESETS = {'tray': (.92 + ARM_FORWARD, .135, PART_CENTER[2])}
TOUCH_LINKS = [*PADS, *(f'gripper_{side}_{link}' for side in ('left', 'right')
                      for link in ('inner_finger', 'inner_knuckle'))]


class MotionFailure(RuntimeError):
    def __init__(self, code, detail):
        super().__init__(detail)
        self.code = code
        self.metrics = {}


def vector(pose):
    p, q = pose.position, pose.orientation
    values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    if not np.isfinite(values).all() or not math.isclose(np.linalg.norm(values[3:]), 1., abs_tol=.02):
        raise MotionFailure('invalid_pose', 'expected a finite pose with a unit quaternion')
    return values


def transform_pose(values, transform):
    translation, q = transform.transform.translation, transform.transform.rotation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    return np.r_[rotation.apply(values[:3]) + [translation.x, translation.y, translation.z],
                 (rotation * Rotation.from_quat(values[3:])).as_quat()]


class PickPlace(Recorder):
    def __init__(self, robot_id):
        super().__init__()
        self.robot_id = robot_id
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.carrying = False
        self.attached_pose = None
        self.part_contacts = set()
        self.part_dropped = False
        self.grasp = {}
        self.monitor_lift = False
        self.initial_part_z = 0.
        self.max_rise = 0.

    def on_contacts(self, msg):
        super().on_contacts(msg)
        for contact in msg.contacts:
            pair = tuple(sorted((contact.collision1.name, contact.collision2.name)))
            if any(any(expected in name for expected in ('bench', *TOUCH_LINKS)) for name in pair):
                continue
            self.part_contacts.add(pair)

    def on_pose(self, msg):
        super().on_pose(msg)
        if self.monitor_lift and self.poses.get('part'):
            rise = self.poses['part'][1][2] - self.initial_part_z
            self.max_rise = max(self.max_rise, rise)
            self.part_dropped |= self.max_rise >= MIN_RISE and rise < .02

    def metrics(self):
        return {'unexpected_part_contact_pairs': len(self.part_contacts),
                'unexpected_part_contacts': sorted(self.part_contacts), 'part_dropped': self.part_dropped,
                'max_rise_m': self.max_rise, **self.grasp}

    def ready(self):
        ready = lambda: self.now() > 0 and self.poses.keys() >= {'ridgeback', 'part'} \
            and self.joints.keys() >= set(ARM + [GRIP])
        try:
            self.wait(ready, 'robot and part states', timeout=30)
        except RuntimeError as error:
            missing = sorted({'ridgeback', 'part'} - self.poses.keys())
            missing_joints = sorted(set(ARM + [GRIP]) - self.joints.keys())
            raise MotionFailure('sim_unavailable',
                                f'{error}; missing poses={missing}, joints={missing_joints}, '
                                f'simulation_time_ready={self.now() > 0}') from error
        self.base = self.poses['ridgeback'][1]

    def lookup(self, target, source, stamp):
        try:
            self.wait(lambda: self.tf.can_transform(target, source, stamp), f'TF {source} → {target}', timeout=2)
            return self.tf.lookup_transform(target, source, stamp)
        except TransformException as error:
            raise MotionFailure('invalid_frame', str(error)) from error
        except RuntimeError as error:
            if isinstance(error, MotionFailure):
                raise
            raise MotionFailure('invalid_frame', str(error)) from error

    def target_world(self, stamped):
        values = vector(stamped.pose)
        frame = stamped.header.frame_id
        if frame in ('map', 'world'):
            return values
        if frame == f'{self.robot_id}/base_link':
            frame = 'base_link'
        if not frame:
            raise MotionFailure('invalid_frame', 'a pose frame is required')
        if frame != FRAME:
            values = transform_pose(values, self.lookup(FRAME, frame, Time.from_msg(stamped.header.stamp)))
        rotation = Rotation.from_quat(self.base[3:])
        return np.r_[rotation.apply(values[:3]) + self.base[:3],
                     (rotation * Rotation.from_quat(values[3:])).as_quat()]

    def attached(self, attach):
        item = CollisionObject(id='part', operation=CollisionObject.ADD if attach else CollisionObject.REMOVE)
        item.header.frame_id = TCP
        if attach:
            part = self.poses['part'][1]
            base_pose = self.to_base(part[:3], Rotation.from_quat(part[3:]))
            relative = transform_pose(vector(base_pose), self.lookup(TCP, FRAME, Time()))
            item.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(PART_SIZE))]
            item.primitive_poses = [pose_msg(relative[:3], relative[3:])]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [
            AttachedCollisionObject(link_name=TCP, object=item, touch_links=[TCP, *TOUCH_LINKS])]
        if not self.request(self.apply_scene, ApplyPlanningScene.Request(scene=scene)).success:
            raise MotionFailure('scene_failed', 'MoveIt rejected the attached object update')
        self.attached_pose = relative if attach else None

    def survey(self):
        if self.carrying:
            raise MotionFailure('busy_carrying', 'the camera survey requires an empty gripper')
        self.ready()
        self.part = [*PART_CENTER, 0., 0., 0., 1.]
        self.scene()
        view = self.to_base((.84 + ARM_FORWARD, 0., PART_CENTER[2] + .28),
                            Rotation.from_euler('xyz', [math.pi, 0., math.pi]))
        ik = self.ik(view)
        self.execute('arm', self.plan('arm', {key: ik[key] for key in ARM}))
        self.pause(.25)

    def pick(self, goal, progress):
        if self.carrying:
            raise MotionFailure('busy_carrying', 'place the held part before accepting another pick')
        self.ready()
        self.part_contacts.clear()
        self.part_dropped = False
        self.grasp = {}
        self.max_rise = 0.
        self.monitor_lift = False
        self.part = self.target_world(goal).tolist()
        self.initial_part_z = self.poses['part'][1][2]
        progress('pregrasp')
        self.scene()
        ik = self.ik(self.target(.155))
        self.execute('arm', self.plan('arm', {key: ik[key] for key in ARM}))
        self.pause(.2)
        progress('approach')
        self.execute('arm', self.cartesian(self.target(.003)))
        progress('close')
        self.scene(allow_grasp=True)
        self.execute('gripper', self.plan('gripper', {GRIP: CLOSE}), close=True)
        self.pause(.4)
        progress('lift')
        self.monitor_lift = True
        self.execute('arm', self.cartesian(self.target(.145)))
        self.samples.clear()
        self.origin = self.now()
        self.phase = 'grasp_check'
        try:
            self.pause(.36)
        finally:
            self.phase = None
        rise = min((sample['part_pose'][2] - self.initial_part_z for sample in self.samples), default=0.)
        bilateral = sum(all(any(pad in collision for collision in sample['contacts']) for pad in PADS)
                        for sample in self.samples)
        self.grasp = {'grasp_min_rise_m': rise, 'grasp_samples': len(self.samples),
                      'bilateral_grasp_samples': bilateral}
        if rise < MIN_RISE or bilateral < max(3, len(self.samples) // 2):
            raise MotionFailure('grasp_failed', 'the part did not rise with both pads in contact')
        self.carrying = True
        self.attached(True)

    def place(self, preset, progress):
        if preset not in PRESETS:
            raise MotionFailure('invalid_preset', f'unknown place preset: {preset}')
        if not self.carrying or self.attached_pose is None:
            raise MotionFailure('not_carrying', 'pick a part before placing it')
        self.ready()
        destination = np.array(PRESETS[preset])
        yaw = Rotation.from_quat(self.part[3:]).as_euler('xyz')[2]
        orientation = Rotation.from_euler('xyz', [math.pi, 0., math.pi + yaw])
        tcp = destination - orientation.apply(self.attached_pose[:3])
        progress('transfer')
        self.execute('arm', self.cartesian(self.to_base(tcp + [0., 0., .14], orientation)))
        progress('lower')
        self.monitor_lift = False
        self.execute('arm', self.cartesian(self.to_base(tcp + [0., 0., .02], orientation)))
        progress('release')
        self.execute('gripper', self.plan('gripper', {GRIP: 0.}))
        self.carrying = False
        self.attached(False)
        self.pause(.4)
        measured = np.array(self.poses['part'][1][:3])
        self.part_dropped |= bool(measured[2] < destination[2] - .025)
        if np.linalg.norm(measured[:2] - destination[:2]) > .045 or abs(measured[2] - destination[2]) > .025:
            raise MotionFailure('place_failed', f'part landed outside the preset: {measured.tolist()}')
        self.part = self.poses['part'][1]
        self.scene(allow_grasp=True)
        progress('retreat')
        self.execute('arm', self.cartesian(self.to_base(tcp + [0., 0., .13], orientation)))
        self.scene()
        return float(np.linalg.norm(measured - destination))


def stamped_pose(frame, values):
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.pose = pose_msg(values[:3], values[3:])
    return msg
