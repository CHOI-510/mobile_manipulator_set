"""Expose the team's MoveTo, PickPlace and Detect contracts for one workcell."""
from collections import deque
import json
import math
from threading import Lock
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
import numpy as np
from repair_common import names
from repair_interfaces.action import MoveTo, PickPlace as PickPlaceAction
from repair_interfaces.srv import Detect
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from .drive import Drive, angle, yaw
from .model import PADS, PART_CENTER
from .pick_place import MotionFailure, PickPlace, stamped_pose, transform_pose
from .traction import model_pose


class Vision(Node):
    def __init__(self, backend, robot_id, scenario):
        super().__init__('testbed_detection')
        self.backend, self.robot_id, self.scenario = backend, robot_id, scenario
        self.part = self.base = None
        self.frames = {name: deque(maxlen=8) for name in ('image', 'depth_image')}
        self.camera_info = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(TFMessage, '/model/ridgeback/pose', self.on_base, 10)
        if backend == 'rgbd':
            for stream, kind in [('image', Image), ('depth_image', Image), ('camera_info', CameraInfo)]:
                self.create_subscription(kind, f'/ridgeback/d455/{stream}',
                                         lambda msg, key=stream: self.update(key, msg), qos_profile_sensor_data)
        else:
            self.create_subscription(TFMessage, '/model/part/pose', self.on_part, 10)
        self.create_service(Detect, names.DETECT, self.detect)

    def update(self, key, msg):
        if key == 'camera_info':
            self.camera_info = msg
        else:
            self.frames[key].append(msg)

    def on_part(self, msg):
        self.part = model_pose(msg, 'part') or self.part

    def on_base(self, msg):
        self.base = model_pose(msg, 'ridgeback') or self.base

    def estimate(self):
        info = self.camera_info
        if info is None:
            raise ValueError('camera calibration message is unavailable')
        now = self.get_clock().now()
        fresh_depth = 0
        synchronized_rgb = 0
        transform_ready = 0
        for candidate in reversed(self.frames['depth_image']):
            stamp = Time.from_msg(candidate.header.stamp)
            if not 0 <= (now - stamp).nanoseconds <= 1_000_000_000:
                continue
            fresh_depth += 1
            rgb = next((image for image in reversed(self.frames['image'])
                        if abs((Time.from_msg(image.header.stamp) - stamp).nanoseconds) <= 80_000_000), None)
            if rgb is None:
                continue
            synchronized_rgb += 1
            if self.tf.can_transform('base_link', info.header.frame_id, stamp):
                transform_ready += 1
                depth = candidate
                tf = self.tf.lookup_transform('base_link', info.header.frame_id, stamp)
                break
        else:
            raise ValueError('no fresh RGB-D pair with optical TF '
                             f'(fresh_depth={fresh_depth}, synchronized_rgb={synchronized_rgb}, '
                             f'tf_ready={transform_ready}, camera_frame={info.header.frame_id!r})')
        if (rgb.width, rgb.height) != (depth.width, depth.height) or rgb.encoding not in ('rgb8', 'bgr8'):
            raise ValueError('expected aligned rgb8 and depth images')
        pixels = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.step)[:, :rgb.width * 3]
        pixels = pixels.reshape(rgb.height, rgb.width, 3).astype(np.int16)
        red, green, blue = pixels[:, :, 0], pixels[:, :, 1], pixels[:, :, 2]
        if rgb.encoding == 'bgr8':
            red, blue = blue, red
        rows, cols = np.nonzero((red > 115) & (red > 1.35 * green) & (green > 1.15 * blue))
        if depth.encoding not in ('32FC1', '16UC1'):
            raise ValueError('expected 32FC1 or 16UC1 depth')
        endian = '>' if depth.is_bigendian else '<'
        dtype = np.dtype(endian + ('f4' if depth.encoding == '32FC1' else 'u2'))
        values = np.frombuffer(depth.data, dtype).reshape(depth.height, depth.step // dtype.itemsize)
        ranges = values[rows, cols] * (1. if depth.encoding == '32FC1' else .001)
        valid = np.isfinite(ranges) & (ranges > .35) & (ranges < 6.)
        if np.count_nonzero(valid) < 12 or min(info.k[0], info.k[4]) <= 0:
            raise ValueError('orange part not visible with enough valid depth')
        x = (cols[valid] - info.k[2]) * ranges[valid] / info.k[0]
        y = (rows[valid] - info.k[5]) * ranges[valid] / info.k[4]
        point = np.r_[np.median(np.c_[x, y, ranges[valid]], axis=0), [0., 0., 0., 1.]]
        values = transform_pose(point, tf)
        # A single view measures the visible surface. Use this workcell's
        # calibrated support plane and square part assumption for center and yaw.
        if self.base is None:
            raise ValueError('workbench relative height is unavailable')
        values[2] = PART_CENTER[2] - self.base[1][2]
        values[3:] = [0., 0., 0., 1.]
        return stamped_pose(names.base_frame(self.robot_id), values)

    def detect(self, request, response):
        if request.robot_id != self.robot_id or request.item != names.PART_A:
            return response
        if self.scenario == 'detect_failure':
            return response
        try:
            if self.backend == 'rgbd':
                response.pose = self.estimate()
            elif self.part is not None:
                response.pose = stamped_pose('map', self.part[1])
            else:
                return response
            if self.scenario == 'grasp_failure':
                response.pose.pose.position.y += .12
            response.success = True
        except (KeyError, ValueError, TransformException) as error:
            self.get_logger().warning(f'{self.backend} Detect failed: {error}')
        return response


class Adapter(Node):
    def __init__(self):
        super().__init__('testbed_adapter')
        self.robot = self.declare_parameter('robot_id', 'robot1').value
        backend = self.declare_parameter('vision_backend', 'ground_truth').value
        mode = self.declare_parameter('mode', 'integrated').value
        self.scenario = self.declare_parameter('scenario', 'normal').value
        self.drive_timeout = self.declare_parameter('drive_timeout_s', 75.).value
        self.arm_timeout = self.declare_parameter('arm_timeout_s', 210.).value
        if backend not in ('ground_truth', 'rgbd') or mode not in ('integrated', 'drive', 'arm'):
            raise ValueError('unsupported adapter mode or vision backend')
        self.backend = backend
        self.exclusive = Lock()
        self.bench_contacts = set()
        self.drive = Drive(mecanum=self.declare_parameter('mecanum', True).value,
                           nav2=self.declare_parameter('nav2', False).value) if mode != 'arm' else None
        self.arm = PickPlace(self.robot) if mode != 'drive' else None
        self.vision = Vision(backend, self.robot, self.scenario) if self.arm else None
        self.children = [node for node in (self.drive, self.arm, self.vision) if node is not None]
        for child in self.children:
            child.set_parameters([Parameter('use_sim_time', value=True)])
        group = ReentrantCallbackGroup()
        self.status = self.create_publisher(String, names.ns(self.robot, 'testbed_status'),
                                            QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.position = self.create_publisher(PoseWithCovarianceStamped, names.ns(self.robot, names.ROBOT_POSE), 10)
        self.create_subscription(TFMessage, '/model/ridgeback/pose', self.publish_pose, 10,
                                 callback_group=group)
        self.create_subscription(Contacts, '/ridgeback/bench_contacts', self.on_bench, 10)
        self.actions = []
        if self.drive:
            self.actions.append(ActionServer(self, MoveTo, names.ns(self.robot, names.MOVE_TO), self.move,
                                             callback_group=group, cancel_callback=self.accept_cancel))
        if self.arm:
            self.actions.append(ActionServer(self, PickPlaceAction, names.ns(self.robot, names.PICK_PLACE),
                                             self.manipulate, callback_group=group,
                                             cancel_callback=self.accept_cancel))
            if backend == 'rgbd':
                self.create_service(Trigger, names.ns(self.robot, 'testbed_survey'), self.survey,
                                    callback_group=group)

    @staticmethod
    def accept_cancel(_):
        return CancelResponse.ACCEPT

    def publish_pose(self, msg):
        found = model_pose(msg, 'ridgeback')
        if found is None:
            return
        stamp, position = found
        stamped = stamped_pose('map', position)
        state = PoseWithCovarianceStamped(header=stamped.header)
        state.header.stamp = Time(seconds=stamp).to_msg()
        state.pose.pose = stamped.pose
        self.position.publish(state)

    def on_bench(self, msg):
        for contact in msg.contacts:
            pair = tuple(sorted((contact.collision1.name, contact.collision2.name)))
            if any('ridgeback::' in name for name in pair):
                self.bench_contacts.add(pair)

    def survey(self, _request, response):
        if not self.exclusive.acquire(blocking=False):
            response.message = 'busy'
            return response
        deadline = time.monotonic() + self.arm_timeout

        def guard():
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise MotionFailure('timeout', 'camera survey exceeded its deadline')

        self.arm.check_operation = guard
        try:
            self.arm.survey()
            response.success = True
        except (RuntimeError, ValueError, KeyError) as error:
            response.message = str(error)
        finally:
            self.arm.check_operation = None
            self.exclusive.release()
        return response

    def run(self, handle, result, operation, timeout, work):
        start = time.monotonic()
        goal_id = bytes(handle.goal_id.uuid).hex()

        def emit(stage, code='running', **metrics):
            if stage == 'finished':
                metrics['robot_bench_contact_pairs'] = len(self.bench_contacts)
            self.status.publish(String(data=json.dumps({
                'goal_id': goal_id, 'operation': operation, 'stage': stage, 'code': code,
                'vision_backend': self.backend, 'wall_duration_s': time.monotonic() - start, **metrics})))

        if not self.exclusive.acquire(blocking=False):
            emit('finished', 'busy')
            handle.abort()
            return result

        def guard():
            if handle.is_cancel_requested:
                raise MotionFailure('canceled', 'cancel requested')
            if not rclpy.ok() or time.monotonic() - start >= timeout:
                raise MotionFailure('timeout', f'{operation} exceeded its deadline')

        try:
            emit('starting')
            metrics = work(guard, emit)
            guard()
            result.success = True
            emit('finished', 'success', **metrics)
            handle.succeed()
        except (RuntimeError, ValueError, KeyError) as error:
            code = getattr(error, 'code', 'execution_failed')
            metrics = {'detail': str(error), **getattr(error, 'metrics', {})}
            if operation == 'move':
                metrics['drive_stopped'] = self.drive.stopped()
            if operation in ('pick', 'place') and self.arm:
                metrics.update(self.arm.metrics())
            emit('finished', code, **metrics)
            if code == 'canceled':
                handle.canceled()
            else:
                handle.abort()
        finally:
            self.exclusive.release()
        return result

    def move(self, handle):
        goal = handle.request

        def work(guard, progress):
            if self.arm and self.arm.carrying:
                raise MotionFailure('busy_carrying', 'place the held part before moving the workcell base')
            if self.scenario in ('parking_timeout', 'cancel'):
                self.drive.ready(guard)
                progress('precision_parking')
                start = self.drive.pose[:2].copy()

                def drive_until_interrupted():
                    self.drive.stream(.12)
                    return False

                # Exercise a real moving stop before the faulted parking loop exits.
                try:
                    self.drive.wait(drive_until_interrupted, guard)
                except MotionFailure as error:
                    self.drive.settle()
                    error.metrics['pre_stop_displacement_m'] = float(
                        np.linalg.norm(self.drive.pose[:2] - start))
                    raise
            try:
                metrics = self.drive.park(goal.x, goal.y, goal.yaw, guard, progress)
            except MotionFailure as error:
                if self.drive.pose is not None and all(math.isfinite(v) for v in (goal.x, goal.y, goal.yaw)):
                    x, y = self.drive.pose[:2]
                    error.metrics.update(parking_error_m=math.hypot(goal.x - x, goal.y - y),
                                         parking_yaw_error_rad=angle(goal.yaw - yaw(self.drive.pose)))
                raise
            return {**metrics, 'drive_stopped': self.drive.stopped()}

        return self.run(handle, MoveTo.Result(), 'move', self.drive_timeout, work)

    def manipulate(self, handle):
        goal = handle.request
        operation = {PickPlaceAction.Goal.PICK: 'pick', PickPlaceAction.Goal.PLACE: 'place'}.get(goal.mode, 'arm')

        def work(guard, progress):
            if operation == 'arm' or goal.item != names.PART_A:
                raise MotionFailure('invalid_request', 'unknown mode or workcell part')
            self.arm.check_operation = guard
            try:
                if operation == 'pick':
                    self.arm.pick(goal.pose, progress)
                    return self.arm.metrics()
                error = self.arm.place(goal.preset, progress)
                return {**self.arm.metrics(), 'placement_error_m': error}
            finally:
                self.arm.check_operation = None

        return self.run(handle, PickPlaceAction.Result(), operation, self.arm_timeout, work)


def main():
    rclpy.init()
    node = Adapter()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    if node.vision:
        executor.add_node(node.vision)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        for child in node.children:
            child.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
