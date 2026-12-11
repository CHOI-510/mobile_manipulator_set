"""Publish a single ROS clock from Gazebo's world time or its stamped base pose."""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


class SimulatorClock(Node):
    def __init__(self):
        super().__init__('workcell_sim_clock')
        self.start = time.monotonic()
        self.native_wall = self.start
        self.last_stamp = -1
        self.fallback = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(Clock, '/clock', qos)
        self.create_subscription(Clock, '/testbed/gazebo_clock', self.on_native, qos)
        self.create_subscription(TFMessage, '/model/ridgeback/pose', self.on_pose, 10)

    def publish(self, stamp):
        value = stamp.sec * 1_000_000_000 + stamp.nanosec
        if value > self.last_stamp:
            self.publisher.publish(Clock(clock=stamp))
            self.last_stamp = value

    def on_native(self, message):
        self.native_wall = time.monotonic()
        if self.fallback:
            self.get_logger().info('Gazebo world clock recovered')
            self.fallback = False
        self.publish(message.clock)

    def on_pose(self, message):
        if time.monotonic() - self.native_wall < .2:
            return
        for transform in message.transforms:
            if transform.child_frame_id.split('::')[-1].lstrip('/') == 'ridgeback':
                if not self.fallback:
                    self.fallback = True
                    self.get_logger().warning('using Gazebo model pose stamps while the world clock is unavailable')
                self.publish(transform.header.stamp)
                return


def main():
    rclpy.init()
    node = SimulatorClock()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
