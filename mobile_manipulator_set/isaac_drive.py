"""Convert the team's Isaac Twist topic to four wheel velocity commands."""
import math
import time

from geometry_msgs.msg import Twist
from repair_common import names
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .model import MECANUM_LEVER, WHEELS, WHEEL_RADIUS


class IsaacDrive(Node):
    def __init__(self):
        super().__init__('testbed_isaac_drive')
        robot = self.declare_parameter('robot_id', 'robot1').value
        self.pub = self.create_publisher(JointState, names.ns(robot, names.ISAAC_JOINT_COMMAND), 10)
        self.create_subscription(Twist, names.ns(robot, names.ISAAC_CMD_VEL), self.command, 10)
        self.last = None
        self.active = False
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def command(self, twist):
        coordinates = (twist.linear.x, twist.linear.y, twist.angular.z)
        if all(math.isfinite(value) for value in coordinates):
            self.last = time.monotonic(), coordinates
        else:
            self.last = None

    def send(self, x, y, yaw):
        wz = yaw * MECANUM_LEVER
        speeds = [(x - y - wz) / WHEEL_RADIUS, (x + y - wz) / WHEEL_RADIUS,
                  (x + y + wz) / WHEEL_RADIUS, (x - y + wz) / WHEEL_RADIUS]
        scale = max(1., max(map(abs, speeds)) / 6.)
        msg = JointState(name=WHEELS, velocity=[value / scale for value in speeds])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

    def tick(self):
        if self.last and time.monotonic() - self.last[0] <= .3:
            self.send(*self.last[1])
            self.active = True
        elif self.active:
            self.send(0., 0., 0.)
            self.active = False


def main():
    rclpy.init()
    node = IsaacDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok() and node.active:
            node.send(0., 0., 0.)
        node.destroy_node()
        rclpy.try_shutdown()
