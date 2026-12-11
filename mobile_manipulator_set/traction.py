"""Planar roller-equivalent traction for the cylindrical Gazebo wheel proxies."""
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage


def model_pose(message, model):
    for transform in message.transforms:
        if transform.child_frame_id.split('::')[-1].lstrip('/') == model:
            p, q = transform.transform.translation, transform.transform.rotation
            stamp = transform.header.stamp
            return stamp.sec + stamp.nanosec * 1e-9, np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    return None


class Traction(Node):
    def __init__(self):
        super().__init__('mecanum_traction')
        self.previous = None
        self.wheel_twist = np.zeros(3)
        self.velocity = np.zeros(3)
        self.odom_stamp = -1.
        self.wrench = self.create_publisher(EntityWrench, '/world/workcell/wrench', 10)
        self.create_subscription(Odometry, '/drive_controller/odometry', self.odom, 10)
        self.create_subscription(TFMessage, '/model/ridgeback/pose', self.pose, 20)

    def odom(self, msg):
        twist = msg.twist.twist
        self.wheel_twist[:] = twist.linear.x, twist.linear.y, twist.angular.z
        self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def pose(self, msg):
        update = model_pose(msg, 'ridgeback')
        if update is None:
            return
        stamp, pose = update
        yaw = Rotation.from_quat(pose[3:]).as_euler('xyz')[2]
        position = np.array([pose[0], pose[1], yaw])
        previous, self.previous = self.previous, (stamp, position)
        if previous is None or not 0. < stamp - previous[0] <= .1:
            return
        delta = position - previous[1]
        delta[2] = np.arctan2(np.sin(delta[2]), np.cos(delta[2]))
        self.velocity = .35 * delta / (stamp - previous[0]) + .65 * self.velocity
        rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        target = self.wheel_twist if abs(stamp - self.odom_stamp) < .25 else np.zeros(3)
        force = np.clip(6500. * (rotation @ target[:2] - self.velocity[:2]), -2200., 2200.)
        torque = np.clip(2600. * (target[2] - self.velocity[2]), -850., 850.)
        wrench = EntityWrench(entity=Entity(name='chassis_link', type=Entity.LINK))
        wrench.wrench.force.x, wrench.wrench.force.y = map(float, force)
        wrench.wrench.torque.z = float(torque)
        self.wrench.publish(wrench)


def main():
    rclpy.init()
    node = Traction()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
