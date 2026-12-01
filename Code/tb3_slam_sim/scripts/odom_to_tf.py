#!/usr/bin/env python3
"""Broadcast an Odometry topic as a TF transform (header.frame_id -> child_frame_id).

Used for live viewing in RViz2 and for configurations that use raw wheel odometry.
Gazebo itself never publishes this transform, so recordings stay free of it.

Parameters:
  odom_topic   (default /odom)
  parent_frame (default: the message's header.frame_id, e.g. "odom")
  child_frame  (default: the message's child_frame_id, e.g. "base_footprint")
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomToTf(Node):
    def __init__(self):
        super().__init__('odom_to_tf')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('parent_frame', '')
        self.declare_parameter('child_frame', '')
        self.parent = self.get_parameter('parent_frame').value
        self.child = self.get_parameter('child_frame').value
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 50)

    def on_odom(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.parent or msg.header.frame_id
        t.child_frame_id = self.child or msg.child_frame_id
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = OdomToTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
