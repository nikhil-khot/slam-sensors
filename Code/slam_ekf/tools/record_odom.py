#!/usr/bin/env python3
"""Write an Odometry topic to a TUM file ("t x y z qx qy qz qw", t = header stamp). Started by compare.launch.py.

  python3 record_odom.py --ros-args -p topic:=/odometry/ekf -p out:=traj.tum -p use_sim_time:=true
"""
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class Recorder(Node):
    def __init__(self):
        super().__init__('record_odom')
        self.declare_parameter('topic', '/odometry/ekf')
        self.declare_parameter('out', 'traj.tum')
        self.f = open(self.get_parameter('out').value, 'w')
        self.n = 0
        self.create_subscription(Odometry, self.get_parameter('topic').value, self.on_msg, 1000)

    def on_msg(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.f.write(f'{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n')
        self.n += 1


def main():
    rclpy.init(args=sys.argv)
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.f.close()
        node.get_logger().info(f'saved {node.n} poses')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
