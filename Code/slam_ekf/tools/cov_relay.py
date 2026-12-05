#!/usr/bin/env python3
"""Republish /odom and /imu with covariances filled in, for robot_localization (Stage 3.2 reference).

The bags' messages carry zero covariances (Gazebo sets none) and robot_localization takes its measurement noise from
the messages, so this relay writes the same noise values our EKF uses (config/ekf.yaml) into
/odom_cov (twist vx, vyaw) and /imu_cov (angular velocity). Started by tools/compare.launch.py.
"""
import sys
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'ekf.yaml'
BIG = 1e6       # variance for what the message does not measure


class CovRelay(Node):
    def __init__(self):
        super().__init__('cov_relay')
        self.p = next(iter(yaml.safe_load(CONFIG.read_text()).values()))['ros__parameters']
        self.pub_odom = self.create_publisher(Odometry, '/odom_cov', 500)
        self.pub_imu = self.create_publisher(Imu, '/imu_cov', 2000)
        self.create_subscription(Odometry, '/odom', self.on_odom, 500)
        self.create_subscription(Imu, '/imu', self.on_imu, 2000)

    def on_odom(self, m):
        p, v, w = self.p, m.twist.twist.linear.x, m.twist.twist.angular.z
        sv = p['odom_v_sigma_abs'] + p['odom_v_sigma_rel'] * abs(v)
        sw = p['odom_w_sigma_abs'] + p['odom_w_sigma_rel'] * abs(w) + p['odom_w_sigma_from_v'] * abs(v)
        cov = [0.0] * 36
        for i in range(6):
            cov[7 * i] = BIG
        cov[0], cov[7], cov[35] = sv * sv, 1e-4, sw * sw         # vx, vy (non-holonomic: ~0), vyaw
        m.twist.covariance = cov
        self.pub_odom.publish(m)

    def on_imu(self, m):
        g = self.p['gyro_sigma'] ** 2
        m.angular_velocity_covariance = [g, 0.0, 0.0, 0.0, g, 0.0, 0.0, 0.0, g]
        m.orientation_covariance = [-1.0] + [0.0] * 8              # never use the simulator's true attitude
        self.pub_imu.publish(m)


def main():
    rclpy.init(args=sys.argv)
    node = CovRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
