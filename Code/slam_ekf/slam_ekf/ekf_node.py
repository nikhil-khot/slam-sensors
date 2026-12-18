"""ROS 2 node around EkfCore: wheel odometry + IMU -> /odometry/ekf and the odom -> base_footprint TF (Stage 3.2).

  ros2 run slam_ekf ekf_node --ros-args --params-file Code/slam_ekf/config/ekf.yaml

Config F (Stage 6.1): with the parameter `vo_topic` set, the camera's visual odometry is a third input (EkfCore.vo).
RTAB-Map reports a lost frame as an empty pose (all-zero orientation): that one is skipped.

Deterministic on a bag replay: incoming messages are buffered and fed to the filter in header-stamp order, only up to
the newest time all streams have reached -- so the result does not depend on the order callbacks happen to run in.
One output (Odometry + TF) per odometry message, stamped with that message's time. Parameters: config/ekf.yaml.
"""
import heapq
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from slam_ekf.ekf_core import EkfCore, EkfParams

ROS_PARAMS = {'odom_topic': '/odom', 'imu_topic': '/imu', 'output_topic': '/odometry/ekf',
              'odom_frame': 'odom', 'base_frame': 'base_footprint', 'publish_tf': True,
              'vo_topic': ''}     # visual odometry; empty = not used (Config D)
IMU, ODOM, VO = 0, 1, 2   # at equal stamps the IMU message goes first (same rule as ekf_core.run)


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EkfNode(Node):
    def __init__(self):
        super().__init__('slam_ekf')
        for name, default in ROS_PARAMS.items():
            self.declare_parameter(name, default)
        defaults = EkfParams()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, float(value))
        get = lambda n: self.get_parameter(n).value
        self.ekf = EkfCore(EkfParams.from_dict({n: get(n) for n in vars(defaults)}))
        self.odom_frame, self.base_frame = get('odom_frame'), get('base_frame')
        self.publish_tf = get('publish_tf')

        self.queue = []                    # heap of (stamp, kind, sequence, msg)
        self.seq = 0
        self.latest = {IMU: -math.inf, ODOM: -math.inf}
        self.started = False
        self.pub = self.create_publisher(Odometry, get('output_topic'), 50)
        self.tf = TransformBroadcaster(self)
        # Reliable, deep queues: a dropped message would make the result depend on the machine's load
        self.create_subscription(Odometry, get('odom_topic'), lambda m: self.push(ODOM, m), 500)
        self.create_subscription(Imu, get('imu_topic'), lambda m: self.push(IMU, m), 2000)
        vo_topic = get('vo_topic')
        if vo_topic:
            self.latest[VO] = -math.inf
            self.create_subscription(Odometry, vo_topic, lambda m: self.push(VO, m), 200)
        self.get_logger().info(f'EKF on {get("odom_topic")} + {get("imu_topic")}{" + " + vo_topic if vo_topic else ""}'
                               f' -> {get("output_topic")}'
                               + (f', TF {self.odom_frame} -> {self.base_frame}' if self.publish_tf else ''))

    def push(self, kind, msg):
        t = stamp(msg)
        self.latest[kind] = max(self.latest[kind], t)
        heapq.heappush(self.queue, (t, kind, self.seq, msg))
        self.seq += 1
        self.process(min(self.latest.values()))

    def process(self, until):
        while self.queue and self.queue[0][0] <= until:
            t, kind, _, msg = heapq.heappop(self.queue)
            if kind == IMU:
                self.ekf.imu(t, msg.angular_velocity.z, msg.linear_acceleration.x)
                continue
            if kind == VO:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                if self.started and q.z * q.z + q.w * q.w + q.x * q.x + q.y * q.y > 0.25:
                    self.ekf.vo(t, p.x, p.y, yaw_of(q))
                continue
            if not self.started:            # start where the odometry starts (its frame)
                p = msg.pose.pose
                self.ekf.set_pose(p.position.x, p.position.y, yaw_of(p.orientation))
                self.started = True
            self.ekf.odom(t, msg.twist.twist.linear.x, msg.twist.twist.angular.z)
            self.publish(msg.header.stamp)

    def publish(self, header_stamp):
        x, y, th = self.ekf.pose
        v, w = self.ekf.velocity
        qz, qw = math.sin(th / 2), math.cos(th / 2)
        out = Odometry()
        out.header.stamp, out.header.frame_id, out.child_frame_id = header_stamp, self.odom_frame, self.base_frame
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = qz, qw
        P = self.ekf.P
        cov = [0.0] * 36                    # x, y, z, roll, pitch, yaw
        for i, si in enumerate((0, 1, None, None, None, 2)):
            for j, sj in enumerate((0, 1, None, None, None, 2)):
                if si is not None and sj is not None:
                    cov[6 * i + j] = float(P[si, sj])
        out.pose.covariance = cov
        out.twist.twist.linear.x, out.twist.twist.angular.z = v, w
        tcov = [0.0] * 36
        tcov[0], tcov[35] = float(P[3, 3]), float(P[4, 4])
        out.twist.covariance = tcov
        self.pub.publish(out)
        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = header_stamp, self.odom_frame, self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = EkfNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.ekf.n_vo:
            print(f'visual odometry: {node.ekf.n_vo} updates, {node.ekf.n_vo_rejected} rejected by the gate')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
