"""Publish filtered orientation, diagnostics and a tilt-only TF for RViz2."""
from copy import deepcopy
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from geometry_msgs.msg import Vector3Stamped, TransformStamped
from tf2_ros import TransformBroadcaster

from .attitude import AttitudeEKF, RECOVERY_SPEED, rot, swing_to_up, tilt


class ImuEkfNode(Node):
    def __init__(self):
        super().__init__('imu_box_ekf')
        defaults = dict(gravity=9.80442, init_samples=20, bias_rw=2e-5,
                        accel_gate=0.12, tilt_noise=0.012, max_gap=0.5,
                        recovery_speed=RECOVERY_SPEED)
        settings = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.ekf = AttitudeEKF(**settings)
        self.tf_pub = TransformBroadcaster(self)
        self.data_pub = self.create_publisher(Imu, '/imu/ekf/data', 5)
        self.tilt_pub = self.create_publisher(Vector3Stamped, '/imu/ekf/tilt_deg', 5)
        self.bias_pub = self.create_publisher(Vector3Stamped, '/imu/ekf/bias', 5)
        self.status_pub = self.create_publisher(String, '/imu/ekf/status', 5)
        self.input_sub = self.create_subscription(
            Imu, '/imu/data_raw', self.handle_imu, qos_profile_sensor_data)
        self.last_display = None
        self.last_rx = None
        self.watchdog = self.create_timer(2.0, self.report)
        self.get_logger().info("Keep the MPU6050 stationary during initialization.")

    def report(self):
        if self.last_rx is None or time.monotonic()-self.last_rx > 1.0:
            status = "Waiting for raw IMU input"
        else:
            status = self.ekf.status
        self.status_pub.publish(String(data=status))
        if status not in ('fused', 'downweighted', 'initialized',
                          'recovering tilt at rest', 'tilt recovery complete'):
            self.get_logger().warning(status)

    def handle_imu(self, msg):
        self.last_rx = time.monotonic()
        if msg.header.frame_id != 'imu_link':
            self.ekf.status = 'Expected frame imu_link, received ' + repr(msg.header.frame_id)
            return
        if msg.linear_acceleration_covariance[0] == -1 or msg.angular_velocity_covariance[0] == -1:
            self.ekf.status = 'input marks acceleration or angular velocity unavailable'
            return
        stamp = msg.header.stamp
        ns = stamp.sec*1_000_000_000 + stamp.nanosec
        if ns <= 0:
            self.ekf.status = 'missing positive sensor timestamp'
            return
        a, w = msg.linear_acceleration, msg.angular_velocity
        old_status = self.ekf.status
        if not self.ekf.step(ns, [a.x, a.y, a.z], [w.x, w.y, w.z],
                             msg.linear_acceleration_covariance, msg.angular_velocity_covariance):
            return

        if self.ekf.status == 'initialized':
            self.last_display = None
            self.get_logger().info("EKF ready. Broadcasting tilt from world to imu_link.")
        elif (self.ekf.status != old_status and
              self.ekf.status in ('recovering tilt at rest', 'tilt recovery complete')):
            self.get_logger().info(self.ekf.status)
            self.status_pub.publish(String(data=self.ekf.status))
        # Keep all raw fields and their covariances. Only add the attitude.
        out = deepcopy(msg)
        q = out.orientation
        q.x, q.y, q.z, q.w = map(float, self.ekf.q)
        out.orientation_covariance = self.ekf.orientation_covariance().ravel().tolist()
        self.data_pub.publish(out)

        # Legacy numeric readout. Roll is ambiguous when X is vertical.
        up = rot(self.ekf.q)[2]
        roll, pitch = tilt(up)
        self.send_vector(self.tilt_pub, msg.header, [math.degrees(roll), math.degrees(pitch), 0.])
        self.send_vector(self.bias_pub, msg.header, self.ekf.bias)

        # imu_link is the root of the display URDF.
        # Do not reconstruct from roll/pitch near the Euler singularity.
        display = swing_to_up(up, self.last_display)
        if self.last_display is not None and display @ self.last_display < 0:
            display = -display
        self.last_display = display
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'world'
        tf.child_frame_id = 'imu_link'
        q = tf.transform.rotation
        q.x, q.y, q.z, q.w = map(float, display)
        self.tf_pub.sendTransform(tf)

    @staticmethod
    def send_vector(pub, header, v):
        out = Vector3Stamped()
        out.header = header
        out.vector.x, out.vector.y, out.vector.z = map(float, v)
        pub.publish(out)


def spin_node(cls, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = cls()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    spin_node(ImuEkfNode, args)


if __name__ == '__main__':
    main()
