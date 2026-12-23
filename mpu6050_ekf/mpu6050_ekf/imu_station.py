"""Read calibrated MPU6050 samples over serial at 115200 baud."""
import time

import numpy as np
import rclpy
import serial
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Imu
from std_msgs.msg import UInt64MultiArray

from .attitude import ACC_VAR, GYRO_VAR
from .transport import SampleClock, parse

ACC = np.diag(ACC_VAR).ravel().tolist()
GYR = np.diag(GYRO_VAR).ravel().tolist()


class IMUStationNode(Node):
    def __init__(self):
        super().__init__('imu_station')
        self.port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.pub = self.create_publisher(Imu, '/imu/data_raw', 30)
        self.info = self.create_publisher(UInt64MultiArray, '/imu/sample_info', 30)
        self.ser = None
        self.retry = 0.
        self.last_warning = -1e9
        self.timer = self.create_timer(0.002, self.poll)

    def warn(self, text):
        if time.monotonic() - self.last_warning >= 2:
            self.last_warning = time.monotonic()
            self.get_logger().warning(text)

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except OSError:
                pass
            self.ser = None

    def poll(self):
        try:
            if self.ser is None:
                if time.monotonic() < self.retry:
                    return
                self.ser = serial.Serial(self.port, 115200, timeout=0)
                self.ser.reset_input_buffer()
                self.buffer = bytearray()
                self.clock_map = SampleClock()
                self.get_logger().info('Connected. Keep level and still for 10 seconds.')
            n = self.ser.in_waiting
            if not n:
                return
            self.buffer.extend(self.ser.read(min(n, 4096)))
            while b'\n' in self.buffer:
                line, _, self.buffer = self.buffer.partition(b'\n')
                if line.startswith(b'#'):
                    self.warn(line.decode(errors='replace').strip())
                    continue
                try:
                    packet = parse(line)
                except ValueError as exc:
                    self.warn('Skipped serial packet. ' + str(exc))
                    continue
                self.send(*packet)
            if len(self.buffer) > 200:
                self.buffer.clear()
                self.warn('Serial line too long. Check baud rate.')
        except (serial.SerialException, OSError) as exc:
            self.close()
            self.retry = time.monotonic() + 1.
            self.warn(f'{exc}. Retrying {self.port}.')

    def send(self, seq, tick, flags, values):
        stamp, gap = self.clock_map.update(seq, tick, self.get_clock().now().nanoseconds)
        if gap:
            self.warn('IMU timing or sequence gap. Check the diagnostic recording.')
        if stamp is None:
            return
        msg = Imu()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1000000000)
        msg.header.frame_id = 'imu_link'
        msg.orientation_covariance[0] = -1.
        a, w = msg.linear_acceleration, msg.angular_velocity
        a.x, a.y, a.z, w.x, w.y, w.z = values
        msg.linear_acceleration_covariance = ACC
        msg.angular_velocity_covariance = GYR
        self.pub.publish(msg)
        self.info.publish(UInt64MultiArray(data=[stamp, seq, tick, flags]))


def main(args=None):
    rclpy.init(args=args)
    node = IMUStationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
