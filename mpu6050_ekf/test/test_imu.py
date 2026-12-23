"""Unit tests for the transport and attitude estimator. No ROS runtime required."""
import unittest

import numpy as np

from mpu6050_ekf.attitude import AttitudeEKF, G, rot, tilt, swing_to_up
from mpu6050_ekf.transport import MASK, SampleClock, parse


class SensorTests(unittest.TestCase):
    def test_packet(self):
        seq, tick, flags, values = parse(b'50,500000,0,0,0,9.806,0,0,0')
        self.assertEqual((seq, tick, flags), (50, 500000, 0))
        self.assertAlmostEqual(values[2], 9.806)
        for packet in (b'0,0,9.8,0,0,0', b'50,500000,0,nan,0,9.8,0,0,0'):
            with self.assertRaises(ValueError):
                parse(packet)

    def test_clock_wrap_and_gap(self):
        clock = SampleClock()
        clock.update(MASK, MASK - 4999, 1000000000)
        self.assertEqual(clock.update(0, 5000, 1010000000), (1010000000, False))
        self.assertEqual(clock.update(0, 5000, 1010000000), (None, True))
        self.assertTrue(clock.update(2, 25000, 1030000000)[1])

    def test_stationary_bias_and_gap(self):
        f = AttitudeEKF()
        a, w = [0, 0, G], [0.001, 0, -0.003]
        for i in range(100):
            self.assertEqual(f.step(i * 10000000, a, w), i >= 19)
        np.testing.assert_allclose(f.bias, w, atol=1e-8)
        np.testing.assert_allclose(rot(f.q)[2], [0, 0, 1], atol=1e-8)
        self.assertFalse(f.step(990000000, a, w))
        self.assertFalse(f.step(2000000000, a, w))
        self.assertIsNone(f.q)

    def test_roll_through_vertical(self):
        f = AttitudeEKF()
        for i in range(20):
            f.step(i * 10000000, [0, 0, G], [0, 0, 0])
        for i in range(1, 121):
            theta = np.radians(i)
            up = np.array([0, np.sin(theta), np.cos(theta)])
            self.assertTrue(f.step((19+i)*10000000, G*up, [np.radians(100), 0, 0]))
            self.assertLess(abs(tilt(rot(f.q)[2])[0] - theta), np.radians(1))
            np.testing.assert_allclose(rot(swing_to_up(up)) @ up, [0, 0, 1], atol=1e-8)
            self.assertGreaterEqual(np.linalg.eigvalsh(f.P).min(), -1e-12)


if __name__ == '__main__':
    unittest.main()
