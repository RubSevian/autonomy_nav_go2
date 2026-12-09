## @file test_imu_cdr.py
# @brief Wire parity with installed ROS serialization; no node, DDS or hardware.
# Copyright (c) 2026 RubSevian
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Wire parity with installed ROS serialization; no node, DDS or hardware."""

import math
import struct
import unittest

from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
from transform_sensors.imu_cdr import ImuCdr


## @brief Group the imu cdr regression cases and their isolated fixtures.
class ImuCdrTests(unittest.TestCase):
    ## @brief Create the isolated Imu Cdr Tests regression inputs before execution.
    # @details Updates stored `codec`.
    def setUp(self):
        self.codec = ImuCdr()
        self.assertIsNotNone(self.codec.template)

    ## @brief Construct a fully populated original IMU message with the requested header frame.
    # @param frame Coordinate-frame identifier copied into the original IMU header.
    # @return `m`.
    def message(self, frame):
        m = Imu()
        m.header.stamp.sec = 1792441000
        m.header.stamp.nanosec = 123456789
        m.header.frame_id = frame
        m.orientation.x = 0.1
        m.orientation.y = -0.2
        m.orientation.z = 0.3
        m.orientation.w = 0.9
        m.angular_velocity.x = -4.0
        m.angular_velocity.y = 5.0
        m.angular_velocity.z = -6.0
        m.linear_acceleration.x = 7.0
        m.linear_acceleration.y = -8.0
        m.linear_acceleration.z = 9.81
        m.orientation_covariance = [float(i) for i in range(9)]
        return m

    ## @brief Verify projection matches decoder for variable utf8 headers.
    def test_projection_matches_decoder_for_variable_utf8_headers(self):
        for frame in ['', 'a', 'body', 'utlidar_imu_1', 'камера', 'x' * 300]:
            m = self.message(frame)
            expected = self.codec.read(m)
            actual = self.codec.read(serialize_message(m))
            self.assertEqual(actual, expected)
        self.assertEqual(self.codec.projected, 6)

    ## @brief Verify output is standard imu with existing zero covariance contract.
    def test_output_is_standard_imu_with_existing_zero_covariance_contract(self):
        ns = 1792441000123456789
        ori = (0.2, 0.3, -0.4, 0.5)
        g = (1.0, -2.0, 3.0)
        acc = (-4.0, 5.0, -6.0)
        actual = deserialize_message(self.codec.encode(ns, ori, g, acc), Imu)
        expected = Imu()
        expected.header.frame_id = 'body'
        expected.header.stamp.sec, expected.header.stamp.nanosec = divmod(ns, 10**9)
        for obj, axes, values in [
            (expected.orientation, 'xyzw', ori),
            (expected.angular_velocity, 'xyz', g),
            (expected.linear_acceleration, 'xyz', acc),
        ]:
            for axis, value in zip(axes, values):
                setattr(obj, axis, value)
        self.assertEqual(actual, expected)

    ## @brief Verify legacy and raw buffers are independent.
    def test_legacy_and_raw_buffers_are_independent(self):
        raw = self.codec.encode(10**9, (1.0, 2.0, 3.0, 4.0), (5.0, 6.0, 7.0), (8.0, 9.0, 10.0))
        legacy = self.codec.encode(10**9, (0.0, 0.0, 0.0, 1.0), (5.0, 6.0, 7.0), (0.0, 0.0, 0.0))
        self.assertEqual(deserialize_message(raw, Imu).linear_acceleration.x, 8.0)
        self.assertEqual(deserialize_message(legacy, Imu).linear_acceleration.x, 0.0)

    ## @brief Verify unverified layout uses ros decoder.
    def test_unverified_layout_uses_ros_decoder(self):
        m = self.message('body')
        self.codec.template = None
        self.assertEqual(self.codec.read(serialize_message(m)), self.codec.read(m))
        self.assertEqual(self.codec.projected, 0)

    ## @brief Verify nonfinite fields are not hidden from existing validator.
    def test_nonfinite_fields_are_not_hidden_from_existing_validator(self):
        m = self.message('body')
        m.angular_velocity.x = float('nan')
        m.orientation.w = float('inf')
        r = self.codec.read(serialize_message(m))
        self.assertTrue(math.isnan(r[3][0]))
        self.assertTrue(math.isinf(r[2][3]))

    ## @brief Verify invalid header shape is not projected.
    def test_invalid_header_shape_is_not_projected(self):
        wire = bytearray(serialize_message(self.message('body')))
        struct.pack_into('<I', wire, 12, 0xFFFFFFFF)
        self.assertIsNone(self.codec._start(wire))
        self.assertIsNone(self.codec._start(b''))

    ## @brief Verify stamp nanoseconds preserved for invalid stamp guard.
    def test_stamp_nanoseconds_preserved_for_invalid_stamp_guard(self):
        m = self.message('body')
        m.header.stamp.sec = -1
        m.header.stamp.nanosec = 1000000001
        self.assertEqual(self.codec.read(serialize_message(m))[:2], (-1, 1000000001))


if __name__ == '__main__':
    unittest.main()
