"""Offline checks for the hold comparison, without starting ROS."""
import math
import unittest

import numpy as np

from stationary_metrics import body, metrics, paired


class StationaryMetricsTests(unittest.TestCase):
    def test_vehicle_origin_rotates_with_sensor(self):
        half = math.sqrt(.5)
        p = body(np.array([1., 2., 0., 0., 0., half, half]), np.array([-.3, 0., 0.]))
        np.testing.assert_allclose(p, (1., 1.7, 0., math.pi/2))

    def test_single_excursion_does_not_set_endpoint(self):
        t = np.arange(0., 20., .05)
        p = np.zeros((len(t), 4))
        p[80, 0] = .05
        p[-20:, :2] = [.003, .004]
        p[:20, 3], p[20:, 3] = math.radians(179.), math.radians(-179.)
        d = metrics(t, p, 0, 20)
        self.assertAlmostEqual(d['final_xy_mm'], 5.)
        self.assertAlmostEqual(d['peak_xy_mm'], 50.)
        self.assertAlmostEqual(d['final_yaw_deg'], 2.)
        with self.assertRaises(ValueError):
            metrics(t[t>2], p[t>2], 0, 20)

    def test_pair_once_and_exclude_missing_measurements(self):
        a = np.array([0, 10000000, 20000000, 30000000])
        b = np.array([900, 20001000, 30001001])
        np.testing.assert_array_equal(paired(a, b), [[0, 2], [0, 1]])


if __name__ == '__main__':
    unittest.main()
