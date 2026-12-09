## @file test_envelope_windows.py
# @brief Window-boundary regressions: pure timestamp fixtures, no ROS transport.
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

"""Window-boundary regressions: pure timestamp fixtures, no ROS transport."""

import unittest
from dataclasses import replace

from transform_sensors.bounded_time_alignment import BoundedConfig

from test_bounded_alignment import BoundedTimeAlignment
from test_bounded_alignment import events
from test_bounded_alignment import M
from test_bounded_alignment import NS
from test_bounded_alignment import R
from test_bounded_alignment import S


## @brief Construct mixed-rate events whose envelope window is opened by cloud and closed by IMU.
# @return Result of `sorted(rows)`.
def boundary_rows():
    rows = events(3)
    for i in range(301):
        t = 3 * NS + i * 4_000_000
        rows.append((t + 2_000_000, 'imu', S + t, 0))
    for i in range(7):
        # The cloud opens the [3.002,4.002) window; an IMU closes it.
        t = 3 * NS + i * 200_000_000 + (0 if i < 5 else 1_000_000)
        rows.append((t + 2_000_000, 'cloud', S + t, 0))
    return sorted(rows)


## @brief Group the envelope windows regression cases and their isolated fixtures.
class EnvelopeWindowTests(unittest.TestCase):
    ## @brief Verify two second dropout keeps measurement limits.
    def test_two_second_dropout_keeps_measurement_limits(self):
        clock = self.undersampled_clock()
        clock.config = replace(clock.config, sensor_dropout_s=2.0)
        clock._last_arrival = {'imu': M, 'cloud': M}
        self.assertTrue(clock.check_health(M + 1_500_000_000))
        self.assertTrue(clock.check_health(M + 2 * NS))
        self.assertFalse(clock.check_health(M + 2 * NS + 1))
        self.assertEqual(clock.dropout_diagnostic['limit_s'], 2.0)
        self.assertEqual(clock.config.max_age_s, .5)
        self.assertEqual(clock.config.max_scan_duration_s, .2)
        with self.assertRaises(ValueError):
            BoundedConfig(sensor_dropout_s=2.01)

    ## @brief Verify dropout waits one second without relaxing measurement age.
    def test_dropout_waits_one_second_without_relaxing_measurement_age(self):
        clock = self.undersampled_clock()
        clock._last_arrival = {'imu': M, 'cloud': M}
        self.assertTrue(clock.check_health(M + 600_000_000))
        self.assertTrue(clock.check_health(M + NS))
        self.assertFalse(clock.check_health(M + NS + 1))
        self.assertEqual(clock.config.max_age_s, .5)
        self.assertEqual(clock.status()['dropout_diagnostic']['streams'], ['imu', 'cloud'])

    ## @brief Build a locked clock fixture whose current envelope lacks required per-stream samples.
    # @return `clock`.
    def undersampled_clock(self):
        clock = BoundedTimeAlignment()
        for arrival, stream, source, span in events(3):
            clock.map_stamp(stream, source, R + arrival, M + arrival, span)
        clock._window_start = M + 3 * NS
        clock._window_counts = {'cloud': 14, 'imu': 95}
        clock._window_min = (S + 3 * NS, R - S)
        return clock

    ## @brief Verify 95 imu window skips fit then recovers with sufficient window.
    def test_95_imu_window_skips_fit_then_recovers_with_sufficient_window(self):
        clock = self.undersampled_clock()
        updates = clock.model_updates
        clock._observe_envelope('cloud', S + 4 * NS, R + 4 * NS, M + 4 * NS)
        self.assertEqual(clock.state, 'LOCKED')
        self.assertEqual(clock.model_updates, updates)
        self.assertEqual(clock.skipped_envelope_windows, 1)
        clock._window_counts = {'cloud': 15, 'imu': 200}
        clock._observe_envelope('imu', S + 5 * NS, R + 5 * NS, M + 5 * NS)
        self.assertEqual(clock.state, 'LOCKED')
        self.assertEqual(clock.consecutive_skipped_windows, 0)

    ## @brief Verify two incomplete windows still latch.
    def test_two_incomplete_windows_still_latch(self):
        clock = self.undersampled_clock()
        clock._observe_envelope('cloud', S + 4 * NS, R + 4 * NS, M + 4 * NS)
        clock._window_counts = {'cloud': 14, 'imu': 95}
        clock._observe_envelope('cloud', S + 5 * NS, R + 5 * NS, M + 5 * NS)
        self.assertEqual(clock.failure_reason, 'insufficient_common_envelope_samples')
        self.assertTrue(clock.status()['restart_required'])

    ## @brief Verify incomplete window does not allow sensor dropout.
    def test_incomplete_window_does_not_allow_sensor_dropout(self):
        clock = self.undersampled_clock()
        clock._observe_envelope('cloud', S + 4 * NS, R + 4 * NS, M + 4 * NS)
        self.assertFalse(clock.check_health(M + 5 * NS))
        self.assertEqual(clock.failure_reason, 'sensor_dropout_restart_required')
        detail = clock.status()['dropout_diagnostic']
        self.assertEqual(detail['detected_mono_ns'], M + 5 * NS)
        self.assertEqual(detail['limit_s'], 1.)
        self.assertTrue(detail['streams'])
        clock.check_health(M + 6 * NS)
        self.assertEqual(clock.status()['dropout_diagnostic'], detail)

    ## @brief Verify held model uncertainty is bounded even with fresh packets.
    def test_held_model_uncertainty_is_bounded_even_with_fresh_packets(self):
        clock = self.undersampled_clock()
        clock.consecutive_skipped_windows = 1
        clock.uncertainty_ns = 4_900_000
        clock._last_complete_envelope_mono = M + 2 * NS
        self.assertIsNone(
            clock.map_stamp('imu', S + 3 * NS, R + 3 * NS + 2_000_000, M + 3 * NS + 2_000_000)
        )
        self.assertEqual(clock.failure_reason, 'held_clock_uncertainty_exceeded')

    ## @brief Verify valid five cloud window keeps lock when closing stream changes.
    def test_valid_five_cloud_window_keeps_lock_when_closing_stream_changes(self):
        clock = BoundedTimeAlignment()
        for arrival, stream, source, span in boundary_rows():
            clock.map_stamp(stream, source, R + arrival, M + arrival, span)
        self.assertEqual(clock.state, 'LOCKED', clock.status())
        windows = clock.status()['envelope_window_history']
        closed = next(w for w in windows if w['start_mono_ns'] == M + 3 * NS + 2_000_000)
        self.assertEqual(closed['counts'], {'cloud': 5, 'imu': 250})
        self.assertEqual(closed['closing_stream'], 'imu')
        self.assertTrue(closed['sufficient'])

    ## @brief Verify one four cloud window holds previous model.
    def test_one_four_cloud_window_holds_previous_model(self):
        clock = BoundedTimeAlignment()
        for arrival, stream, source, span in boundary_rows():
            if stream == 'cloud' and source == S + 3 * NS + 400_000_000:
                continue
            clock.map_stamp(stream, source, R + arrival, M + arrival, span)
            if clock.state == 'DEGRADED':
                break
        self.assertEqual(clock.state, 'LOCKED')
        self.assertEqual(clock.consecutive_skipped_windows, 1)
        failed = clock.status()['envelope_window_history'][-1]
        self.assertEqual(failed['counts']['cloud'], 4)
        self.assertEqual(failed['required_counts'], {'cloud': 5, 'imu': 100})
        self.assertFalse(failed['sufficient'])

    ## @brief Verify closing cloud cannot rescue underfilled old window.
    def test_closing_cloud_cannot_rescue_underfilled_old_window(self):
        clock = BoundedTimeAlignment()
        rows = []
        for arrival, stream, source, span in boundary_rows():
            # Start window with IMU instead of cloud. Only four cloud samples
            # are inside it; the fifth arrives at its right boundary.
            if stream == 'cloud' and source == S + 3 * NS:
                continue
            if stream == 'cloud' and source == S + 4 * NS + 1_000_000:
                arrival -= 1_000_000
                source -= 1_000_000
            rows.append((arrival, stream, source, span))
        for arrival, stream, source, span in sorted(rows):
            clock.map_stamp(stream, source, R + arrival, M + arrival, span)
            if clock.state == 'DEGRADED':
                break
        self.assertEqual(clock.state, 'LOCKED')
        self.assertEqual(clock.consecutive_skipped_windows, 1)
        failed = clock.status()['envelope_window_history'][-1]
        self.assertEqual(failed['counts']['cloud'], 4)
        self.assertEqual(failed['closing_stream'], 'cloud')

    ## @brief Verify window history is bounded.
    def test_window_history_is_bounded(self):
        clock = BoundedTimeAlignment()
        for arrival, stream, source, span in events(30):
            clock.map_stamp(stream, source, R + arrival, M + arrival, span)
        self.assertEqual(clock.state, 'LOCKED')
        self.assertEqual(len(clock.status()['envelope_window_history']), 8)


if __name__ == '__main__':
    unittest.main()
