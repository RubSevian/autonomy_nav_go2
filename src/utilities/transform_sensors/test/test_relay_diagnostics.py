## @file test_relay_diagnostics.py
# @brief Callback timing preserves outputs/errors and bounds diagnostic state.
"""Callback timing preserves outputs/errors and bounds diagnostic state."""

import unittest

from transform_sensors.relay_diagnostics import RelayDiagnostics


## @brief Provide the synthetic `__init__` interface for relay diagnostics regressions.
class Clock:
    ## @brief Initialize Clock with stored `wall`, `cpu`.
    def __init__(self):
        self.wall = 1_000_000_000
        self.cpu = 10


## @brief Group the relay diagnostics regression cases and their isolated fixtures.
class RelayDiagnosticsTest(unittest.TestCase):
    ## @brief Verify return errors wall cpu and source discontinuity.
    def test_return_errors_wall_cpu_and_source_discontinuity(self):
        clock = Clock()
        diag = RelayDiagnostics(.5, mono=lambda: clock.wall, cpu=lambda: clock.cpu)
        message = object()

        ## @brief Advance independent fake wall/CPU work durations and preserve the original
        #   callback return value.
        # @param value Value supplied to `self.assertIs`.
        # @return `message`.
        def work(value):
            self.assertIs(value, message)
            clock.wall += 200_000_000
            clock.cpu += 5_000_000
            return message

        callback = diag.wrap('imu', work)
        self.assertIs(callback(message, None), message)
        clock.wall += 100_000_000
        self.assertIs(callback(message, {'source_timestamp': 35, 'received_timestamp': 40}), message)
        for stamp in (10, 20, 20, 5):
            diag.observe_header('imu', stamp)
        result = diag.snapshot()['streams']['imu']
        self.assertEqual(result['interval_count'], 2)
        self.assertEqual(result['wall_ns'], 400_000_000)
        self.assertEqual(result['cpu_ns'], 10_000_000)
        self.assertEqual(result['gap_max_ns'], 300_000_000)
        self.assertEqual(result['last_rmw_source_timestamp'], 35)
        self.assertEqual(result['last_rmw_received_timestamp'], 40)
        self.assertEqual(result['source_regressions'], 1)
        self.assertEqual(result['source_repeats'], 1)
        self.assertEqual(result['source_gap_max_ns'], 10)

        ## @brief Raise the original callback failure used to verify diagnostic exception
        #   propagation.
        # @param _ Unused compatibility argument accepted to match the existing callback, adapter
        #   or regression-fixture signature.
        # @throws RuntimeError Raised with `'original failure'`.
        def fail(_):
            raise RuntimeError('original failure')

        with self.assertRaisesRegex(RuntimeError, 'original failure'):
            diag.wrap('cloud', fail)(message, None)
        self.assertEqual(diag.streams['cloud']['errors'], 1)

    ## @brief Verify snapshot is cached and old result does not change.
    def test_snapshot_is_cached_and_old_result_does_not_change(self):
        clock = Clock()
        diag = RelayDiagnostics(1., mono=lambda: clock.wall, cpu=lambda: clock.cpu)
        callback = diag.wrap('imu', lambda m: m)
        callback(1, None)
        before = diag.snapshot()
        callback(2, None)
        self.assertIs(diag.snapshot(), before)
        self.assertEqual(before['streams']['imu']['buckets'][0]['count'], 1)
        clock.wall += 1_000_000_000
        after = diag.snapshot()
        self.assertEqual(after['streams']['imu']['count'], 2)
        self.assertEqual(after['streams']['imu']['interval_count'], 1)

    ## @brief Verify retention stays bounded across long run and long gap.
    def test_retention_stays_bounded_across_long_run_and_long_gap(self):
        clock = Clock()
        diag = RelayDiagnostics(1., mono=lambda: clock.wall, cpu=lambda: clock.cpu)
        callback = diag.wrap('imu', lambda m: m)
        for i in range(1000):
            clock.wall += 1_000_000_000
            callback(i, None)
        self.assertEqual(len(diag.streams['imu']['buckets']), 8)
        clock.wall += 20_000_000_000
        callback(0, None)
        result = diag.snapshot()['streams']['imu']
        self.assertEqual(result['count'], 1001)
        self.assertEqual(result['gap_max_ns'], 20_000_000_000)
        self.assertEqual(len(result['buckets']), 8)


if __name__ == '__main__':
    unittest.main()
