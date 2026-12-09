## @file time_alignment.py
# @brief Bounded, ROS-independent alignment of a shared LiDAR/IMU clock.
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

"""
Bounded, ROS-independent alignment of a shared LiDAR/IMU clock.

One-way traffic cannot identify absolute transport latency.  The smallest
observed receive-minus-measurement-end offset is an estimate, with a configured
margin.  It is frozen before publication so measurement intervals are preserved.
"""

from dataclasses import dataclass
import math


## @brief Configure common-clock warmup, sample support, scan-span and source-age rejection limits.
@dataclass(frozen=True)
class AlignmentConfig:
    warmup_s: float = 2.0
    margin_s: float = 0.02
    max_age_s: float = 0.5
    clock_jump_s: float = 0.1
    max_scan_duration_s: float = 0.2
    min_cloud_samples: int = 5
    min_imu_samples: int = 100

    ## @brief Reject invalid warmup, delay and sensor-dropout settings.
    # @throws ValueError Raised with `name + ' must be finite and positive'`.
    # @throws ValueError Raised with `name + ' must be a positive integer'`.
    # @throws ValueError Raised with `'margin + max scan duration must be smaller than max age'`.
    def __post_init__(self):
        for name in ('warmup_s', 'margin_s', 'max_age_s', 'clock_jump_s', 'max_scan_duration_s'):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be finite and positive')
        for name in ('min_cloud_samples', 'min_imu_samples'):
            if type(getattr(self, name)) is not int or getattr(self, name) < 1:
                raise ValueError(name + ' must be a positive integer')
        if self.margin_s + self.max_scan_duration_s >= self.max_age_s:
            raise ValueError('margin + max scan duration must be smaller than max age')


## @brief Qualify source timestamps through warmup, age and dropout state checks.
class SensorTimeAlignment:
    """
    One session, one immutable offset, O(1) state; faults require restart.

    Callbacks supply receive ROS/monotonic time before processing.  Cloud spans
    cover all original points, including points later removed by self-filtering.
    A fault stops both streams, avoiding a discontinuity inside an active LIO.
    """

    ## @brief Validate clock-map configuration and initialize its warmup/source-order state.
    # @param config Configuration mapping governing this component; values are validated by the
    #   owning loader.
    def __init__(self, config=AlignmentConfig()):
        self.config = config
        self.state = 'WARMUP'
        self.reason = 'collecting_clock_samples'
        self.offset_ns = None
        self._first_mono = None
        self._last_receive = None
        self._minimum_offset = None
        self._last_source = {}
        self.seen = {'cloud': 0, 'imu': 0}
        self.accepted = {'cloud': 0, 'imu': 0}
        self.dropped = {'cloud': 0, 'imu': 0}
        self.last_age_ns = {'cloud': None, 'imu': None}

    ## @brief Reject and account for one stream sample without publishing a substitute timestamp.
    # @param stream Original IMU/cloud stream identity whose rejected-sample count is updated.
    # @param reason Explicit status/rejection reason retained in diagnostics.
    # @param fault Whether this rejected sample should also latch the explicit alignment fault.
    # @details Updates stored `reason`, `state`.
    def _drop(self, stream, reason, fault=False):
        self.dropped[stream] += 1
        if self.state != 'FAULT':
            self.reason = reason
            if fault:
                self.state = 'FAULT'
        return None

    ## @brief Return mapped acquisition-start ns, or None during warmup/rejection.
    # @param stream Original IMU/cloud stream identity retained for separate source-order
    #   qualification.
    # @param source_ns Original sensor acquisition timestamp in nanoseconds; not a callback-time
    #   replacement.
    # @param receive_ros_ns ROS-clock receipt timestamp in nanoseconds; distinct from source
    #   acquisition time.
    # @param receive_mono_ns Host-monotonic receipt timestamp in nanoseconds.
    # @param span_ns Acquisition span in nanoseconds from the supplied sample start.
    # @return Depending on the accepted/rejected branch: `self._drop(...)`, `mapped`.
    # @details Updates stored `_last_receive`, `_first_mono`, `_minimum_offset`, `offset_ns`,
    #   `state`, `reason`.
    # @throws ValueError Raised with `'Unknown sensor stream: ' + str(stream)`.
    def map_stamp(self, stream, source_ns, receive_ros_ns, receive_mono_ns, span_ns=0):
        """Return mapped acquisition-start ns, or None during warmup/rejection."""
        if stream not in self.seen:
            raise ValueError('Unknown sensor stream: ' + str(stream))
        if self.state == 'FAULT':
            return self._drop(stream, self.reason)
        if (
            any(type(v) is not int for v in (source_ns, receive_ros_ns, receive_mono_ns, span_ns))
            or source_ns <= 0
            or receive_ros_ns <= 0
            or receive_mono_ns < 0
            or span_ns < 0
            or (stream == 'imu' and span_ns != 0)
            or span_ns > self.config.max_scan_duration_s * 1e9
        ):
            return self._drop(stream, 'invalid_measurement_time')

        if self._last_receive is not None:
            old_ros, old_mono = self._last_receive
            if (
                receive_mono_ns < old_mono
                or abs((receive_ros_ns - old_ros) - (receive_mono_ns - old_mono))
                > self.config.clock_jump_s * 1e9
            ):
                return self._drop(stream, 'host_clock_jump', fault=True)
        self._last_receive = (receive_ros_ns, receive_mono_ns)
        previous = self._last_source.get(stream)
        if previous is not None and source_ns <= previous:
            return self._drop(
                stream,
                'sensor_clock_reset'
                if previous - source_ns > self.config.max_age_s * 1e9
                else 'duplicate_or_out_of_order',
                fault=previous - source_ns > self.config.max_age_s * 1e9,
            )
        self._last_source[stream] = source_ns
        self.seen[stream] += 1

        if self.state == 'WARMUP':
            if self._first_mono is None:
                self._first_mono = receive_mono_ns
            candidate = receive_ros_ns - source_ns - span_ns
            self._minimum_offset = (
                candidate if self._minimum_offset is None else min(self._minimum_offset, candidate)
            )
            if (
                receive_mono_ns - self._first_mono < self.config.warmup_s * 1e9
                or self.seen['cloud'] < self.config.min_cloud_samples
                or self.seen['imu'] < self.config.min_imu_samples
            ):
                return self._drop(stream, 'collecting_clock_samples')
            self.offset_ns = self._minimum_offset - round(self.config.margin_s * 1e9)
            self.state = 'LOCKED'

        mapped = source_ns + self.offset_ns
        age = receive_ros_ns - mapped
        self.last_age_ns[stream] = age
        if mapped <= 0 or age < span_ns:
            return self._drop(stream, 'measurement_in_future', fault=True)
        if age > self.config.max_age_s * 1e9:
            return self._drop(stream, 'measurement_stale')
        self.accepted[stream] += 1
        self.reason = ''
        return mapped

    ## @brief Return a small snapshot without retaining messages or per-sample history.
    # @return Mapping containing `state`, `reason`, `offset_ns`, `seen`, `accepted`, `dropped`,
    #   `last_age_s`, `absolute_transport_latency_known`.
    def status(self):
        """Return a small snapshot without retaining messages or per-sample history."""
        return {
            'state': self.state,
            'reason': self.reason,
            'offset_ns': self.offset_ns,
            'seen': dict(self.seen),
            'accepted': dict(self.accepted),
            'dropped': dict(self.dropped),
            'last_age_s': {
                k: v / 1e9 if v is not None else None for k, v in self.last_age_ns.items()
            },
            'absolute_transport_latency_known': False,
        }
