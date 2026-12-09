## @file test_imu_batch.py
# @brief Bounded raw IMU intake preserves every consumed packet and receipt.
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

"""Bounded raw IMU intake preserves every consumed packet and receipt."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from transform_sensors.imu_batch import drain_imu


## @brief Build an ordered raw-IMU subscription fixture preserving source and DDS receipt metadata.
# @return Tuple containing `packets`, `sub`, `rows`.
def _fixture():
    packets = [(bytes([i]), {'source_timestamp': 100 + i, 'received_timestamp': 200 + i})
               for i in range(20)]
    rows = list(packets[1:])
    handle = MagicMock()

    ## @brief Require raw byte decoding and consume one original queued IMU packet.
    # @param kind Operand used in `kind is bytes`.
    # @param raw Terminal line or None indicating EOF/interruption of the calibration input reader.
    # @return `rows.pop(0) if rows else None`.
    def take(kind, raw):
        assert kind is bytes and raw is True
        return rows.pop(0) if rows else None

    handle.take_message.side_effect = take
    sub = SimpleNamespace(handle=handle, msg_type=bytes, raw=True)
    return packets, sub, rows


## @brief Keep unread packets queued and pass consumed objects through intact.
def test_bounded_batch_preserves_original_bytes_metadata_and_order():
    """Keep unread packets queued and pass consumed objects through intact."""
    packets, sub, rows = _fixture()
    seen = []
    count = drain_imu(sub, *packets[0], lambda msg, info: seen.append((msg, info)))
    assert count == 8 and rows == packets[8:]
    for received, original in zip(seen, packets):
        assert received[0] is original[0]
        assert received[1] is original[1]


## @brief Process the bounded tail exactly once on subsequent executor calls.
def test_repeated_batches_leave_no_consumed_packet_unprocessed():
    """Process the bounded tail exactly once on subsequent executor calls."""
    packets, sub, rows = _fixture()
    seen = []
    first = packets[0]
    while True:
        drain_imu(sub, *first, lambda msg, info: seen.append((msg, info)))
        if not rows:
            break
        first = rows.pop(0)
    assert seen == packets


## @brief Propagate a consumer failure without taking the next queued packet.
def test_error_stops_before_consuming_unchecked_following_packets():
    """Propagate a consumer failure without taking the next queued packet."""
    packets, sub, rows = _fixture()

    ## @brief Raise an invalid-IMU error before further queued packets can be consumed.
    # @param unused Unused compatibility argument accepted to match the existing callback, adapter
    #   or regression-fixture signature.
    # @throws ValueError Raised with `'invalid IMU'`.
    def reject(*unused):
        raise ValueError('invalid IMU')

    with pytest.raises(ValueError, match='invalid IMU'):
        drain_imu(sub, *packets[0], reject)
    assert rows == packets[1:]


## @brief Reject invalid batch sizes before consuming or inspecting packets.
def test_invalid_limits_fail_before_reading_anything():
    """Reject invalid batch sizes before consuming or inspecting packets."""
    packets, sub, rows = _fixture()
    for limit in (0, 65, True):
        with pytest.raises(ValueError):
            drain_imu(sub, *packets[0], None, limit)
    assert rows == packets[1:]
