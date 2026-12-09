## @file imu_batch.py
# @brief Consume a bounded IMU batch without changing packets or their metadata.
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

"""Consume a bounded IMU batch without changing packets or their metadata."""


## @brief Read a bounded batch through the installed subscription interface.
# @param subscription Existing subscription from which already-queued samples may be taken.
# @param first Already-received first sample; retained as part of the bounded batch.
# @param info Original ROS middleware message information associated with the received sample.
# @param consume Consumer invoked with each original IMU message and its receipt metadata.
# @param limit Maximum number of queued messages/items consumed by this call.
# @return `count`.
# @throws ValueError Raised with `'invalid IMU batch limit'`.
def drain_imu(subscription, first, info, consume, limit=8):
    """Read a bounded batch through the installed subscription interface."""
    if type(limit) is not int or not 1 <= limit <= 64:
        raise ValueError('invalid IMU batch limit')
    consume(first, info)
    count = 1
    for _ in range(limit - 1):
        with subscription.handle:
            item = subscription.handle.take_message(subscription.msg_type, subscription.raw)
        if item is None:
            break
        consume(item[0], item[1])
        count += 1
    return count
