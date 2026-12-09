## @file localization_ingest.py
# @brief Bounded queue drain for the bridge's single-threaded ROS executor.
"""Bounded queue drain for the bridge's single-threaded ROS executor."""

import time

## @brief Dispatch a bounded number of already-queued subscription samples within a time budget.
# @param subscription Existing subscription from which already-queued samples may be taken.
# @param callback Existing callback to invoke with the original input sample.
# @param limit Maximum number of queued messages/items consumed by this call.
# @param budget_s Maximum host-time budget in seconds for the bounded queue drain.
# @return `count`.
# @throws ValueError Raised with `'localization batch must be in [1,32]'`.
def drain_pending(subscription, callback, limit=32, budget_s=.002):
    if type(limit) is not int or not 1<=limit<=32:
        raise ValueError('localization batch must be in [1,32]')
    deadline=time.monotonic()+budget_s
    count=0
    for _ in range(limit):
        if time.monotonic() >= deadline:break
        with subscription.handle:
            item=subscription.handle.take_message(subscription.msg_type,subscription.raw)
        if item is None:break
        callback(item[0]);count+=1
    return count
