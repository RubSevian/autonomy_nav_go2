## @file test_localization_ingest.py
# @brief Queue backlog reproduction using real pairing logic; no robot or DDS.
"""Queue backlog reproduction using real pairing logic; no robot or DDS."""
from collections import deque
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace as NS
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from localization_ingest import drain_pending
from localization_pairing import LocalizationPairing,PairingConfig,PoseSample


## @brief Provide the synthetic `__init__`, `__enter__`, `__exit__`, `take_message` interface for
#   localization ingest regressions.
class Handle:
    ## @brief Initialize Handle with stored `rows`.
    # @param rows Original measurement/status records to feed in order.
    def __init__(self,rows):self.rows=deque(rows)
    ## @brief Expose the fake subscription handle during bounded queue draining.
    # @return This component instance for context-managed use.
    def __enter__(self):return self
    ## @brief Exit the fake subscription-handle context without additional cleanup.
    # @param args Unused compatibility argument accepted to match the existing callback, adapter or
    #   regression-fixture signature.
    def __exit__(self,*args):pass
    ## @brief Take one queued synthetic localization message or return no available work.
    # @param args Unused compatibility argument accepted to match the existing callback, adapter or
    #   regression-fixture signature.
    # @return `(self.rows.popleft(), None) if self.rows else None`.
    def take_message(self,*args):return (self.rows.popleft(),None) if self.rows else None


## @brief Build the fake raw/subscription handle consumed by bounded localization draining.
# @param rows Original measurement/status records to feed in order.
# @return Result of `NS(handle=Handle(rows), msg_type=object, raw=False)`.
def subscription(rows):return NS(handle=Handle(rows),msg_type=object,raw=False)


## @brief Verify backlog requires draining both streams and keeps original stamps.
def test_backlog_requires_draining_both_streams_and_keeps_original_stamps():
    now=10_000_000_000
    poses=[PoseSample(now-2_000_000_000+i*10_000_000,'camera_init','aft_mapped',
                     (0.,0.,0.),(0.,0.,0.,1.)) for i in range(20)]
    poses.append(replace(poses[-1],stamp_ns=now-100_000_000))
    p=LocalizationPairing(PairingConfig(max_age_s=.5))
    odom=subscription(poses);tf=subscription(poses)
    resolve=lambda o,t:replace(t,frame='map',child='vehicle')
    drain_pending(odom,p.observe_odom,1);drain_pending(tf,p.observe_tf,1)
    assert p.select(now,resolve) is None
    assert drain_pending(odom,p.observe_odom)==20
    assert p.select(now,resolve) is None  # never synthesize TF from odometry
    assert drain_pending(tf,p.observe_tf)==20
    assert p.select(now,resolve).odom.stamp_ns==now-100_000_000
    assert p.select(now+600_000_000,resolve) is None  # no lease renewal


## @brief Verify backlog work is bounded and order preserved.
def test_backlog_work_is_bounded_and_order_preserved():
    sub=subscription(range(100));seen=[]
    assert drain_pending(sub,seen.append)==32
    assert seen==list(range(32)) and len(sub.handle.rows)==68


## @brief Verify slow callback drain yields before next message.
def test_slow_callback_drain_yields_before_next_message():
    import time
    from types import SimpleNamespace
    from contextlib import nullcontext
    pending=list(range(20));seen=[]
    ## @brief Provide the synthetic `__enter__`, `__exit__`, `take_message` interface for
    #   localization ingest regressions.
    class Handle:
        ## @brief Expose the fake handle used to test bounded draining under a slow callback.
        # @return This component instance for context-managed use.
        def __enter__(self):return self
        ## @brief Exit the fake slow-callback subscription-handle context.
        # @param args Unused compatibility argument accepted to match the existing callback,
        #   adapter or regression-fixture signature.
        def __exit__(self,*args):pass
        ## @brief Consume one queued test sample to check yielding after a slow callback.
        # @param args Unused compatibility argument accepted to match the existing callback,
        #   adapter or regression-fixture signature.
        # @return `(pending.pop(0), None) if pending else None`.
        def take_message(self,*args):return (pending.pop(0),None) if pending else None
    subscription=SimpleNamespace(handle=Handle(),msg_type=None,raw=False)
    ## @brief Record one consumed sample and introduce a known 5 ms processing delay.
    # @param value Value supplied to `seen.append`.
    def callback(value):
        seen.append(value);time.sleep(.005)
    assert drain_pending(subscription,callback,budget_s=.002)==1
    assert len(pending)==19
