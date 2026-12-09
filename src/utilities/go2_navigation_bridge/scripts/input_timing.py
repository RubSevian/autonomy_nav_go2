## @file input_timing.py
# @brief Local callback timings only; no freshness decisions or clock correction.
"""Local callback timings only; no freshness decisions or clock correction."""
from contextlib import contextmanager
from functools import wraps
import time


## @brief Keep original source/receipt clock diagnostics for each observed input stream.
class InputTiming:
    ## @brief Retain ROS and host-monotonic clock providers and initialize per-stream timing
    #   evidence.
    # @param ros_ns Callable/current ROS-clock timestamp provider in nanoseconds.
    # @param mono_ns Callable host-monotonic timestamp provider returning nanoseconds.
    def __init__(self, ros_ns, mono_ns=time.monotonic_ns):
        self.ros_ns=ros_ns;self.mono_ns=mono_ns;self.streams={}

    ## @brief Record callback receipt, source-header age and gap diagnostics for one stream.
    # @param name Stable identifier used in configuration lookup or diagnostics.
    # @param message Original header-bearing subscription message whose receipt gap and ROS-clock
    #   source age are measured.
    # @return Generator yielding `None`.
    @contextmanager
    def callback(self, name, message):
        start=self.mono_ns();wall=self.ros_ns()
        stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        row=self.streams.setdefault(name,dict(count=0,max_gap_s=0.,max_work_s=0.,
            max_header_age_s=0.,stamp_regressions=0))
        gap=(start-row.get('callback_start_ns',start))/1e9
        if stamp<row.get('header_ns',stamp):row['stamp_regressions']+=1
        row.update(count=row['count']+1,callback_start_ns=start,callback_start_ros_ns=wall,
                   header_ns=stamp,header_to_callback_s=(wall-stamp)/1e9,gap_s=gap,
                   max_gap_s=max(row['max_gap_s'],gap))
        row['max_header_age_s']=max(row['max_header_age_s'],row['header_to_callback_s'])
        try:yield
        finally:
            duration=(self.mono_ns()-start)/1e9
            row.update(work_s=duration,max_work_s=max(row['max_work_s'],duration))

    ## @brief Copy accumulated timing counters and current per-stream silence ages.
    # @return `{name: dict(row, silence_s=(now - row['callback_start_ns']) / 1000000000.0) for
    #   name, row in self.streams.items()}`.
    def snapshot(self):
        now=self.mono_ns()
        return {name:dict(row,silence_s=(now-row['callback_start_ns'])/1e9)
                for name,row in self.streams.items()}


## @brief Construct a timing decorator for one named subscription input.
# @param name Stable identifier used in configuration lookup or diagnostics.
# @return `decorate`.
def timed_input(name):
    ## @brief Wrap a subscription callback with stream-specific timing accounting.
    # @param function Original callback to decorate without changing its arguments or result.
    # @return `measured`.
    def decorate(function):
        ## @brief Measure the original callback invocation without changing its message.
        # @param message Original callback message forwarded unchanged through the timing wrapper.
        # @return Result of `function(self, message)`.
        @wraps(function)
        def measured(self, message):
            with self.input_timing.callback(name,message):
                return function(self,message)
        return measured
    return decorate
