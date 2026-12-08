"""Bounded, optional callback timing; never changes samples or clock decisions."""

from collections import deque
from pathlib import Path
import threading
import time


class RelayDiagnostics:
    """Single-executor counters with one scheduler read per summary period."""

    def __init__(self, period_s, mono=time.monotonic_ns, cpu=time.thread_time_ns):
        self.period_ns = round(period_s * 1e9)
        self.mono, self.cpu = mono, cpu
        self.started_ns = mono()
        self.last_summary_ns = self.started_ns
        self.cached = None
        self.previous_sched = None
        self.streams = {}

    def stream(self, name):
        if name not in self.streams:
            self.streams[name] = dict(
                count=0, interval_count=0, last_begin_ns=None, gap_max_ns=0,
                wall_ns=0, cpu_ns=0, wall_max_ns=0, errors=0,
                source_last_ns=None, source_gap_max_ns=0, source_regressions=0,
                source_repeats=0, buckets=deque(maxlen=8),
            )
        return self.streams[name]

    def wrap(self, name, callback):
        # Two required arguments accept rclpy's MessageInfo without assuming
        # that remote header clocks are aligned to local wall time.
        def measured(message, info):
            begin = self.mono()
            cpu_begin = self.cpu()
            s = self.stream(name)
            s['count'] += 1
            s['interval_count'] += 1
            previous = s['last_begin_ns']
            if previous is not None:
                s['gap_max_ns'] = max(s['gap_max_ns'], begin - previous)
            s['last_begin_ns'] = begin
            s['last_callback_realtime_ns'] = time.time_ns()
            s['last_rmw_source_timestamp'] = info.get('source_timestamp') if info else None
            s['last_rmw_received_timestamp'] = info.get('received_timestamp') if info else None
            second = begin // 1_000_000_000
            if not s['buckets'] or s['buckets'][-1]['mono_second'] != second:
                s['buckets'].append(dict(mono_second=second, count=0))
            s['buckets'][-1]['count'] += 1
            try:
                return callback(message)
            except BaseException:
                s['errors'] += 1
                raise
            finally:
                wall = self.mono() - begin
                s['wall_ns'] += wall
                s['cpu_ns'] += self.cpu() - cpu_begin
                s['wall_max_ns'] = max(s['wall_max_ns'], wall)
        return measured

    def observe_header(self, name, source_ns):
        s = self.stream(name)
        previous = s['source_last_ns']
        if previous is not None:
            delta = source_ns - previous
            s['source_gap_max_ns'] = max(s['source_gap_max_ns'], delta)
            s['source_regressions'] += delta < 0
            s['source_repeats'] += delta == 0
        s['source_last_ns'] = source_ns

    def snapshot(self):
        now = self.mono()
        if self.cached is not None and now - self.last_summary_ns < self.period_ns:
            return self.cached
        streams = {}
        for name, s in self.streams.items():
            streams[name] = {k: v for k, v in s.items() if k != 'buckets'}
            streams[name]['buckets'] = [dict(b) for b in s['buckets']]
            for key in ('interval_count', 'gap_max_ns', 'wall_ns', 'cpu_ns',
                        'wall_max_ns', 'source_gap_max_ns'):
                s[key] = 0
        scheduler = dict(available=False)
        try:
            values = tuple(int(v) for v in Path('/proc/thread-self/schedstat').read_text().split())
            scheduler = dict(available=True, tid=threading.get_native_id(),
                             runtime_ns=values[0], runqueue_wait_ns=values[1],
                             timeslices=values[2])
            if self.previous_sched is not None:
                scheduler['interval_runtime_ns'] = values[0] - self.previous_sched[0]
                scheduler['interval_runqueue_wait_ns'] = values[1] - self.previous_sched[1]
            self.previous_sched = values
        except (OSError, ValueError, IndexError):
            pass
        self.cached = dict(snapshot_mono_ns=now, interval_start_ns=self.last_summary_ns,
                           interval_end_ns=now, streams=streams, scheduler=scheduler)
        self.last_summary_ns = now
        return self.cached
