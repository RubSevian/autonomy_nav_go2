## @file graph_snapshot.py
# @brief DDS discovery outside the control tick; stale snapshots fail closed.
"""DDS discovery outside the control tick; stale snapshots fail closed."""
import threading
import time

TOPICS = ('/go2/navigation/planner_heartbeat', '/navigation_active', '/go2/mission/health')

## @brief Own an asynchronous bounded publisher-query cache for passive graph evidence.
class GraphSnapshot:
    ## @brief Start the passive bounded publisher-discovery worker and snapshot mailbox.
    # @param query Callable that queries current publisher endpoints for one configured topic.
    # @param period Configured refresh interval in seconds.
    # @param clock Clock callable returning the comparison time used by this component.
    # @details Invokes `self.thread.start` on the owned/configured resources.
    def __init__(self, query, period, clock=time.monotonic, extra_topics=()):
        self.topics = TOPICS + extra_topics
        self.query, self.period, self.clock = query, period, clock
        self.snapshot = (None, {})
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, name='nav_graph', daemon=True)
        self.thread.start()

    ## @brief Refresh configured publisher ownership queries on the worker schedule.
    # @details Updates stored `snapshot`.
    def run(self):
        while not self.stop.is_set():
            started = self.clock()
            try:
                values = {topic: tuple(self.query(topic)) for topic in self.topics}
            except Exception:
                values = {}
            # Start time charges all query latency against freshness.
            self.snapshot = (started, values)
            self.stop.wait(self.period)

    ## @brief Read cached publisher information without blocking the caller on graph RPCs.
    # @param topic ROS topic name identifying the recorded/queried stream.
    # @return Depending on the accepted/rejected branch: `tuple()`, `values.get(...)`.
    def get(self, topic):
        stamp, values = self.snapshot
        if stamp is None or not 0 <= self.clock()-stamp <= min(.5, 2.5*self.period):
            return ()
        return values.get(topic, ())

    ## @brief Stop the passive graph-query worker and release its resources.
    # @throws RuntimeError Raised with `'DDS graph query did not stop; retain node until process
    #   exit'`.
    def close(self):
        self.stop.set()
        self.thread.join(timeout=1.)
        if self.thread.is_alive():
            raise RuntimeError('DDS graph query did not stop; retain node until process exit')
