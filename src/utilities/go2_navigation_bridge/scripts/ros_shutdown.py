## @file ros_shutdown.py
# @brief Bounded DDS cleanup for subscriber-only recording processes, never actuators.
"""Bounded DDS cleanup for subscriber-only recording processes, never actuators."""
import threading


## @brief Run passive ROS cleanup in a daemon and report success only if it finishes within the
#   timeout.
# @param close Passive cleanup callable executed within the bounded shutdown wait.
# @param timeout_s Maximum wait/age in seconds for this explicit operation.
# @return True only when cleanup completes successfully within the timeout; False for failed or
#   still-running cleanup.
# @details Invokes `worker.start` on the owned/configured resources.
def close_with_timeout(close, timeout_s=5.):
    outcome=[]
    ## @brief Execute the explicitly configured worker/tool loop.
    def run():
        try:close();outcome.append(True)
        except Exception:outcome.append(False)
    worker=threading.Thread(target=run,daemon=True,name='passive-dds-cleanup')
    worker.start();worker.join(timeout_s)
    return bool(outcome and outcome[0] and not worker.is_alive())
