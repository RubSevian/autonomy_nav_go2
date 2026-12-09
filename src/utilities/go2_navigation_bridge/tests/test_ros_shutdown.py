## @file test_ros_shutdown.py
# @brief Exercise offline regressions for ros shutdown.
import sys
import threading
import time
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from ros_shutdown import close_with_timeout

## @brief Group the ros shutdown regression cases and their isolated fixtures.
class CleanupTests(unittest.TestCase):
    ## @brief Verify clean failed and hung cleanup are distinct.
    def test_clean_failed_and_hung_cleanup_are_distinct(self):
        self.assertTrue(close_with_timeout(lambda:None,.1))
        ## @brief Raise a synthetic DDS cleanup error.
        # @throws RuntimeError Raised with `'DDS'`.
        def fail():raise RuntimeError('DDS')
        self.assertFalse(close_with_timeout(fail,.1))
        release=threading.Event();started=time.monotonic()
        try:
            self.assertFalse(close_with_timeout(release.wait,.03))
            self.assertLess(time.monotonic()-started,.3)
        finally:release.set()
