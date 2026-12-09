## @file navigation_recovery.py
# @brief Bounded recovery bookkeeping; no ROS, velocity publisher or motor owner.
"""Bounded recovery bookkeeping; no ROS, velocity publisher or motor owner."""
import math


## @brief Require consecutive distinct valid localization samples after invalidation.
class LocalizationRecovery:
    ## @brief Initialize consecutive fresh-localization recovery qualification.
    # @param required Positive number of consecutive fresh localization samples required for
    #   recovery.
    # @throws ValueError Raised with `'positive recovery sample count required'`.
    def __init__(self, required=5):
        if type(required) is not int or required<1:raise ValueError('positive recovery sample count required')
        self.required=required;self.good=0;self.last_stamp=0

    ## @brief Reset the consecutive-good-pair recovery counter.
    # @details Updates stored `good`.
    def invalidate(self):
        self.good=0

    ## @brief Count only distinct ordered valid localization samples toward recovery.
    # @param stamp_ns Timestamp/duration in nanoseconds; preserve the clock domain of the
    #   associated source/deadline.
    # @param valid Whether the supplied original evidence passed its producer validation.
    # @return Depending on the accepted/rejected branch: `False`, `self.ready`.
    # @details Updates stored `last_stamp`, `good`.
    def observe(self, stamp_ns, valid):
        if not valid or type(stamp_ns) is not int or stamp_ns<=0:
            self.invalidate();return False
        if stamp_ns<self.last_stamp:
            self.last_stamp=stamp_ns;self.invalidate();return False
        if stamp_ns==self.last_stamp:return self.ready
        self.last_stamp=stamp_ns;self.good=min(self.required,self.good+1)
        return self.ready

    ## @brief Report whether the configured number of good localization samples was reached.
    # @return Boolean result of `self.good >= self.required`.
    @property
    def ready(self):return self.good>=self.required


## @brief Bound path recovery for a single unchanged goal and its fresh authority.
class PathRecovery:
    ## @brief Initialize bounded path-recovery timing for the current goal identity.
    # @param timeout_s Maximum wait/age in seconds for this explicit operation.
    # @throws ValueError Raised with `'positive path recovery timeout required'`.
    def __init__(self, timeout_s=10.):
        if not math.isfinite(timeout_s) or timeout_s<=0:raise ValueError('positive path recovery timeout required')
        self.timeout_s=timeout_s;self.since=None;self.goal_key=None

    ## @brief Clear the current path-recovery episode and its bounded waiting deadline.
    # @details Updates stored `since`, `goal_key`.
    def reset(self):self.since=None;self.goal_key=None

    ## @brief Recover only the matching goal with fresh authority, localization and path evidence.
    # @param now Current comparison time in seconds, using the same clock domain as the tracked
    #   deadline.
    # @param goal_key Identity of the goal whose recovery/permission episode is being checked.
    # @param localization_valid Whether the current localization evidence is fresh and qualified.
    # @param authority_valid Whether current fresh locomotion/mission evidence authorizes this
    #   goal.
    # @param path_valid Whether the existing local path is fresh and belongs to the current goal.
    # @param path_source_time Original path observation time in host-monotonic seconds, or None if
    #   unavailable.
    # @return Depending on the accepted/rejected branch: `'INVALIDATE_GOAL'`, `'READY'`,
    #   `'WAITING_FOR_PATH'`, `'GOAL_UNREACHABLE'`, `'RECOVERED'`.
    # @details Updates stored `since`, `goal_key`.
    # @details Invokes `self.reset` on the owned/configured resources.
    def check(self, now, *, goal_key, localization_valid, authority_valid, path_valid, path_source_time):
        if not localization_valid or not authority_valid:
            self.reset();return 'INVALIDATE_GOAL'
        if self.goal_key is not None and self.goal_key!=goal_key:
            self.reset();return 'INVALIDATE_GOAL'
        if self.since is None:
            if path_valid:return 'READY'
            self.since=now;self.goal_key=goal_key
            return 'WAITING_FOR_PATH'
        if now-self.since>=self.timeout_s:return 'GOAL_UNREACHABLE'
        if path_valid and path_source_time is not None and path_source_time>=self.since:
            self.reset();return 'RECOVERED'
        return 'WAITING_FOR_PATH'
