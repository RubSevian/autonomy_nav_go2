## @file navigation_gate.py
# @brief Velocity request gate; does not implement locomotion modes or robot commands.
"""Velocity request gate; does not implement locomotion modes or robot commands."""
import math
from navigation_recovery import LocalizationRecovery

ZERO = (0.0, 0.0, 0.0)

## @brief Hold freshness, cancellation and authority state used to admit or zero navigation output.
class NavigationGate:
    ## @brief Validate command/freshness limits and initialize cancellation, sensor and authority
    #   evidence.
    # @param mode Explicit control/calibration mode selected before the relevant operation.
    # @param command_timeout Maximum accepted command/stop-report age in seconds.
    # @param sensor_timeout Maximum accepted sensor/status age in seconds.
    # @param limits Positive absolute (vx, vy, wz) request limits in metres/second, metres/second
    #   and radians/second.
    # @param clock_required Whether a fresh valid sensor-clock alignment report is required for
    #   motion.
    # @param recovery_samples Optional number of consecutive fresh original localization samples
    #   required after recovery.
    # @param tf_timeout Maximum accepted paired-localization age in seconds; None uses the sensor
    #   timeout.
    # @param max_linear_speed Positive planar linear-speed norm limit in metres per second.
    # @throws ValueError Raised with `'mode must be stack or command_test'`.
    # @throws ValueError Raised with `'Timeouts must be finite and positive'`.
    # @throws ValueError Raised with `'Configured limits must be finite and positive'`.
    # @throws ValueError Raised with `'Configured linear speed must be finite and positive'`.
    # @throws ValueError Raised with `'invalid TF timeout'`.
    def __init__(self, mode='stack', command_timeout=.25, sensor_timeout=.5, limits=None, clock_required=False, recovery_samples=None, tf_timeout=None, max_linear_speed=None):
        if mode not in ('stack', 'command_test'):
            raise ValueError('mode must be stack or command_test')
        if not all(math.isfinite(x) and x > 0 for x in (command_timeout, sensor_timeout)):
            raise ValueError('Timeouts must be finite and positive')
        if limits is None or len(limits) != 3 or any(type(x) not in (int,float) or not math.isfinite(x) or x <= 0 for x in limits):
            raise ValueError('Configured limits must be finite and positive')
        self.limits = tuple(limits)
        self.max_linear_speed = max(limits[:2]) if max_linear_speed is None else max_linear_speed
        if type(self.max_linear_speed) not in (int,float) or not math.isfinite(self.max_linear_speed) or self.max_linear_speed<=0:
            raise ValueError('Configured linear speed must be finite and positive')
        self.mode = mode
        self.command_timeout = command_timeout
        self.sensor_timeout = sensor_timeout
        self.tf_timeout = sensor_timeout if tf_timeout is None else tf_timeout
        if not math.isfinite(self.tf_timeout) or not 0 < self.tf_timeout <= 2.0:
            raise ValueError("invalid TF timeout")
        self.health = {}
        self.cancelled = False
        self.request = ZERO
        self.request_unscaled = ZERO
        self.request_scale = 1.
        self.request_received = None
        self.request_header_age = 0.
        self.active = False
        self.active_received = None
        self.locomotion_ready = False
        self.locomotion_received = None
        self.goal_received = False
        self.block_reason = 'startup'
        self.clock_required = clock_required
        self.clock_valid = False
        self.clock_received = None
        self.clock_failed = False
        self.clock_seen_locked = False
        self.recovery=LocalizationRecovery(recovery_samples) if recovery_samples is not None else None
        self.localization_was_ready=False;self.goal_invalidated=False

    ## @brief Evaluate a nonnegative source age against an explicit timeout.
    # @param now Current host-monotonic time in seconds.
    # @param stamp Original host-monotonic evidence time in seconds, or None if unavailable.
    # @param ttl Maximum accepted age of the producer evidence in seconds.
    # @return Boolean result of `stamp is not None and 0 <= now - stamp <= ttl`.
    @staticmethod
    def fresh(now, stamp, ttl):
        return stamp is not None and 0 <= now - stamp <= ttl

    ## @brief Record a health input using its original measured age.
    # @param name Stable identifier used in configuration lookup or diagnostics.
    # @param valid Whether the supplied original evidence passed its producer validation.
    # @param now Current host-monotonic time in seconds.
    # @param header_age Age of the original request/sample header in seconds.
    def observe(self, name, valid, now, header_age=0.):
        valid = valid and math.isfinite(header_age) and header_age >= 0
        self.health[name] = now - header_age if valid else None
        if not valid:
            self.clear_request()

    ## @brief Record the validity of the common clock map and its original status age.
    # @param state Current measured/status snapshot supplied by the owning component.
    # @param valid Whether the supplied original evidence passed its producer validation.
    # @param now Current host-monotonic time in seconds.
    # @param header_age Age of the original request/sample header in seconds.
    # @details Updates stored `clock_valid`, `clock_received`, `clock_seen_locked`, `clock_failed`.
    def observe_alignment(self, state, valid, now, header_age=0.):
        valid = valid and state == 'LOCKED' and math.isfinite(header_age) and 0 <= header_age <= self.sensor_timeout
        self.clock_valid = bool(valid)
        self.clock_received = now - header_age if valid else None
        if valid:
            self.clock_seen_locked = True
        elif self.clock_seen_locked or state in ('DEGRADED', 'FAULT'):
            self.clock_failed = True
            self.cancel()  # immutable session failure, resume() cannot rearm it

    ## @brief Require the configured clock-alignment evidence to remain fresh and valid.
    # @param now Current host-monotonic time in seconds.
    # @return Depending on the accepted/rejected branch: `True`, `not self.clock_failed and
    #   self.clock_valid and self.fresh(now, self.clock_received, self.sensor_timeout)`.
    # @details Updates stored `clock_failed`.
    def clock_ready(self, now):
        if not self.clock_required:
            return True
        if self.clock_seen_locked and not self.fresh(now, self.clock_received, self.sensor_timeout):
            self.clock_failed = True
            self.cancel()
        return not self.clock_failed and self.clock_valid and self.fresh(now, self.clock_received, self.sensor_timeout)

    ## @brief Combine clock, sensor and paired-localization readiness checks.
    # @param now Current host-monotonic time in seconds.
    # @return Depending on the accepted/rejected branch: `False`, `ready`.
    # @details Updates stored `goal_invalidated`, `goal_received`, `localization_was_ready`.
    def localization_ready(self, now):
        healthy=self.clock_ready(now) and (self.mode == 'command_test' or all(
            self.fresh(now, self.health.get(name), self.tf_timeout if name in ('tf','odom') else self.sensor_timeout)
            for name in ('lidar', 'imu', 'odom', 'tf')))
        if not healthy:
            if self.recovery:self.recovery.invalidate()
            if self.localization_was_ready and self.goal_received:
                self.goal_invalidated=True;self.goal_received=False;self.health['path']=None;self.clear_request()
            return False
        ready=healthy and (self.recovery is None or self.recovery.ready)
        if ready:self.localization_was_ready=True
        return ready

    ## @brief Feed one original paired-localization stamp into recovery qualification.
    # @param stamp_ns Timestamp/duration in nanoseconds; preserve the clock domain of the
    #   associated source/deadline.
    # @param valid Whether the supplied original evidence passed its producer validation.
    # @return Depending on the accepted/rejected branch: `self.recovery.observe(...)`, `valid`.
    def observe_pair(self, stamp_ns, valid):
        if self.recovery:return self.recovery.observe(stamp_ns,valid)
        return valid

    ## @brief Mark a newly admitted goal while resetting its command relationship.
    # @details Updates stored `goal_received`.
    def goal(self):
        self.goal_received = True

    ## @brief Observe current planner intent with the producer timestamp.
    # @param active Current planner/operator active-state evidence.
    # @param now Current host-monotonic time in seconds.
    # @details Updates stored `active`, `active_received`.
    def planner_active(self, active, now):
        self.active = bool(active)
        self.active_received = now
        if not active:
            self.clear_request()

    ## @brief Observe current locomotion readiness without extending its lease.
    # @param ready Current readiness result from the corresponding producer.
    # @param now Current host-monotonic time in seconds.
    # @details Updates stored `locomotion_ready`, `locomotion_received`.
    def locomotion(self, ready, now):
        self.locomotion_ready = bool(ready)
        self.locomotion_received = now
        if not ready:
            self.clear_request()

    ## @brief Discard the cached velocity request without inventing a new sample.
    # @details Updates stored `request`, `request_unscaled`, `request_scale`, `request_received`.
    def clear_request(self):
        self.request = ZERO
        self.request_unscaled = ZERO
        self.request_scale = 1.
        self.request_received = None

    ## @brief Revoke the current goal while preserving explicit cancellation semantics.
    # @details Updates stored `goal_received`, `goal_invalidated`.
    def invalidate_goal(self):
        self.goal_received=False
        self.goal_invalidated=True
        self.health['path']=None
        self.clear_request()

    ## @brief Latch operator cancellation and revoke the pending motion request.
    # @details Updates stored `cancelled`, `goal_received`.
    def cancel(self):
        self.cancelled = True
        self.goal_received = False
        self.clear_request()

    ## @brief Clear the cancellation latch and wait for new goal/request evidence.
    # @details Updates stored `cancelled`, `goal_received`.
    def resume(self):
        self.cancelled = False
        self.goal_received = False
        self.health['path'] = None
        self.clear_request()  # never replay a pre-cancel command

    ## @brief Evaluate every current authority, freshness and request gate before output.
    # @param now Current host-monotonic time in seconds.
    # @return True if qualification succeeds; False if an explicit rejection branch is reached.
    # @details Updates stored `block_reason`.
    def enabled(self, now):
        if self.cancelled:
            self.block_reason = 'cancelled'
        elif not self.localization_ready(now):
            self.block_reason = 'localization_unavailable'
        elif not self.locomotion_ready or not self.fresh(now, self.locomotion_received, self.sensor_timeout):
            self.block_reason = 'locomotion_not_active'
        elif self.mode == 'stack' and not self.goal_received:
            self.block_reason = 'new_goal_required'
        elif self.mode == 'stack' and not (self.active and self.fresh(now, self.active_received, self.sensor_timeout)):
            self.block_reason = 'planner_inactive'
        elif self.mode == 'stack' and not self.fresh(now, self.health.get('path'), self.sensor_timeout):
            self.block_reason = 'path_unavailable'
        elif self.health.get('stop') is None:
            self.block_reason = 'planner_stop'
        else:
            self.block_reason = ''
            return True
        return False

    ## @brief Validate a finite bounded request in the expected frame and preserve its age.
    # @param value Requested planar (vx, vy, wz) components in metres/second, metres/second and
    #   radians/second.
    # @param header_age Age of the original request/sample header in seconds.
    # @param frame Coordinate-frame identifier used to qualify the request.
    # @param now Current host-monotonic time in seconds.
    # @return True if qualification succeeds; False if an explicit rejection branch is reached.
    # @details Updates stored `request_unscaled`, `request_scale`, `request`, `request_received`,
    #   `request_header_age`.
    def accept(self, value, header_age, frame, now):
        self.clear_request()
        if not self.enabled(now) or frame != 'vehicle' or not math.isfinite(header_age) or not 0 <= header_age <= self.command_timeout:
            return False
        if len(value) != 3 or not all(math.isfinite(x) for x in value):
            return False
        # Scale the entire planar twist: independent clipping changes direction,
        # and scaling translation alone changes curvature when yaw is nonzero.
        scale = min([1.] + [limit / abs(x) for x, limit in zip(value, self.limits) if x])
        linear_speed = math.hypot(*value[:2])
        if linear_speed > self.max_linear_speed:
            scale = min(scale, self.max_linear_speed / linear_speed)
        self.request_unscaled = value
        self.request_scale = scale
        self.request = tuple(max(-limit, min(limit, scale * x)) for x, limit in zip(value, self.limits))
        self.request_received = now
        self.request_header_age = header_age
        return True

    ## @brief Return the current clamped request or an all-zero command when any gate blocks.
    # @param now Current host-monotonic time in seconds.
    # @return Depending on the accepted/rejected branch: `ZERO`, `self.request`.
    def output(self, now):
        enabled = self.enabled(now)
        if not enabled:
            self.clear_request()
        if not enabled or not self.fresh(now, self.request_received, self.command_timeout - self.request_header_age):
            return ZERO
        return self.request
