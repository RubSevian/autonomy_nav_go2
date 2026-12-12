## @file navigation_goal.py
# @brief Bounded navigation request bookkeeping; no locomotion FSM or ROS dependency.
"""Bounded navigation request bookkeeping; no locomotion FSM or ROS dependency."""
import math
import json
from navigation_progress import RouteProgress


## @brief Track original-goal identity, bounded continuation and measured desired/acceptable
#   arrival.
class GoalTracker:
    ## @brief Validate desired/acceptable arrival bounds and initialize goal, route-progress and
    #   stopped-settling evidence.
    # @param tolerance Desired original-goal XY arrival radius in metres.
    # @param dwell_s Required measured stopped-arrival confirmation duration in seconds.
    # @param acceptable_m Maximum accepted original-goal XY distance in metres; None uses the
    #   desired tolerance.
    # @param far_mode Whether arrival/progress uses the FAR original-goal continuation contract.
    # @param wait_budget_s Bounded waiting/continuation budget in seconds for one goal episode.
    # @param progress_noise_bound_m Empirically qualified stationary-displacement bound in metres;
    #   zero leaves calibrated progress disabled.
    # @param progress_window_s Progress window s in seconds.
    # @param progress_endpoint_s Duration in seconds of each robust displacement endpoint window.
    # @param progress_route_tolerance_m Progress route tolerance m in metres in the operation
    #   declared coordinate frame.
    # @param progress_repeat_radius_m Progress repeat radius m in metres in the operation declared
    #   coordinate frame.
    # @param progress_repeat_excursion_m Progress repeat excursion m in metres in the operation
    #   declared coordinate frame.
    # @param progress_repeat_limit Maximum repeated no-progress checkpoints retained before
    #   rejecting the goal episode.
    # @param progress_route_timeout_s Progress route timeout s in seconds.
    # @param settle_position_m Maximum metric XY drift from the stopped-confirmation anchor.
    # @param settle_yaw_rad Maximum yaw drift in radians from the stopped-confirmation anchor.
    # @param settle_max_gap_s Maximum accepted measurement-time gap in seconds during arrival
    #   confirmation.
    # @details Invokes `self.reset` on the owned/configured resources.
    # @throws ValueError Raised with `'Goal tolerance and dwell must be finite and positive'`.
    # @throws ValueError Raised with `'Goal waiting/settling limits must be finite and positive'`.
    # @throws ValueError Raised with `'Invalid noise bound'`.
    # @throws ValueError Raised with `'Invalid repeat limit'`.
    # @throws ValueError Raised with `'Acceptable radius must cover desired accuracy'`.
    def __init__(self, tolerance=.25, dwell_s=.5, *, acceptable_m=None, far_mode=False, wait_budget_s=10., progress_noise_bound_m=0., progress_window_s=1., progress_endpoint_s=.15, progress_route_tolerance_m=.08, progress_repeat_radius_m=.2, progress_repeat_excursion_m=.6, progress_repeat_limit=3, progress_route_timeout_s=1.5, settle_position_m=.02, settle_yaw_rad=.05, settle_max_gap_s=.25):
        if any(not math.isfinite(v) or v <= 0 for v in (tolerance, dwell_s)):
            raise ValueError('Goal tolerance and dwell must be finite and positive')
        for v in (wait_budget_s, progress_route_timeout_s, settle_position_m, settle_yaw_rad, settle_max_gap_s):
            if type(v) not in (float,int) or not math.isfinite(v) or v<=0:
                raise ValueError('Goal waiting/settling limits must be finite and positive')
        if type(progress_noise_bound_m) not in (int,float) or not math.isfinite(progress_noise_bound_m) or progress_noise_bound_m<0:
            raise ValueError('Invalid noise bound')
        if type(progress_repeat_limit) is not int or not 2<=progress_repeat_limit<=20:
            raise ValueError('Invalid repeat limit')
        self.progress=RouteProgress(noise_bound_m=progress_noise_bound_m or None,
            window_s=progress_window_s,endpoint_s=progress_endpoint_s,route_tolerance_m=progress_route_tolerance_m,
            repeat_radius_m=progress_repeat_radius_m,repeat_excursion_m=progress_repeat_excursion_m,
            repeat_limit=int(progress_repeat_limit))
        self.progress_route_timeout_s=progress_route_timeout_s
        self.settle_max_gap_s=settle_max_gap_s
        self.last_measurement=None
        self.far_mode=far_mode
        self.wait_budget_s=wait_budget_s
        self.settle_position_m=settle_position_m
        self.settle_yaw_rad=settle_yaw_rad
        self.acceptable = tolerance if acceptable_m is None else acceptable_m
        if type(self.acceptable) not in (int,float) or not math.isfinite(self.acceptable) or self.acceptable<tolerance:
            raise ValueError('Acceptable radius must cover desired accuracy')
        self.tolerance = tolerance
        self.dwell_s = dwell_s
        self.revision = 0
        self.reset()

    ## @brief Clear goal identity, arrival evidence and bounded progress history.
    # @details Updates stored `limited_approach`, `approach_limit_reason`, `confirm_started`,
    #   `target`, `frame`, `stamp_ns`.
    # @details Invokes `self.progress.reset` on the owned/configured resources.
    def reset(self):
        self.progress.reset()
        self.limited_approach=False;self.approach_limit_reason='';self.confirm_started=None
        self.target = None
        self.frame = ''
        self.stamp_ns = 0
        self.started = None
        self.finished = None
        self.state = 'IDLE'
        self.error_xy = None
        self.inside_since = None
        self.far_reason = ''
        self.last_measurement=None
        self.wait_spent=0.
        self.wait_total=0.;self.progress_resets=0;self.path_waiting=False;self.reset_progress()
        self.wait_updated=None
        self.last_far_stamp=0
        self.last_pose_stamp=0
        self.settle_anchor=None
        self.hold_since=None
        self.adjusted=None
        self.correction_reason=''

    ## @brief Create a new original-goal episode while rejecting retransmitted identities.
    # @param target Target value/pose in the frame and model order declared by this operation.
    # @param frame Coordinate-frame identifier used to qualify the request.
    # @param stamp_ns Original ROS-clock goal header timestamp in nanoseconds; newer identities
    #   must increase it.
    # @param now Current host-monotonic time in seconds.
    # @return True when a new finite, newer original-goal identity is accepted; False for invalid,
    #   old or duplicate requests.
    # @details Updates stored `limited_approach`, `approach_limit_reason`, `confirm_started`,
    #   `revision`, `far_reason`, `last_measurement`.
    # @details Invokes `self.progress.reset` on the owned/configured resources.
    def accept(self, target, frame, stamp_ns, now):
        target = tuple(target)
        if len(target) != 3 or not all(math.isfinite(x) for x in target):
            return False
        if stamp_ns <= self.stamp_ns:
            return False
        # Retransmission must not reset a running or completed request.
        if target == self.target and frame == self.frame and self.state not in ('LOCALIZATION_LOST','GOAL_UNREACHABLE','AUTHORITY_LOST','CONTINUATION_NOT_FOUND','ARRIVAL_NOT_CONFIRMED','REPEATED_ATTEMPT','PROGRESS_HISTORY_EXHAUSTED'):
            return False
        self.progress.reset()
        self.limited_approach=False;self.approach_limit_reason='';self.confirm_started=None
        self.revision += 1
        self.target, self.frame, self.stamp_ns = target, frame, stamp_ns
        self.started, self.finished = now, None
        self.state, self.error_xy, self.inside_since = 'REQUESTED', None, None
        self.far_reason = ''
        self.last_measurement=None
        self.wait_total=0.;self.progress_resets=0;self.path_waiting=False;self.reset_progress()
        self.wait_spent=0.;self.wait_updated=now;self.last_far_stamp=0;self.last_pose_stamp=0
        self.settle_anchor=None;self.hold_since=None;self.adjusted=None;self.correction_reason=''
        return True

    ## @brief Promote an admitted requested goal to active route following.
    # @details Updates stored `state`.
    def active(self):
        if self.state == 'REQUESTED':
            self.state = 'ACTIVE'

    ## @brief Charge bounded waiting time and resolve exhausted continuation episodes.
    # @param now Current host-monotonic time in seconds.
    # @details Updates stored `wait_spent`, `wait_total`, `wait_updated`.
    def advance(self, now):
        waiting=self.paused or (self.path_waiting and self.state in ('REQUESTED','ACTIVE'))
        self.progress.stop(waiting)
        if self.progress.failure and not self.limited_approach and self.state in ('REQUESTED','ACTIVE','REPLANNING','ARRIVAL_CONFIRMING'):
            self.continuation_exhausted(self.progress.failure,now)
            return
        if self.wait_updated is not None and waiting:
            elapsed=max(0.,now-self.wait_updated)
            self.wait_spent += elapsed
            self.wait_total += elapsed
        self.wait_updated=now
        if self.limited_approach:
            if self.state=='ARRIVAL_CONFIRMING' and now-self.confirm_started>=self.wait_budget_s:
                self.finish('ARRIVAL_NOT_CONFIRMED',now)
        elif waiting and self.wait_spent >= self.wait_budget_s:
            # Budget exhaustion has the same fallback in every approach state.
            reason='ARRIVAL_NOT_CONFIRMED' if self.state=='ARRIVAL_CONFIRMING' else 'CONTINUATION_NOT_FOUND'
            self.continuation_exhausted(reason,now)

    ## @brief Request a new stopped-arrival confirmation in the declared acceptable region.
    # @param reason Explicit status/rejection reason retained in diagnostics.
    # @param now Current host-monotonic time in seconds.
    # @details Updates stored `limited_approach`, `approach_limit_reason`, `confirm_started`,
    #   `state`, `hold_since`, `inside_since`.
    def continuation_exhausted(self, reason, now):
        # This only requests a stop. Success still requires fresh pose/authority,
        # a new stopped acknowledgment and stable measured dwell inside the radius.
        if (not self.limited_approach and self.acceptable>self.tolerance and
                self.error_xy is not None and self.error_xy<=self.acceptable):
            self.limited_approach=True;self.approach_limit_reason=reason
            self.confirm_started=now;self.state='ARRIVAL_CONFIRMING';self.hold_since=now
            self.inside_since=None;self.settle_anchor=None;self.path_waiting=False
        else:self.finish(reason,now)

    ## @brief Read the radius active for desired or limited-approach confirmation.
    # @return `self.acceptable if self.limited_approach else self.tolerance`.
    @property
    def completion_tolerance(self):
        return self.acceptable if self.limited_approach else self.tolerance

    ## @brief Clear transient motion evidence while retaining this goal progress history.
    # @details Invokes `self.progress.motion.reset` on the owned/configured resources.
    def reset_progress(self):
        # A temporary localization/permission break clears motion evidence, not
        # the per-goal route and repetition history.
        self.progress.motion.reset()
        self.progress.last_allowed=False
        self.progress.last_route_sample=None

    ## @brief Credit only fresh displacement aligned with a validated current route.
    # @param x X coordinate in the function declared geometric frame.
    # @param y Y coordinate in the function declared geometric frame.
    # @param yaw Heading angle in radians in the associated map/vehicle frame.
    # @param stamp_ns Timestamp/duration in nanoseconds; preserve the clock domain of the
    #   associated source/deadline.
    # @param measurement_time Original pose measurement time in seconds, not the current callback
    #   receipt time.
    # @param now Current host-monotonic time in seconds.
    # @param motion Qualified planar (vx, vy, wz) command used to establish a genuine
    #   commanded-motion direction.
    # @return True if qualification succeeds; False if an explicit rejection branch is reached.
    # @details Updates stored `wait_spent`, `wait_updated`, `progress_resets`.
    def observe_progress(self,x,y,yaw,stamp_ns,measurement_time,now,motion):
        if not self.far_mode or self.state not in ('REQUESTED','ACTIVE','REPLANNING','ARRIVAL_CONFIRMING'):
            return False
        allowed=(self.state=='ACTIVE' and not self.path_waiting and motion is not None
                 and len(motion)==3 and all(math.isfinite(v) for v in motion)
                 and math.hypot(motion[0],motion[1])>1e-6)
        # A stale route cannot earn waiting credit even if localization is fresh.
        if self.progress.route_stamp<=0 or stamp_ns-self.progress.route_stamp>self.progress_route_timeout_s*1e9:
            allowed=False
        direction=None
        if allowed:
            direction=(math.cos(yaw)*motion[0]-math.sin(yaw)*motion[1],
                       math.sin(yaw)*motion[0]+math.cos(yaw)*motion[1])
        fresh=self.progress.observe(x,y,stamp_ns,now-measurement_time,allowed,direction)
        if self.progress.failure and not self.limited_approach:
            self.continuation_exhausted(self.progress.failure,now);return False
        if fresh and self.wait_spent>0:
            self.wait_spent=0.;self.wait_updated=now;self.progress_resets+=1
            return True
        return False

    ## @brief Report whether replanning or arrival confirmation currently forbids motion.
    # @return Boolean result of `self.state in ('REPLANNING', 'ARRIVAL_CONFIRMING')`.
    @property
    def paused(self):
        return self.state in ('REPLANNING','ARRIVAL_CONFIRMING')

    ## @brief Update original-goal distance and evaluate measured arrival evidence.
    # @param x X coordinate in the function declared geometric frame.
    # @param y Y coordinate in the function declared geometric frame.
    # @param now Current host-monotonic time in seconds.
    # @param allow_local_completion Whether qualified local arrival may complete the current
    #   original goal.
    # @param stamp_ns Timestamp/duration in nanoseconds; preserve the clock domain of the
    #   associated source/deadline.
    # @param measurement_time Original pose measurement time in seconds, not the current callback
    #   receipt time.
    # @param yaw Heading angle in radians in the associated map/vehicle frame.
    # @param stopped_time Timestamp in seconds of a qualified zero-command report; None means no
    #   such evidence.
    # @details Updates stored `inside_since`, `settle_anchor`, `error_xy`.
    def position(self, x, y, now, allow_local_completion=False, *, stamp_ns=0,
                 measurement_time=None, yaw=0., stopped_time=None):
        if self.target is None or not all(math.isfinite(v) for v in (x, y)):
            self.inside_since=None;self.settle_anchor=None
            return
        self.error_xy = math.hypot(x-self.target[0], y-self.target[1])
        if self.far_mode:
            self._far_position(x,y,yaw,now,stamp_ns,measurement_time,allow_local_completion,stopped_time)
            return
        if self.state not in ('REQUESTED', 'ACTIVE'):
            return
        if not allow_local_completion:
            self.inside_since = None
            return
        if self.error_xy <= self.tolerance:
            if self.inside_since is None:
                self.inside_since = now
            if allow_local_completion and now-self.inside_since >= self.dwell_s:
                self.finish('SUCCEEDED', now)
        else:
            self.inside_since = None

    ## @brief Require original-goal inclusion, new stopped evidence and fresh measured dwell.
    # @param x X coordinate in the function declared geometric frame.
    # @param y Y coordinate in the function declared geometric frame.
    # @param yaw Heading angle in radians in the associated map/vehicle frame.
    # @param now Current host-monotonic time in seconds.
    # @param stamp_ns Timestamp/duration in nanoseconds; preserve the clock domain of the
    #   associated source/deadline.
    # @param measurement_time Original pose measurement time in seconds, not the current callback
    #   receipt time.
    # @param allowed Whether current fresh authority permits qualification of this sample.
    # @param stopped_time Timestamp in seconds of a qualified zero-command report; None means no
    #   such evidence.
    # @details Updates stored `inside_since`, `settle_anchor`, `state`, `hold_since`,
    #   `last_pose_stamp`, `last_measurement`.
    def _far_position(self,x,y,yaw,now,stamp_ns,measurement_time,allowed,stopped_time):
        self.advance(now)
        if self.state not in ('REQUESTED','ACTIVE','REPLANNING','ARRIVAL_CONFIRMING'):
            return
        if not allowed or not math.isfinite(yaw) or type(stamp_ns) is not int or stamp_ns<=0:
            self.inside_since=None;self.settle_anchor=None
            return
        if stamp_ns<=self.last_pose_stamp:
            # Point-LIO may revise a pose at the same measurement stamp. A
            # duplicate cannot advance dwell, but a changed pose must break it.
            anchor=self.settle_anchor
            changed=(self.error_xy>self.completion_tolerance or stamp_ns<self.last_pose_stamp or
                (anchor is not None and (math.hypot(x-anchor[0],y-anchor[1])>self.settle_position_m or
                abs(math.atan2(math.sin(yaw-anchor[2]),math.cos(yaw-anchor[2])))>self.settle_yaw_rad)))
            if changed:
                self.inside_since=None;self.settle_anchor=None
                if self.error_xy>self.completion_tolerance and self.state=='ARRIVAL_CONFIRMING':
                    if self.limited_approach:
                        self.finish('CONTINUATION_NOT_FOUND',now);return
                    self.state='REPLANNING';self.hold_since=None
            return
        self.last_pose_stamp=stamp_ns
        measured=now if measurement_time is None else measurement_time
        if not math.isfinite(measured) or measured>now:
            self.inside_since=None;self.settle_anchor=None
            return
        if self.last_measurement is None or not 0<measured-self.last_measurement<=self.settle_max_gap_s:
            self.inside_since=None;self.settle_anchor=None
        self.last_measurement=measured
        if self.error_xy>self.completion_tolerance:
            if self.limited_approach:
                self.finish('CONTINUATION_NOT_FOUND',now);return
            self.inside_since=None;self.settle_anchor=None
            if self.state=='ARRIVAL_CONFIRMING':
                self.state='REPLANNING';self.hold_since=None
            return
        if self.state!='ARRIVAL_CONFIRMING':
            self.state='ARRIVAL_CONFIRMING';self.hold_since=now
            self.inside_since=None;self.settle_anchor=None
        if stopped_time is None or not self.hold_since<=stopped_time<=now:
            self.inside_since=None;self.settle_anchor=None
            return
        anchor=self.settle_anchor
        moved=(anchor is None or self.inside_since is None or math.hypot(x-anchor[0],y-anchor[1])>self.settle_position_m
               or abs(math.atan2(math.sin(yaw-anchor[2]),math.cos(yaw-anchor[2])))>self.settle_yaw_rad)
        if moved:
            self.settle_anchor=(x,y,yaw);self.inside_since=measured
        elif measured-self.inside_since>=self.dwell_s:
            self.finish('SUCCEEDED',now)

    ## @brief Accept only ordered FAR diagnostics matching the original goal identity.
    # @param values Matching FAR status key/value fields including original-goal identity, reason
    #   and route evidence.
    # @param stamp_ns Timestamp/duration in nanoseconds; preserve the clock domain of the
    #   associated source/deadline.
    # @param now Current host-monotonic time in seconds.
    # @return True if qualification succeeds; False if an explicit rejection branch is reached.
    # @details Updates stored `last_far_stamp`, `far_reason`, `correction_reason`, `adjusted`,
    #   `state`.
    # @throws ValueError Raised with `'Wrong route frame'`.
    # @throws ValueError Raised with `'Route too large'`.
    def far_status(self, values, stamp_ns, now):
        self.advance(now)
        if self.target is None or stamp_ns < self.stamp_ns or (self.far_mode and stamp_ns<=self.last_far_stamp) or self.state not in ('REQUESTED','ACTIVE','REPLANNING','ARRIVAL_CONFIRMING'):
            return False
        try:
            original = tuple(float(values['goal_original_'+axis]) for axis in 'xyz')
            if any(not math.isfinite(x) for x in original) or any(abs(x-y) > 1e-4 for x,y in zip(original,self.target)):
                return False
            if self.far_mode and int(values.get('goal_stamp_ns',0))!=self.stamp_ns:
                return False
        except (KeyError, ValueError, TypeError):
            return False
        self.last_far_stamp=stamp_ns
        if self.far_mode and values.get('navigation_active')=='true':
            try:
                if values.get('committed_route_frame')!='map':raise ValueError('Wrong route frame')
                raw=values.get('committed_route_xy','')
                if len(raw)>32768:raise ValueError('Route too large')
                route=json.loads(raw)
                self.progress.set_route(route,stamp_ns)
            except (ValueError,TypeError):self.progress.invalidate_route('INVALID_ROUTE')
        self.far_reason = values.get('reason_code', '')
        self.correction_reason=values.get('goal_correction_reason','')
        if self.far_reason in ('NO_FREE_CELL', 'NO_SAFE_REPROJECTION', 'START_OR_GOAL_INVALID',
                               'START_OR_GRAPH_UNAVAILABLE'):
            self.adjusted = None
        else:
            try:
                adjusted=[float(values['goal_current_'+a]) for a in 'xyz']
                if all(math.isfinite(v) for v in adjusted):self.adjusted=adjusted
            except (KeyError,ValueError,TypeError):pass
        if self.far_mode:
            if self.far_reason in ('GOAL_REACHED','REQUESTED_GOAL_HOLD'):
                if self.state!='ARRIVAL_CONFIRMING':
                    self.state='REPLANNING' # Only measured original-goal arrival starts confirmation.
            elif self.far_reason in ('ADJUSTED_GOAL_OUTSIDE_TOLERANCE','ADJUSTED_GOAL_WAIT',
                    'CORRECTION_REJECTED','CORRECTION_UNSTABLE','START_OR_GOAL_INVALID','START_OR_GRAPH_UNAVAILABLE',
                    'NO_FREE_CELL','NO_SAFE_REPROJECTION') or values.get('state')=='REPLANNING_STOP':
                if self.state!='ARRIVAL_CONFIRMING':self.state='REPLANNING'
            elif self.far_reason=='ROUTE_COMMITTED' and self.state!='ARRIVAL_CONFIRMING':
                self.state='ACTIVE'
            return False
        if self.far_reason == 'GOAL_REACHED':
            if self.error_xy is not None and self.error_xy <= self.tolerance:
                self.finish('SUCCEEDED', now)
                return True
        elif self.far_reason == 'ADJUSTED_GOAL_OUTSIDE_TOLERANCE':
            self.finish('STOPPED_ADJUSTED', now)
            return True
        return False

    ## @brief Latch a terminal goal outcome and clear transient path/motion evidence.
    # @param state Current measured/status snapshot supplied by the owning component.
    # @param now Current host-monotonic time in seconds.
    # @details Updates stored `path_waiting`.
    def finish(self, state, now):
        self.state, self.finished = state, now
        self.path_waiting=False;self.reset_progress()

    ## @brief Describe original-goal distance, quality, waiting budget and progress evidence.
    # @param now Current host-monotonic time in seconds.
    # @return Mapping containing `revision`, `stamp_ns`, `state`, `frame`, `requested`,
    #   `error_xy_m`, `tolerance_m`, `desired_tolerance_m`, `acceptable_tolerance_m`,
    #   `approach_limit_reason`, `completion_quality`, `elapsed_s`, `far_reason`, `adjusted`,
    #   `correction_reason`, `wait_spent_s`, `wait_budget_s`, `wait_total_s`, `waiting_for_path`,
    #   `progress_reset_count`, `progress`, `arrival_confirmed`.
    def snapshot(self, now):
        return dict(revision=self.revision, stamp_ns=self.stamp_ns, state=self.state, frame=self.frame,
                    requested=list(self.target) if self.target else None,
                    error_xy_m=self.error_xy, tolerance_m=self.completion_tolerance,
                    desired_tolerance_m=self.tolerance, acceptable_tolerance_m=self.acceptable,
                    approach_limit_reason=self.approach_limit_reason,
                    completion_quality=('ACCEPTABLE' if self.limited_approach else 'DESIRED') if self.state=='SUCCEEDED' else None,
                    elapsed_s=None if self.started is None else (self.finished or now)-self.started,
                    far_reason=self.far_reason, adjusted=self.adjusted, correction_reason=self.correction_reason,
                    wait_spent_s=self.wait_spent, wait_budget_s=self.wait_budget_s,
                    wait_total_s=self.wait_total, waiting_for_path=self.path_waiting, progress_reset_count=self.progress_resets,
                    progress=self.progress.snapshot(),
                    arrival_confirmed=self.state=='SUCCEEDED')
