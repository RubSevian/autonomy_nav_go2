#!/usr/bin/env python3
## @file go2_navigation_bridge.py
# @brief Readiness/cancel/velocity adapter. Never imports Unitree SDK or arm SDK.
"""Readiness/cancel/velocity adapter. Never imports Unitree SDK or arm SDK."""
import json
import math
import time
import uuid
import signal
from contextlib import nullcontext
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
import rclpy
from rclpy.node import Node
from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks
from rclpy.parameter import Parameter
from rclpy.exceptions import ParameterUninitializedException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped, PointStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String, Bool, Int8
from go2_navigation_interfaces.msg import NavigationReadiness
from std_srvs.srv import Trigger
from navigation_gate import NavigationGate
from navigation_recovery import PathRecovery
from diagnostic_msgs.msg import DiagnosticArray
from navigation_goal import GoalTracker
from mission_health import MissionHealth
from navigation_contract import valid_cloud_layout, locomotion_evidence, PathEvidence
from localization_pairing import LocalizationPairing, PairingConfig, PoseSample, PairLookupError, pose_errors
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time
from input_timing import InputTiming, timed_input
from localization_ingest import drain_pending
from graph_snapshot import GraphSnapshot

# Only suppress rclpy's implicit logging events, not message QoS/graph/age gates.
_PUB_EVENTS=PublisherEventCallbacks(use_default_callbacks=False)
_SUB_EVENTS=SubscriptionEventCallbacks(use_default_callbacks=False)

## @brief Extract the stamped odometry pose without replacing its source timestamp.
# @param msg Original stamped odometry message whose pose/frame identity is projected into the
#   pairing contract.
# @return Result of `PoseSample(msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec,
#   msg.header.frame_id, msg.child_frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))`.
def odom_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return PoseSample(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                      msg.header.frame_id, msg.child_frame_id,
                      (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


## @brief Extract the stamped TF translation/quaternion as a localization sample.
# @param msg Original stamped TF message whose translation/quaternion is projected into the pairing
#   contract.
# @return Result of `PoseSample(msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec,
#   msg.header.frame_id, msg.child_frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))`.
def transform_pose(msg):
    p, q = msg.transform.translation, msg.transform.rotation
    return PoseSample(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                      msg.header.frame_id, msg.child_frame_id,
                      (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


## @brief Feed the exact received TF revisions to localization pairing and the normal TF buffer.
class LocalizationBuffer(Buffer):
    """Capture actual dynamic revisions in the same callback that updates TF.

    No extra DDS subscription, queue, thread or interpolation-generated sample.
    Static transforms continue through Buffer.set_transform_static unchanged.
    """
    ## @brief Attach same-stamp localization pairing and input timing to the TF buffer.
    # @param pairing Existing same-stamp localization-pairing state receiving relevant TF samples.
    # @param input_timing Optional timing observer recording the original input receipt/source
    #   evidence.
    def __init__(self, pairing, input_timing=None):
        super().__init__()
        self.pairing = pairing
        self.input_timing=input_timing

    ## @brief Retain only the relevant localization TF revision before buffering it.
    # @param transform Original TF message passed both to revision pairing and the normal TF
    #   buffer.
    # @param authority TF publisher authority passed through the normal buffer API.
    def set_transform(self, transform, authority):
        relevant=transform.child_frame_id == 'aft_mapped' and transform.header.frame_id in ('map', 'camera_init')
        timing=(self.input_timing.callback('tf',transform)
                if relevant and self.input_timing is not None else nullcontext())
        with timing:
            super().set_transform(transform, authority)
            if relevant:self.pairing.observe_tf(transform_pose(transform))


## @brief Own passive navigation subscriptions and bounded command gating without owning locomotion
#   takeover.
class NavigationBridge(Node):
    ## @brief Validate immutable NAV settings and create gated navigation subscriptions, services
    #   and outputs.
    # @throws ValueError Raised with `'local_route is only for stack mode'`.
    # @throws ValueError Raised with `'far_route requires stack without local_route'`.
    # @throws ValueError Raised with `'Bridge periods/timeouts must be finite and positive'`.
    # @throws ValueError Raised with `'odometry_subscription_depth must be positive integer'`.
    def __init__(self):
        super().__init__('go2_navigation_bridge')
        self.input_timing=InputTiming(lambda:self.get_clock().now().nanoseconds)
        self.last_tick_started_ns=None
        from rcl_interfaces.msg import ParameterDescriptor
        immutable = ParameterDescriptor(read_only=True)
        ## @brief Declare an immutable typed NAV parameter and reject a missing configured value.
        # @param name Stable identifier used in configuration lookup or diagnostics.
        # @param kind Declared immutable ROS parameter type, used before YAML overrides are
        #   applied.
        # @return `self.get_parameter(name).value`.
        # @throws ValueError Raised with `'Missing configured NAV parameter: ' + name`.
        def param(name, kind=Parameter.Type.DOUBLE):
            # Jazzy validates the declared type BEFORE applying YAML overrides.
            # A type (without a default) keeps settings mandatory and immutable.
            self.declare_parameter(name, kind, descriptor=immutable)
            try:
                return self.get_parameter(name).value
            except ParameterUninitializedException as exc:
                raise ValueError('Missing configured NAV parameter: '+name) from exc
        mode = param('input_mode', Parameter.Type.STRING)
        self.local_route = param('local_route', Parameter.Type.BOOL)
        if mode == 'command_test' and self.local_route:
            raise ValueError('local_route is only for stack mode')
        self.far_route = param('far_route', Parameter.Type.BOOL)
        if self.far_route and (mode != 'stack' or self.local_route):
            raise ValueError('far_route requires stack without local_route')
        self.gate = NavigationGate(mode, param('command_timeout_s'), param('sensor_timeout_s'),
                                   tuple(param(key) for key in ('vx_limit','vy_limit','wz_limit')),
                                   recovery_samples=param('localization_recovery_samples', Parameter.Type.INTEGER) if mode=='stack' else None,
                                   tf_timeout=param('tf_timeout_s'), max_linear_speed=param('max_linear_speed'))
        self.path_recovery=PathRecovery(param('path_recovery_timeout_s'))
        self.path_recovery_state='READY'
        self.gate.clock_required = param('require_clock_alignment', Parameter.Type.BOOL)
        if self.gate.clock_required:
            self.create_subscription(String, param('time_status_topic', Parameter.Type.STRING), self.alignment_status, 1,event_callbacks=_SUB_EVENTS)
        self.far_status_timeout = param('far_status_timeout_s')
        self.goals = GoalTracker(param('goal_tolerance_m'), param('goal_dwell_s'),
            acceptable_m=param('goal_acceptable_m'),
            far_mode=self.far_route, wait_budget_s=param('goal_wait_budget_s'),
            progress_noise_bound_m=param('goal_progress_noise_bound_m'),
            progress_window_s=param('goal_progress_window_s'),
            progress_endpoint_s=param('goal_progress_endpoint_s'),
            progress_route_tolerance_m=param('goal_progress_route_tolerance_m'),
            progress_repeat_radius_m=param('goal_progress_repeat_radius_m'),
            progress_repeat_excursion_m=param('goal_progress_repeat_excursion_m'),
            progress_repeat_limit=param('goal_progress_repeat_limit', Parameter.Type.INTEGER),
            progress_route_timeout_s=self.far_status_timeout,
            settle_position_m=param('goal_settle_position_m'),settle_yaw_rad=param('goal_settle_yaw_rad'),settle_max_gap_s=self.gate.command_timeout)
        if self.far_route:self.path_recovery.timeout_s=self.goals.wait_budget_s
        self.stopped_observed=None
        self.tick_period = param('tick_period_s')
        self.status_period = param('status_period_s')
        self.tf_check_period = param('tf_check_period_s')
        self.graph_check_period = param('graph_check_period_s')
        self.cancel_timeout = param('cancel_timeout_s')
        self.cancel_retry = param('cancel_retry_s')
        if any(not math.isfinite(v) or v <= 0 for v in (self.tick_period, self.status_period, self.tf_check_period, self.graph_check_period, self.far_status_timeout, self.cancel_timeout, self.cancel_retry)):
            raise ValueError('Bridge periods/timeouts must be finite and positive')
        self.last_status_publish = 0.
        self.goal_tf_valid = False
        self.goal_after_ns = self.get_clock().now().nanoseconds
        self.path_after_ns = self.goal_after_ns
        self.command_after_ns=self.goal_after_ns
        self.far_cancel_pending = False
        self.far_cancel_future = None
        self.far_cancel_started = 0.
        self.far_cancel_retry_at = 0.
        self.far_cancel_client = self.create_client(Trigger, '/far_planner/cancel_goal') if self.far_route else None
        self.pairing = LocalizationPairing(PairingConfig(
            max_age_s=self.gate.tf_timeout,
            history_s=param('tf_pair_history_s'),
            max_samples=param('tf_pair_max_samples', Parameter.Type.INTEGER),
            position_tolerance_m=param('tf_pair_position_tolerance_m'),
            quaternion_tolerance=param('tf_pair_quaternion_tolerance')))
        self.session = uuid.uuid4().hex
        self.mission_health = MissionHealth(param('mission_health_timeout_s'))
        self.create_subscription(String, '/go2/mission/health', self.mission_observation, 1,event_callbacks=_SUB_EVENTS)
        self.active_hint = False
        self.local_enabled = False
        self.last_odom_frame = ''
        self.active_owner_gid = None
        self.active_owner_since_ns = 0
        self.active_session = ""
        self.active_observed_ns = 0
        self.last_graph_check = 0.
        self.last_tf_check = 0.
        self.tf_error = "not_observed"
        self.tf_buffer = LocalizationBuffer(self.pairing,self.input_timing)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1,event_callbacks=_PUB_EVENTS)
        self.ready_pub = self.create_publisher(String, '/go2/mission/readiness', 1,event_callbacks=_PUB_EVENTS)
        self.typed_ready_pub = self.create_publisher(NavigationReadiness, '/go2/mission/readiness_typed', 1,event_callbacks=_PUB_EVENTS)
        self.status_pub = self.create_publisher(String, '/go2/navigation/status', 1,event_callbacks=_PUB_EVENTS)
        self.active_pub = self.create_publisher(Bool, '/navigation_active', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),event_callbacks=_PUB_EVENTS) if self.local_route else None
        self.create_subscription(TwistStamped, '/navigation/cmd_vel', self.command, 1,event_callbacks=_SUB_EVENTS)
        self.create_subscription(String, '/go2/locomotion_status', self.locomotion, 1,event_callbacks=_SUB_EVENTS)
        odom_depth=param('odometry_subscription_depth', Parameter.Type.INTEGER)
        if type(odom_depth) is not int or odom_depth<1:raise ValueError('odometry_subscription_depth must be positive integer')
        self.odometry_subscription=self.create_subscription(Odometry, '/state_estimation', self.odom,
            QoSProfile(depth=odom_depth,reliability=ReliabilityPolicy.BEST_EFFORT),event_callbacks=_SUB_EVENTS)
        self.create_subscription(Imu, param('imu_topic', Parameter.Type.STRING), self.imu, qos_profile_sensor_data,event_callbacks=_SUB_EVENTS)
        self.create_subscription(PointCloud2, param('lidar_topic', Parameter.Type.STRING), self.cloud, qos_profile_sensor_data,event_callbacks=_SUB_EVENTS)
        self.path_evidence = None
        if self.local_route or self.far_route:
            from visibility_graph_msg.msg import LocalPlan, RouteWaypoint
            self.path_evidence = PathEvidence(param('path_timeout_s'), self.far_route,
                                              param('require_terrain_stamp', Parameter.Type.BOOL))
            self.create_subscription(LocalPlan, '/local_plan', self.local_plan, 5,
                                     event_callbacks=_SUB_EVENTS)
            if self.far_route:
                self.create_subscription(RouteWaypoint, '/far/route_waypoint', self.route_waypoint,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                    event_callbacks=_SUB_EVENTS)
        else:
            self.create_subscription(Path, '/path', self.path, 1, event_callbacks=_SUB_EVENTS)
        self.create_subscription(Int8, '/stop', self.stop, 1,event_callbacks=_SUB_EVENTS)
        if self.far_route:
            self.create_subscription(DiagnosticArray, '/far/planner_status', self.far_status, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),event_callbacks=_SUB_EVENTS)
        if not self.local_route:
            self.create_subscription(String, '/go2/navigation/planner_heartbeat', self.active, 1,event_callbacks=_SUB_EVENTS)
        self.room = None
        extra_topics = ()
        if self.declare_parameter('room_navigation', False, descriptor=immutable).value:
            if not self.far_route:
                raise ValueError('Room navigation requires FAR')
            from room_route import RoomRoute, TOPICS
            self.room = RoomRoute(self)
            extra_topics = TOPICS
        else:
            self.create_subscription(PointStamped, '/goal_point' if self.far_route else '/way_point', self.goal, 1,event_callbacks=_SUB_EVENTS)
        self.create_service(Trigger, '/go2/mission/cancel_navigation', self.cancel)
        self.create_service(Trigger, '/go2/mission/invalidate_navigation_goal', self.invalidate_goal)
        self.create_service(Trigger, '/go2/mission/resume_navigation', self.resume)
        self.gate.observe('stop', True, time.monotonic())
        self.graph_snapshot = GraphSnapshot(self.get_publishers_info_by_topic, self.graph_check_period, extra_topics=extra_topics)
        self.create_timer(self.tick_period, self.tick)
        self.get_logger().info('NAV request adapter mode=' + mode + '; no locomotion/Sport ownership')

    ## @brief Close passive graph resources before destroying this ROS node.
    # @return Result of `super().destroy_node()`.
    def destroy_node(self):
        self.graph_snapshot.close()
        return super().destroy_node()

    ## @brief Validate producer identity and observe one mission-health lease.
    # @param msg Original serialized mission-health message with publisher identity metadata.
    # @param info Unused compatibility argument accepted to match the existing callback, adapter or
    #   regression-fixture signature.
    # @details Updates stored `path_recovery_state`, `goal_after_ns`, `command_after_ns`.
    # @details Invokes `self.path_recovery.reset` on the owned/configured resources.
    def mission_observation(self, msg, info):
        now=time.monotonic_ns()
        previous_return = self.mission_health.return_request_ns
        self.mission_health.graph([x.endpoint_gid for x in self.graph_snapshot.get('/go2/mission/health')],now)
        # Jazzy's Python MessageInfo has no publisher GID; use unique endpoint,
        # post-discovery monotonic stamp and immutable session as the lease.
        self.mission_health.observe(msg.data, self.mission_health.gid or b'', now, self.session)
        if self.mission_health.return_request_ns != previous_return:
            # Revoke all outbound path/command evidence BEFORE acknowledging the return lease.
            self.gate.goal_received = False
            self.gate.clear_request()
            self.gate.health['path'] = None
            self.path_recovery.reset()
            self.path_recovery_state = 'READY'
            self.goal_after_ns = self.get_clock().now().nanoseconds
            self.command_after_ns = self.goal_after_ns

    ## @brief Measure the source header age against the ROS clock.
    # @param msg Original header-bearing ROS message whose age is compared against the node's ROS
    #   clock.
    # @return Depending on the accepted/rejected branch: `float(...)`,
    #   `(self.get_clock().now().nanoseconds - stamp.sec * 1000000000 - stamp.nanosec) /
    #   1000000000.0`.
    def header_age(self, msg):
        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1000000000 or (stamp.sec == 0 and stamp.nanosec == 0):
            return float('inf')
        return (self.get_clock().now().nanoseconds - stamp.sec * 1000000000 - stamp.nanosec) / 1e9

    ## @brief Observe sensor-clock mapping validity and its original status age.
    # @param msg Original serialized clock-alignment diagnostic message.
    def alignment_status(self, msg):
        now = time.monotonic_ns()
        try:
            data = json.loads(msg.data)
            stamp = data['snapshot_mono_ns']
            valid = (type(stamp) is int and data.get('variant') == 'bounded_common_v1'
                     and data.get('mapping_valid') is True and data.get('restart_required') is False)
            age = (now - stamp) / 1e9 if type(stamp) is int else float('inf')
            self.gate.observe_alignment(data.get('state'), valid, now / 1e9, age)
        except (ValueError, TypeError, KeyError):
            self.gate.observe_alignment('INVALID', False, now / 1e9)

    ## @brief Require a positive finite-age source header within the applicable TTL.
    # @param msg Original header-bearing request/sample whose source timestamp must be fresh and
    #   valid.
    # @param max_age_s Max age s in seconds.
    # @return Boolean result of `bool(msg.header.frame_id) and math.isfinite(age) and (0 <= age <=
    #   limit)`.
    def header_valid(self, msg, max_age_s=None):
        age = self.header_age(msg)
        limit = self.gate.sensor_timeout if max_age_s is None else max_age_s
        return bool(msg.header.frame_id) and math.isfinite(age) and 0 <= age <= limit

    ## @brief Admit a stamped local motion request through the unchanged command gates.
    # @param msg Original stamped vehicle-frame velocity request admitted through current NAV
    #   authority gates.
    def command(self, msg):
        if self.gate.mode == 'stack' and msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec <= max(self.goals.stamp_ns,self.command_after_ns):
            return
        self.gate.accept((msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z), self.header_age(msg), msg.header.frame_id, time.monotonic())

    ## @brief Decode one locomotion status for both readiness and stopped-command evidence.
    # @param msg Original serialized locomotion state used for both readiness and stopped-report
    #   evidence.
    def locomotion(self, msg):
        ready,self.stopped_observed=locomotion_evidence(msg.data,time.monotonic_ns(),self.gate.command_timeout)
        self.gate.locomotion(ready, time.monotonic())
        if self.goals.far_mode and self.stopped_observed is None:
            self.goals.inside_since=None;self.goals.settle_anchor=None

    ## @brief Record original odometry timing and retain the pose for exact TF pairing.
    # @param msg Original odometry message whose timestamp and pose revision are retained for
    #   pairing.
    # @details Updates stored `last_odom_frame`.
    # @details Invokes `self.pairing.clear` on the owned/configured resources.
    @timed_input('odom')
    def odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        # Odometry shares the TF pair deadline; the general sensor deadline
        # would clear a still-fresh 2 s pair on a delayed 1 s odometry packet.
        valid = self.header_valid(msg,self.gate.tf_timeout) and msg.header.frame_id in ('map','camera_init') and msg.child_frame_id == 'aft_mapped' and all(math.isfinite(x) for x in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) and .5 < sum(x*x for x in (q.x,q.y,q.z,q.w)) < 1.5
        self.last_odom_frame = msg.header.frame_id
        if valid:
            self.pairing.observe_odom(odom_pose(msg))
        else:
            self.pairing.clear('invalid_odometry')
            self.gate.observe_pair(0,False)
        self.gate.observe('odom', valid, time.monotonic(), self.header_age(msg))

    ## @brief Validate and record freshness of one original IMU message.
    # @param msg Original IMU message whose finite measurements and source-header age are
    #   validated.
    @timed_input('imu')
    def imu(self, msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        self.gate.observe('imu', self.header_valid(msg) and msg.header.frame_id == 'body' and all(math.isfinite(x) for x in (a.x,a.y,a.z,g.x,g.y,g.z)), time.monotonic(), self.header_age(msg))

    ## @brief Validate cloud layout/header evidence before refreshing the LiDAR gate.
    # @param msg Original PointCloud2 message whose layout and source-header age are validated.
    @timed_input('lidar')
    def cloud(self, msg):
        valid = self.header_valid(msg) and msg.header.frame_id == 'body' and valid_cloud_layout(msg)
        self.gate.observe('lidar', valid, time.monotonic(), self.header_age(msg))

    ## @brief Observe a fresh local path and retain its original request relationship.
    # @param msg Original local path message whose source time and current request relationship are
    #   retained.
    def path(self, msg):
        valid = (self.header_valid(msg) and msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec > max(self.goals.stamp_ns,getattr(self,'path_after_ns',0))) and msg.header.frame_id == 'vehicle' and len(msg.poses) > 1 and all(math.isfinite(v) for p in msg.poses for v in (p.pose.position.x,p.pose.position.y,p.pose.position.z))
        self.gate.observe('path', valid, time.monotonic(), self.header_age(msg))

    def local_plan(self, msg):
        age = self.path_evidence.consume_plan(
            msg, self.get_clock().now().nanoseconds, time.monotonic_ns(), self.goals.stamp_ns,
            self.path_after_ns, self.active_session, self.gate.sensor_timeout, self.last_odom_frame)
        self.gate.observe('path', math.isfinite(age), time.monotonic(), age)
        if not math.isfinite(age):
            self.gate.clear_request()

    def route_waypoint(self, msg):
        if self.path_evidence.update_route(msg, time.monotonic_ns()):
            self.gate.health['path'] = None
            self.gate.clear_request()
            self.command_after_ns = self.get_clock().now().nanoseconds

    ## @brief Admit a new stamped operator goal only after pending cancellation is clear.
    # @param msg Original operator PointStamped goal in its declared coordinate frame.
    # @details Updates stored `path_recovery_state`, `path_after_ns`.
    # @details Invokes `self.path_recovery.reset` on the owned/configured resources.
    def goal(self, msg):
        if getattr(self,'far_cancel_pending',False) or getattr(self,'far_cancel_future',None) is not None:
            return
        if self.mission_health.base_locked:
            self.get_logger().warn('Mission base lock latched; new goal rejected for this session')
            return
        if self.mission_health.return_request_ns:
            target = (msg.point.x, msg.point.y, msg.point.z)
            if (not self.mission_health.valid(time.monotonic_ns(), self.session)
                    or self.mission_health.return_target is None
                    or any(not math.isfinite(v) or abs(v-t)>1.e-6 for v,t in zip(target,self.mission_health.return_target))):
                self.gate.cancel()
                self.get_logger().warn('Return lease rejected an unrelated or unverified goal')
                return
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        valid = (not self.gate.cancelled and self.gate.localization_ready(time.monotonic()) and stamp > self.goal_after_ns and
                 self.header_valid(msg) and msg.header.frame_id == 'map' and
                 all(math.isfinite(v) for v in (msg.point.x, msg.point.y, msg.point.z)))
        if valid and self.goals.accept((msg.point.x,msg.point.y,msg.point.z), msg.header.frame_id, stamp, time.monotonic()):
            self.path_recovery.reset();self.path_recovery_state='READY'
            self.gate.clear_request()
            self.gate.health['path'] = None
            self.path_after_ns=stamp
            self.gate.goal()

    ## @brief Observe only matching current FAR goal/route diagnostics.
    # @param msg Original FAR diagnostic message whose original-goal identity and status revision
    #   must match.
    # @details Updates stored `validated_route_time`, `command_after_ns`.
    def far_status(self, msg):
        age = self.header_age(msg)
        if not self.goal_tf_valid or not self.gate.localization_ready(time.monotonic()) or not math.isfinite(age) or not 0 <= age <= self.far_status_timeout:
            return
        stamp = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        for status in msg.status:
            if status.name == 'far_planner':
                if self.goals.far_status({v.key:v.value for v in status.values}, stamp, time.monotonic()):
                    self.gate.goal_received = False
                    self.gate.clear_request()
                if self.goals.far_mode and self.goals.last_far_stamp==stamp and self.goals.far_reason=='ROUTE_COMMITTED':
                    self.validated_route_time=time.monotonic()-age
                if self.goals.paused:
                    self.gate.clear_request()
                    self.command_after_ns=self.get_clock().now().nanoseconds

    ## @brief Validate the current planner publisher and its monotonic active-state report.
    # @param msg Original planner heartbeat/active-state message from the current sole graph owner.
    # @details Updates stored `active_session`, `active_observed_ns`, `active_hint`.
    def active(self, msg):
        try:
            if len(msg.data) > 1024 or self.active_owner_gid is None:
                return
            data = json.loads(msg.data)
            observed = data['observed_ns']
            session = data['session_id']
            now_ns = time.monotonic_ns()
            if (type(observed) is not int or not isinstance(session,str) or not 0 < len(session) <= 128 or
                type(data['active']) is not bool or observed <= self.active_owner_since_ns or
                observed <= self.active_observed_ns or not 0 <= now_ns-observed <= self.gate.sensor_timeout * 1e9):
                return
            if self.active_session and session != self.active_session and now_ns-self.active_observed_ns <= self.gate.sensor_timeout * 1e9:
                self.gate.planner_active(False, time.monotonic())
                return
            self.active_session = session
            self.active_observed_ns = observed
            self.active_hint = data['active']
            if (self.far_route and not self.active_hint and self.gate.goal_received
                    and self.goals.state in ('REQUESTED','ACTIVE')
                    and observed/1e9>getattr(self,'validated_route_time',0.)):
                self.goals.advance(time.monotonic())
                self.goals.state='REPLANNING'
                self.gate.clear_request()
            self.gate.planner_active(self.active_hint, observed / 1e9)
        except (ValueError,KeyError,TypeError):
            self.gate.planner_active(False, time.monotonic())

    ## @brief Observe the external stop input without clearing cancellation implicitly.
    # @param msg Original external stop-state message applied without implicitly clearing
    #   cancellation.
    def stop(self, msg):
        self.gate.observe('stop', msg.data == 0, time.monotonic())

    ## @brief Revoke the old goal after localization loss and require a new operator goal.
    # @param request Unused compatibility argument accepted to match the existing callback, adapter
    #   or regression-fixture signature.
    # @param response Service response object populated with acceptance and reason details.
    # @return `response`.
    # @details Updates stored `goal_after_ns`, `path_recovery_state`.
    # @details Invokes `self.path_recovery.reset` on the owned/configured resources.
    def invalidate_goal(self, request, response):
        # Soft localization/status loss revokes the old goal, not the explicit
        # X/operator cancel latch. Recovery still requires a new stamped goal.
        self.gate.invalidate_goal()
        self.gate.goal_invalidated=False
        self.goals.finish('LOCALIZATION_LOST',time.monotonic())
        self.goal_after_ns=self.get_clock().now().nanoseconds
        self.path_recovery.reset();self.path_recovery_state='INVALIDATE_GOAL'
        self.tick()
        response.success=True
        response.message='old goal revoked; waiting for localization recovery and a new operator goal'
        return response

    ## @brief Latch cancellation, revoke velocity and request bounded FAR cleanup.
    # @param request Unused compatibility argument accepted to match the existing callback, adapter
    #   or regression-fixture signature.
    # @param response Service response object populated with acceptance and reason details.
    # @return `response`.
    # @details Updates stored `local_enabled`, `far_cancel_pending`, `far_cancel_retry_at`.
    def cancel(self, request, response):
        self.gate.cancel()
        self.goals.finish('CANCELLED', time.monotonic())
        self.local_enabled = False
        if self.far_route:
            self.far_cancel_pending = True
            self.far_cancel_retry_at = 0.
        self.tick()
        response.success = True
        response.message = 'velocity revoked; cancel latched; resume requires a new request/path'
        return response

    ## @brief Clear an acknowledged cancellation and wait for a new goal/request.
    # @param request Unused compatibility argument accepted to match the existing callback, adapter
    #   or regression-fixture signature.
    # @param response Service response object populated with acceptance and reason details.
    # @return Depending on the accepted/rejected branch: `response`.
    # @details Updates stored `goal_after_ns`, `local_enabled`.
    # @details Invokes `self.goals.reset` on the owned/configured resources.
    def resume(self, request, response):
        if self.far_cancel_pending or self.far_cancel_future is not None:
            response.success = False
            response.message = 'FAR goal cancellation not acknowledged; velocity remains revoked'
            return response
        self.gate.resume()
        self.goals.reset()
        self.goal_after_ns = self.get_clock().now().nanoseconds
        self.local_enabled = True
        response.success = True
        response.message = 'cancel cleared; external stop retained; waiting for a new goal/path/request in stack mode'
        return response

    ## @brief Service one bounded in-flight FAR cancellation RPC with retry timing.
    # @param now Current comparison time in seconds, using the same clock domain as the tracked
    #   deadline.
    # @details Updates stored `far_cancel_pending`, `far_cancel_future`, `far_cancel_retry_at`,
    #   `far_cancel_started`.
    def cancel_far_tick(self, now):
        # One bounded in-flight RPC, serviced outside the leg process.
        if self.far_cancel_future is not None:
            future = self.far_cancel_future
            if future.done():
                try:
                    self.far_cancel_pending = not future.result().success
                except Exception:
                    self.far_cancel_pending = True
                self.far_cancel_future = None
                self.far_cancel_retry_at = now + self.cancel_retry
            elif now - self.far_cancel_started > self.cancel_timeout:
                self.far_cancel_client.remove_pending_request(future)
                self.far_cancel_future = None
                self.far_cancel_retry_at = now + self.cancel_retry
            return
        if not self.far_cancel_pending or now < self.far_cancel_retry_at:
            return
        self.far_cancel_retry_at = now + self.cancel_retry
        if self.far_cancel_client.service_is_ready():
            self.far_cancel_future = self.far_cancel_client.call_async(Trigger.Request())
            self.far_cancel_started = now

    ## @brief Validate the available TF revision, then resolve the same-time chain.
    # @param odom Original odometry pose sample passed to the same-time vehicle resolver.
    # @param received_tf Exact original TF pose revision paired with the selected odometry stamp.
    # @return `vehicle`.
    # @throws PairLookupError Raised with `'tf_buffer_revision_mismatch'`.
    # @throws PairLookupError Raised with `'tf_chain_unavailable'`.
    def resolve_vehicle(self, odom, received_tf):
        """Validate the available TF revision, then resolve the same-time chain."""
        stamp = Time(nanoseconds=odom.stamp_ns)
        try:
            buffered = transform_pose(self.tf_buffer.lookup_transform(odom.frame, odom.child, stamp))
            pe, qe = pose_errors(buffered, received_tf)
            odom_pe, odom_qe = pose_errors(buffered, odom)
            config = self.pairing.config
            if (buffered.stamp_ns != odom.stamp_ns or pe >= config.position_tolerance_m or
                    qe >= config.quaternion_tolerance or odom_pe >= config.position_tolerance_m or
                    odom_qe >= config.quaternion_tolerance):
                raise PairLookupError('tf_buffer_revision_mismatch')
            vehicle = transform_pose(self.tf_buffer.lookup_transform('map', 'vehicle', stamp))
        except TransformException as error:
            raise PairLookupError('tf_chain_unavailable', str(error)) from error
        return vehicle

    ## @brief Recheck current localization/authority and publish only the gated motion envelope.
    # @details Updates stored `tick_gap_s`, `last_tick_started_ns`, `localization_batch`,
    #   `goal_tf_valid`, `last_tf_check`, `pairing_work_s`.
    # @details Invokes `self.active_pub.publish`, `self.path_recovery.reset`,
    #   `self.typed_ready_pub.publish`, `self.ready_pub.publish`, `self.cmd_pub.publish` on the
    #   owned/configured resources.
    def tick(self):
        room = getattr(self, 'room', None)
        tick_started_ns=time.monotonic_ns()
        self.tick_gap_s=(tick_started_ns-(self.last_tick_started_ns or tick_started_ns))/1e9
        self.last_tick_started_ns=tick_started_ns
        now = time.monotonic()
        if self.gate.mode == 'stack' and now - self.last_tf_check >= self.tf_check_period:
            # The executor may choose a timer ahead of queued subscription work.
            # Drain bounded batches of BOTH streams; retain exact original stamps.
            self.localization_batch=dict(odom=drain_pending(self.odometry_subscription,self.odom),
                tf=drain_pending(self.tf_listener.tf_sub,self.tf_listener.callback))
            now=time.monotonic()
            self.goal_tf_valid = False
            self.last_tf_check = now
            pairing_started_ns=time.monotonic_ns()
            pair = self.pairing.select(self.get_clock().now().nanoseconds, self.resolve_vehicle)
            self.pairing_work_s=(time.monotonic_ns()-pairing_started_ns)/1e9
            # Charge every tick against the ORIGINAL measurement time, including
            # fallback and ticks between TF checks. Reuse cannot renew freshness.
            tf_age = ((self.get_clock().now().nanoseconds - pair.odom.stamp_ns) / 1e9
                      if pair else float('inf'))
            valid = pair is not None and 0 <= tf_age <= self.gate.tf_timeout
            self.tf_error = "" if valid else (self.pairing.reason or 'pair_expired')
            self.gate.observe('tf', valid, time.monotonic(), tf_age if valid else 0.)
            pair_healthy=(valid and self.gate.clock_ready(now) and all(
                self.gate.fresh(now,self.gate.health.get(name),self.gate.tf_timeout if name=='odom' else self.gate.sensor_timeout) for name in ('lidar','imu','odom')))
            self.gate.observe_pair(pair.odom.stamp_ns if pair else 0,pair_healthy)
            self.goal_tf_valid = valid
            if not valid:
                self.goals.inside_since = None
                self.goals.settle_anchor = None
                self.goals.reset_progress()
            if valid:
                x, y, _ = pair.vehicle.position
                qx,qy,qz,qw=pair.vehicle.quaternion
                yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
                if room and room.yaw is not None:
                    room.error = math.remainder(room.yaw-yaw, 2*math.pi)
                stopped=self.stopped_observed
                if stopped is not None and not 0<=now-stopped<=self.gate.command_timeout:stopped=None
                was_finished=self.goals.state=='SUCCEEDED'
                self.goals.position(x, y, now, allow_local_completion=(self.local_route or self.far_route)
                    and self.gate.locomotion_ready and self.gate.localization_ready(now)
                    and (not self.far_route or tf_age<=self.gate.command_timeout),
                    stamp_ns=pair.odom.stamp_ns,measurement_time=now-tf_age,yaw=yaw,stopped_time=stopped)
                self.goals.observe_progress(x,y,yaw,pair.odom.stamp_ns,now-tf_age,now,
                    self.gate.output(now) if self.gate.enabled(now) and self.goal_tf_valid
                    and not self.mission_health.base_locked and self.path_recovery_state!='WAITING_FOR_PATH'
                    and pair.odom.stamp_ns>self.command_after_ns else None)
                if self.goals.state == 'SUCCEEDED':
                    self.gate.goal_received = False
                    self.gate.clear_request()
                    if self.far_route and not was_finished:
                        self.far_cancel_pending=True;self.far_cancel_retry_at=0.
        # The matching search runs at tf_check_period_s, but expiry is checked
        # at every envelope tick. No extra grace period until the next search.
        selected = self.pairing.selected
        if self.gate.mode == 'stack' and selected is not None:
            age = (self.get_clock().now().nanoseconds-selected.odom.stamp_ns)/1e9
            if not 0 <= age <= self.gate.tf_timeout:
                self.tf_error = 'pair_expired' if age > 0 else 'pair_in_future'
                self.goal_tf_valid = False
                self.goals.inside_since = None
                self.goals.settle_anchor = None
                self.goals.reset_progress()
                self.gate.observe('tf', False, time.monotonic())
        self.goals.advance(now)
        if self.goals.state=='CONTINUATION_NOT_FOUND' and self.gate.goal_received:
            self.gate.goal_received=False;self.gate.clear_request()
            if self.far_route:self.far_cancel_pending=True;self.far_cancel_retry_at=0.
        self.cancel_far_tick(now)
        if self.local_route:
            self.active_hint = self.local_enabled and not self.gate.cancelled and self.gate.goal_received and self.gate.localization_ready(now)
            self.active_pub.publish(Bool(data=self.active_hint))
            self.gate.planner_active(self.active_hint, now)
        elif self.gate.mode == 'stack':
            # Read and expire the cached graph on every tick.
            owners = self.graph_snapshot.get('/go2/navigation/planner_heartbeat')
            intents = self.graph_snapshot.get('/navigation_active')
            same_owner = len(owners) == len(intents) == 1 and (owners[0].node_name, owners[0].node_namespace) == (intents[0].node_name, intents[0].node_namespace)
            gid = bytes(owners[0].endpoint_gid) if same_owner else None
            if gid != self.active_owner_gid:
                self.active_hint = False
                self.active_owner_since_ns = time.monotonic_ns()
                self.active_session = ''
                self.active_observed_ns = 0
                self.gate.planner_active(False, now)
            self.active_owner_gid = gid
            self.last_graph_check = now
            if self.active_owner_gid is None:
                self.gate.planner_active(False, now)
        self.mission_health.graph([x.endpoint_gid for x in self.graph_snapshot.get('/go2/mission/health')], time.monotonic_ns())
        now = time.monotonic()  # graph/TF work must not renew an aged request
        if self.path_evidence and (
                not self.path_evidence.route_fresh(time.monotonic_ns(), self.gate.sensor_timeout)
                or not self.gate.fresh(now, self.gate.health.get('path'), self.path_evidence.timeout)):
            self.gate.health['path'] = None
            self.gate.clear_request()
        if self.active_hint and self.gate.goal_received:
            self.goals.active()
        localization_valid=self.gate.localization_ready(now)
        if room:
            room.update(localization_valid and self.goal_tf_valid, self.graph_snapshot)
            localization_valid = localization_valid and bool(room.epoch)
        if self.gate.goal_invalidated:
            self.gate.goal_invalidated=False
            self.goals.finish('LOCALIZATION_LOST',now)
            self.goal_after_ns=self.get_clock().now().nanoseconds
            self.path_recovery.reset();self.path_recovery_state='INVALIDATE_GOAL'
        if self.gate.goal_received and self.goals.state in ('REQUESTED','ACTIVE'):
            path_valid=(self.gate.active and self.gate.fresh(now,self.gate.active_received,self.gate.sensor_timeout)
                        and self.gate.fresh(now,self.gate.health.get('path'),self.gate.sensor_timeout))
            self.path_recovery_state=self.path_recovery.check(now,
                goal_key=(self.session,self.goals.revision,self.goals.stamp_ns),localization_valid=localization_valid,
                authority_valid=self.gate.locomotion_ready and self.gate.fresh(now,self.gate.locomotion_received,self.gate.sensor_timeout),
                path_valid=path_valid,path_source_time=self.gate.health.get('path'))
            if self.path_recovery_state in ('WAITING_FOR_PATH','RECOVERED'):
                self.command_after_ns=self.get_clock().now().nanoseconds
                self.gate.clear_request() # A newly checked route needs a NEW velocity request.
            if self.path_recovery_state=='GOAL_UNREACHABLE':
                self.goals.continuation_exhausted('GOAL_UNREACHABLE',now)
                self.gate.goal_received=self.goals.paused;self.gate.clear_request()
            elif self.path_recovery_state=='INVALIDATE_GOAL':
                self.goals.finish('AUTHORITY_LOST',now);self.gate.goal_received=False;self.gate.clear_request()
        if self.far_route:
            self.goals.path_waiting=(self.path_recovery_state=='WAITING_FOR_PATH' and self.goals.state in ('REQUESTED','ACTIVE'))
        if self.goals.paused and self.gate.goal_received and not (
                self.gate.locomotion_ready and self.gate.fresh(now,self.gate.locomotion_received,self.gate.sensor_timeout)):
            self.goals.finish('AUTHORITY_LOST',now)
            self.gate.goal_received=False;self.gate.clear_request()
        if self.far_route and self.goals.stamp_ns>0 and self.goals.state in (
                'SUCCEEDED','CONTINUATION_NOT_FOUND','ARRIVAL_NOT_CONFIRMED','REPEATED_ATTEMPT','PROGRESS_HISTORY_EXHAUSTED','AUTHORITY_LOST','LOCALIZATION_LOST','GOAL_UNREACHABLE','CANCELLED'):
            self.gate.goal_received=False;self.gate.clear_request()
            key=(self.goals.revision,self.goals.stamp_ns)
            if getattr(self,'far_cancelled_goal_key',None)!=key:
                self.far_cancelled_goal_key=key
                self.far_cancel_pending=True;self.far_cancel_retry_at=0.
        value = self.gate.output(now)
        enabled = self.gate.enabled(now)
        if self.goals.paused:
            self.path_recovery.reset();self.path_recovery_state='READY'
            self.gate.health['path']=None
            self.path_after_ns=self.get_clock().now().nanoseconds
        if self.path_recovery_state=='WAITING_FOR_PATH' or self.goals.paused:
            value,enabled=(0.,0.,0.),False
            self.gate.clear_request()
            self.command_after_ns=self.get_clock().now().nanoseconds
            if self.goals.paused:self.gate.block_reason=self.goals.state.lower()
        if self.mission_health.base_locked:
            value, enabled = (0.,0.,0.), False
        if self.mission_health.return_request_ns and not self.mission_health.valid(time.monotonic_ns(), self.session):
            self.gate.cancel()
            self.mission_health.base_locked = True
            value, enabled = (0.,0.,0.), False
        age = (now - self.gate.request_received + self.gate.request_header_age) if value != (0.,0.,0.) else 0.
        observed_ns=time.monotonic_ns()
        envelope=dict(observed_ns=observed_ns, session_id=self.session, navigation_ready=localization_valid if room else self.gate.localization_ready(now), perception_ready=self.mission_health.valid(observed_ns, self.session), command_enabled=enabled, command=list(value), command_age_s=age)
        self.typed_ready_pub.publish(NavigationReadiness(**envelope))
        ready = String(data=json.dumps(envelope))
        self.ready_pub.publish(ready)
        msg = TwistStamped()
        msg.header.frame_id = 'vehicle'
        # Preserve request age rather than re-stamping an old nonzero command.
        msg.header.stamp = Time(nanoseconds=max(0, self.get_clock().now().nanoseconds - int(age * 1e9))).to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = value
        self.cmd_pub.publish(msg)
        if now - self.last_status_publish < self.status_period:
            return
        self.last_status_publish = now
        self.status_pub.publish(String(data=json.dumps(dict(local_plan=dict(self.path_evidence.results) if self.path_evidence else None, localization_batch=getattr(self,'localization_batch',{}), input_timing=self.input_timing.snapshot(), callback_timing=dict(tick_gap_s=self.tick_gap_s,pre_status_work_s=(time.monotonic_ns()-tick_started_ns)/1e9,pairing_work_s=getattr(self,'pairing_work_s',None)), observed_ns=time.monotonic_ns(), goal=self.goals.snapshot(now), session_id=self.session, input_mode=self.gate.mode, navigation_ready=localization_valid if room else self.gate.localization_ready(now), **(dict(room=room.status()) if room else {}), localization_recovery_good=self.gate.recovery.good if self.gate.recovery else None, path_recovery=self.path_recovery_state, path_recovery_since=self.path_recovery.since, command_enabled=enabled, cancel_latched=self.gate.cancelled, far_cancel_pending=self.far_cancel_pending or self.far_cancel_future is not None, new_goal_required=self.gate.mode=="stack" and not self.gate.goal_received, block_reason=self.gate.block_reason, tf_error=self.tf_error, tf_pair=self.pairing.snapshot(self.get_clock().now().nanoseconds), health_ages={name: None if stamp is None else now-stamp for name,stamp in self.gate.health.items()}, odom_frame=self.last_odom_frame, requested_command=list(self.gate.request_unscaled), command_scale=self.gate.request_scale, command=list(value), base_locked=self.mission_health.base_locked, return_request_ns=self.mission_health.return_request_ns))))

## @brief Spin the gated navigation bridge with explicit signal handling and bounded passive DDS
#   cleanup.
def main():
    import os, sys
    from ros_shutdown import close_with_timeout
    stopping=False
    # Stop spin in the Python thread before destroying DDS handles. The default
    # deferred ROS signal handler can invalidate them during take_message().
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    ## @brief Mark shutdown requested and interrupt the ROS spin loop.
    # @param unused Unused compatibility argument accepted to match the existing callback, adapter
    #   or regression-fixture signature.
    def interrupt(*unused):
        nonlocal stopping
        stopping=True
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = None
    try:
        node = NavigationBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        # A launch SIGINT can reach the child both through the terminal group
        # and forwarding. Do not interrupt resource destruction a second time.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        ## @brief Destroy the bridge node and request ROS context shutdown.
        def cleanup():
            if node is not None:node.destroy_node()
            rclpy.try_shutdown()
        clean=close_with_timeout(cleanup)
        if not clean:
            print('NAV DDS cleanup timed out or failed',file=sys.stderr,flush=True)
            os._exit(70)
        if stopping:
            sys.stdout.flush();sys.stderr.flush();os._exit(0)

if __name__ == '__main__':
    main()
