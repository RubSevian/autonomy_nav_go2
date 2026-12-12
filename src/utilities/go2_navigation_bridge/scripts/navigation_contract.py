## @file navigation_contract.py
# @brief Navigation wire contracts; full point processing belongs to Point-LIO.
"""Navigation wire contracts; full point processing belongs to Point-LIO."""
import yaml
import math
from collections import Counter


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return 0
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class PathEvidence:
    """Validate a local decision against independently received route authority."""

    def __init__(self, timeout, far, terrain):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Invalid path_timeout_s')
        self.timeout, self.far, self.terrain = timeout, far, terrain
        self.route = None
        self.observed_ns = 0
        self.last_stamp = self.last_revision = 0
        self.results = Counter()

    @staticmethod
    def key(route):
        if not route.active:
            return None
        p = route.waypoint.point
        goal = stamp_ns(route.goal_stamp)
        if (route.session_id and route.goal_revision and route.waypoint_revision
                and 0 < goal <= stamp_ns(route.waypoint.header.stamp)
                and route.waypoint.header.frame_id == 'map' and all(map(math.isfinite, (p.x,p.y,p.z)))):
            return (route.session_id, goal, route.goal_revision, route.waypoint_revision, p.x, p.y)
        return None

    def update_route(self, route, now_ns):
        if not self.observed_ns < route.observed_ns <= now_ns:
            return False
        self.observed_ns = route.observed_ns
        key = self.key(route)
        if key == self.route:
            return False
        self.route = key
        self.last_revision = 0
        return True

    def route_fresh(self, steady_ns, timeout):
        return not self.far or (self.route is not None and
                                0 <= steady_ns - self.observed_ns <= timeout * 1e9)

    def consume_plan(self, plan, now_ns, steady_ns, goal_ns, after_ns, session, route_timeout,
                     odom_frame):
        """Return the age of the oldest input or infinity. Never queue a rejected plan."""
        def finish(reason, age=math.inf):
            self.results[reason] += 1
            return age

        path, msg = plan.path, plan.constraint
        stamp = stamp_ns(path.header.stamp)
        if stamp <= max(self.last_stamp, goal_ns, after_ns) or stamp > now_ns:
            return finish('invalid_time')
        self.last_stamp = stamp
        if (stamp != stamp_ns(msg.header.stamp) or path.header.frame_id != 'vehicle'
                or msg.header.frame_id != 'vehicle' or not msg.path_revision):
            return finish('invalid_header')
        if self.far and (not self.route_fresh(steady_ns, route_timeout)
                         or not msg.route.observed_ns
                         or not 0 <= steady_ns - msg.route.observed_ns <= route_timeout * 1e9
                         or self.route[:2] != (session, goal_ns) or self.key(msg.route) != self.route):
            return finish('route_inactive_or_changed')
        if msg.path_revision <= self.last_revision:
            return finish('old_revision')
        self.last_revision = msg.path_revision
        if len(path.poses) <= 1:
            return finish('stop')
        source = msg.source_pose
        q = source.pose.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if (source.header.frame_id != odom_frame or odom_frame not in ('map', 'camera_init')
                or not math.isfinite(norm) or norm < 1.e-12
                or not all(math.isfinite(v) for p in (source, *path.poses)
                           for v in (p.pose.position.x, p.pose.position.y, p.pose.position.z))):
            return finish('invalid_geometry')
        age = self.input_age(msg, stamp, now_ns)
        return finish('accepted' if math.isfinite(age) else 'stale_input', age)

    def input_age(self, msg, stamp, now_ns):
        source = stamp_ns(msg.source_pose.header.stamp)
        terrain = stamp_ns(msg.terrain_stamp) if self.terrain else source
        if not (0 < source <= stamp and 0 < terrain <= stamp):
            return math.inf
        age = (now_ns - min(source, terrain)) / 1e9
        return age if age <= self.timeout else math.inf

# Same safe YAML constructors/resolvers, backed by libyaml when available.
# The full diagnostic payload is parsed at 10Hz; pure-Python SafeLoader was
# a measured hot path even though readiness uses only these five fields.
_SAFE_LOADER = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)


## @brief Decode the existing R3 wire contract without changing readiness gates.
# @param payload Serialized locomotion status decoded to qualify readiness and stopped-report
#   evidence.
# @return Depending on the accepted/rejected branch: `False`, `_locomotion_ready(...)`.
def locomotion_ready(payload):
    """Decode the existing R3 wire contract without changing readiness gates."""
    try:
        status = yaml.load(payload, Loader=_SAFE_LOADER)
    except yaml.YAMLError:
        return False
    return _locomotion_ready(status)


## @brief Require active navigation authority, an enabled output and an unlatched locomotion fault
#   state.
# @param status Recorded status rows or mapping used to reconstruct mission evidence.
# @return True only for active NAV command authority with enabled output and no latched fault;
#   False for missing/invalid status fields.
def _locomotion_ready(status):
    try:
        return (status['state'] == 'ACTIVE' and
                status['phase'] in ('RL_ZERO', 'RL_ACTIVE') and
                status['output_enabled'] and not status['fault_latched'] and
                status['command_source'] == 'NAVIGATION')
    except (KeyError, TypeError):
        return False


## @brief Validate the exact float32 XYZ/intensity/time point layout consumed by the configured
#   LiDAR handler.
# @param msg Original PointCloud2 with the configured XYZ/intensity/time float32 record layout.
# @return True for the exact bounded float32 XYZ/intensity/time layout accepted by the configured
#   LiDAR handler; False for any incompatible shape or field record.
def valid_cloud_layout(msg):
    sizes = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
    fields = {field.name: field for field in msg.fields}
    if len(fields) != len(msg.fields):
        return False
    # The configured Unitree (lidar_type=5) handler reads float32 `time`.
    # Accepting an Ouster-style `t` would admit a cloud Point-LIO cannot deskew.
    if not {'x', 'y', 'z', 'intensity', 'time'}.issubset(fields):
        return False
    if msg.width <= 0 or msg.height <= 0 or msg.point_step <= 0:
        return False
    if msg.row_step < msg.width * msg.point_step or len(msg.data) != msg.row_step * msg.height:
        return False
    for field in fields.values():
        size = sizes.get(field.datatype, 0)
        if not size or field.count <= 0 or field.offset < 0 or field.offset + size * field.count > msg.point_step:
            return False
    return all(fields[name].datatype == 7 and fields[name].count == 1 for name in ('x', 'y', 'z', 'intensity', 'time'))


## @brief Measured-pose settling additionally requires a fresh R3 zero-command report.
# @param payload Serialized locomotion status decoded to qualify readiness and stopped-report
#   evidence.
# @param now_ns Current comparison timestamp in nanoseconds, in the same clock domain as the
#   checked stamp.
# @param timeout_s Maximum wait/age in seconds for this explicit operation.
# @return Result of `_locomotion_stopped(status, now_ns, timeout_s)`. Returns None on the no-value
#   branch.
def locomotion_stopped(payload, now_ns, timeout_s):
    """Measured-pose settling additionally requires a fresh R3 zero-command report."""
    try:
        status=yaml.load(payload,Loader=_SAFE_LOADER)
    except yaml.YAMLError:
        return None
    return _locomotion_stopped(status, now_ns, timeout_s)


## @brief Extract a fresh active NAV zero-command report as host-monotonic seconds, rejecting
#   invalid evidence.
# @param status Recorded status rows or mapping used to reconstruct mission evidence.
# @param now_ns Current comparison timestamp in nanoseconds, in the same clock domain as the
#   checked stamp.
# @param timeout_s Maximum wait/age in seconds for this explicit operation.
# @return Original host-monotonic observation time in seconds of a fresh active NAV zero-command
#   report, or None if the evidence is invalid.
def _locomotion_stopped(status, now_ns, timeout_s):
    try:
        stamp=status['observed_ns'];command=status['motion_command']
        if (type(stamp) is int and 0<=now_ns-stamp<=timeout_s*1e9 and
            status['state']=='ACTIVE' and status['phase']=='RL_ZERO' and
            status['command_source']=='NAVIGATION' and status['output_enabled'] is True and
            status['fault_latched'] is False and len(command)==3 and
            all(type(v) in (int,float) and math.isfinite(v) and abs(v)<=1e-6 for v in command)):
            return stamp/1e9
    except (KeyError,TypeError):pass
    return None


## @brief One decode per received status; both original gates use that same sample.
# @param payload Serialized locomotion status decoded to qualify readiness and stopped-report
#   evidence.
# @param now_ns Current comparison timestamp in nanoseconds, in the same clock domain as the
#   checked stamp.
# @param timeout_s Maximum wait/age in seconds for this explicit operation.
# @return Depending on the accepted/rejected branch: `tuple(False, None)`,
#   `tuple(_locomotion_ready(status), _locomotion_stopped(status, now_ns, timeout_s))`.
def locomotion_evidence(payload, now_ns, timeout_s):
    """One decode per received status; both original gates use that same sample."""
    try:
        status = yaml.load(payload, Loader=_SAFE_LOADER)
    except yaml.YAMLError:
        return False, None
    return _locomotion_ready(status), _locomotion_stopped(status, now_ns, timeout_s)
