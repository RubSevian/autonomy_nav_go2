"""Replay only calibrated LiDAR + IMU from a SQLite ROS bag on isolated DDS.

Use a separately sourced v3 build. Never replay commands, odometry or TF.
Only the explicitly selected planning binaries below are allowed to run.
"""
import argparse
from collections import Counter
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
import rclpy
from rclpy.serialization import deserialize_message
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Empty
from visibility_graph_msg.msg import LocalPathConstraint, LocalPlan, RouteWaypoint

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from navigation_contract import PathEvidence, stamp_ns
from navigation_profile import load_profile
STREAMS = {'/utlidar/transformed_cloud': PointCloud2, '/utlidar/transformed_raw_imu': Imu}
COMMAND = '/offline_replay/follower'
TEST_TERRAIN = '/offline_replay/terrain'
NS = 1_000_000_000


class SplitEvidence(PathEvidence):
    """Previous single-slot pair matcher, retained only for an A/B control."""

    def __init__(self, timeout):
        super().__init__(timeout, True, True)
        self.reset()

    def reset(self):
        self.path_stamp = 0
        self.constraint = None

    def update_route(self, route, now_ns):
        if super().update_route(route, now_ns):
            self.reset()
            return True
        return False

    def consume(self, now_ns, goal_ns, after_ns, session):
        # Split-topic control for comparing old recordings in the replay tool.
        msg = self.constraint
        stamp = self.path_stamp
        if not stamp or msg is None or stamp != stamp_ns(msg.header.stamp):
            return None
        self.reset()
        if (stamp <= max(goal_ns, after_ns) or stamp > now_ns or not msg.path_revision
                or msg.header.frame_id != 'vehicle'):
            return math.inf
        if self.far and (not self.route or self.route[:2] != (session, goal_ns)
                         or self.key(msg.route) != self.route):
            return math.inf
        return self.input_age(msg, stamp, now_ns)


def ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def load_records(path, seconds):
    # Read only these streams, ordered by receive time, with original inter-stream skew.
    with sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True) as db:
        cursor = db.execute(
            'SELECT name, timestamp, data FROM messages JOIN topics ON topics.id=topic_id '
            'WHERE name IN (?, ?, ?) ORDER BY timestamp, messages.id',
            (*STREAMS, '/state_estimation'))
        records, reference = [], []
        start = None
        for topic, t, data in cursor:
            if start is None:
                start = t
            if t - start > seconds * NS:
                break
            if topic == '/state_estimation':
                odom = deserialize_message(data, Odometry)
                p = odom.pose.pose.position
                reference.append((ns(odom.header.stamp), p.x, p.y, p.z))
            else:
                records.append((t - start, topic, data))
    if {r[1] for r in records} != set(STREAMS):
        raise ValueError('Both transformed sensor streams are required')
    return start, records, sorted(reference)


def launch_actions(tmp):
    # Resolve the actual launch parameters/remaps, without executing the launch.
    spec = importlib.util.spec_from_file_location('offline_stack', ROOT / 'launch/real_navigation.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.get_package_share_directory = lambda key: (
        str(ROOT) if key == 'go2_navigation_bridge' else get_package_share_directory(key))
    module.Node = lambda **kwargs: kwargs
    calibration = tmp / 'unused.yaml'
    # Launch validation only. The sensor transform node is excluded from replay.
    calibration.write_text(yaml.safe_dump(dict.fromkeys(
        'acc_bias_x acc_bias_y acc_bias_z ang_bias_x ang_bias_y ang_bias_z ang_z2x_proj ang_z2y_proj'.split(), 0.)))
    context = LaunchContext()
    context.launch_configurations.update(stage='far', observe_only='true', sensor_offset_x='',
        sensor_offset_y='', calibration_path=str(calibration),
        profile_path=str(ROOT / 'config/real_navigation.yaml'))
    return module._stack(context)


def specifications(tmp, args):
    allowed = {('point_lio_unilidar', 'pointlio_mapping'), ('far_planner', 'far_planner'),
               ('terrain_analysis', 'terrainAnalysis'), ('terrain_analysis_ext', 'terrainAnalysisExt'),
               ('local_planner', 'localPlanner'), ('local_planner', 'pathFollower')}
    for action in launch_actions(tmp):
        package, exe = action['package'], action['executable']
        if (package, exe) == ('tf2_ros', 'static_transform_publisher'):
            yield action['name'], [str(Path(get_package_prefix(package)) / 'lib' / package / exe),
                                   *action['arguments']]
            continue
        if (package, exe) not in allowed:
            continue
        allowed.remove((package, exe))
        params = action['parameters'][0]
        remaps = dict(action.get('remappings', []))
        if exe == 'pathFollower':
            if (params['sendSportCommand'] or params['is_real_robot'] or not params['requireFarRoute']
                    or not params['useLocalPlan']):
                raise ValueError('Unexpected follower profile')
            remaps['/cmd_vel'] = COMMAND
        if exe == 'pointlio_mapping' and (params['runtime_pos_log_enable'] or params['pcd_save.pcd_save_en']):
            raise ValueError('Point-LIO file output must be disabled')
        if exe == 'localPlanner' and args.stale_terrain:
            remaps['/terrain_map'] = TEST_TERRAIN
        if exe == 'far_planner' and args.legacy_inputs:
            remaps.update({'/terrain_local_cloud': '/registered_scan', '/scan_cloud': '/terrain_map'})
        config = tmp / (exe + '.yaml')
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        command = [str(Path(get_package_prefix(package)) / 'lib' / package / exe),
                   '--ros-args', '-r', '__node:=' + action['name'], '--params-file', str(config)]
        for source, target in remaps.items():
            command.extend(['-r', source + ':=' + target])
        yield exe, command
    if allowed:
        raise RuntimeError(f'Missing launch actions {allowed}')


def compare(reference, measured):
    # Point-LIO converts epoch seconds to double. Tolerate 1 us of rounding
    # after changing epoch. Use each pose once, remove initial translation only.
    i, deltas, settled = 0, [], []
    for t, xyz in measured:
        while i < len(reference) and reference[i][0] < t-1000:
            i += 1
        if i < len(reference) and abs(reference[i][0]-t) <= 1000:
            deltas.append(tuple(a-b for a, b in zip(xyz, reference[i][1:])))
            if t >= measured[0][0]+5*NS:
                settled.append(deltas[-1][:2])
            i += 1
    if not deltas:
        return {'pairs': 0}
    errors = sorted(math.dist(d, deltas[0]) for d in deltas)
    xy = sorted(math.dist(d, settled[0]) for d in settled)
    return dict(pairs=len(errors), median_m=errors[len(errors)//2], max_m=errors[-1],
                post_5s_pairs=len(xy), post_5s_xy_median_m=xy[len(xy)//2] if xy else None,
                post_5s_xy_max_m=max(xy, default=None))


def command_steps(samples, limit):
    """Finite differences of commands in vehicle coordinates. Exclude start/stop edges."""
    steps = []
    for (t, a), (u, b) in zip(samples, samples[1:]):
        dt = (u-t)/NS
        if .005 <= dt <= .05 and any(a) and any(b):
            steps.append((abs(math.hypot(*a)-math.hypot(*b))/dt, math.dist(a,b)/dt))
    if not steps:
        return {'pairs': 0}
    scalar, vector = zip(*steps)
    i = math.ceil(.95*len(steps))-1
    tolerance = 1.05 * limit
    return dict(pairs=len(steps), threshold_mps2=tolerance,
                scalar_p95_mps2=sorted(scalar)[i], vector_p95_mps2=sorted(vector)[i],
                direction_only_exceedances=sum(a <= tolerance < b for a,b in steps))


def xy_pauses(commands, cancel_stamp):
    """Zero-command intervals after the first XY motion. Clip at cancellation."""
    begin = moving = None
    durations = []
    for t, v in commands:
        if t >= cancel_stamp:
            break
        if any(v):
            if begin is not None:
                durations.append((t-begin)/NS)
                begin = None
            moving = True
        elif moving and begin is None:
            begin = t
    if begin is not None:
        durations.append((cancel_stamp-begin)/NS)
    return dict(count=len(durations), total_s=sum(durations), max_s=max(durations, default=0.),
                clipped_at_cancel=begin is not None)


def replay(node, processes, args, data):
    start, records, reference = data
    pubs = {topic: node.create_publisher(kind, topic, 512) for topic, kind in STREAMS.items()}
    goal_pub = node.create_publisher(PointStamped, '/goal_point', 1)
    cancel_pub = node.create_publisher(Empty, '/navigation_cancel', 1)
    relay = node.create_publisher(PointCloud2, TEST_TERRAIN, 5) if args.stale_terrain else None
    counts, statuses = Counter(), Counter()
    commands = []
    free, obstacle, terrain_ages, measured, speeds = [], [], [], [], []
    paths, constraints, route_ids, waypoints = set(), {}, set(), []
    offset = goal_stamp = cancel_ns = cancel_stamp = fault_start = 0
    profile = load_profile(ROOT / 'config/real_navigation.yaml')
    timeout = profile['nodes']['pathFollower']['pathTimeoutSec']
    evidence = SplitEvidence(timeout)
    atomic = PathEvidence(timeout, True, True)
    plan_keys, split_keys, follower = {}, {}, {}
    odom_frame = ''
    last_session = ''
    previous_motion_route = None
    pair_checks, stops = Counter(), Counter()
    corrections, holds = Counter(), Counter()
    adjustments = []

    def observe(topic, msg):
        nonlocal fault_start, last_session, previous_motion_route, odom_frame
        now = time.monotonic_ns()
        fault_age = (now - fault_start)/NS if fault_start else -1.
        counts[topic] += 1
        if topic == '/state_estimation':
            odom_frame = msg.header.frame_id
            p = msg.pose.pose.position
            if not all(map(math.isfinite, (p.x, p.y, p.z))):
                raise ValueError('Non-finite odometry')
            measured.append((ns(msg.header.stamp)-offset, (p.x, p.y, p.z)))
        elif topic in ('/terrain_map', '/terrain_map_ext', '/registered_scan'):
            if msg.width * msg.height:
                counts[topic + ':nonempty'] += 1
            if topic == '/terrain_map' and relay is not None:
                # Only the local planner sees the artificial delay. FAR and
                # odometry keep receiving the original fresh measurements.
                if 0 <= fault_age < 3:
                    msg.header.stamp.sec -= 2
                    counts['stale_injected'] += 1
                relay.publish(msg)
        elif topic.endswith('status'):
            for status in msg.status:
                d = {v.key: v.value for v in status.values}
                if topic == '/path_follower/status':
                    if d.get('plan_topic') != '/local_plan':
                        raise RuntimeError('Expected v3 follower on /local_plan')
                    follower.update({k: int(d[k]) for k in
                                     ('plans_accepted', 'plans_rejected', 'plans_stopped')})
                    follower['last_rejection'] = d['last_plan_rejection']
                statuses[topic + '/' + d.get('state', status.message)] += 1
                if d.get('state') == 'GOAL_HOLD':
                    counts[d.get('reason_code', 'hold')] += 1
                    holds[d.get('reason_code', '') + '/' + d.get('goal_correction_reason', '')] += 1
                if topic == '/far/planner_status' and d.get('goal_adjustment_xy', 'N/A') != 'N/A':
                    corrections[d['goal_correction_reason']] += 1
                    adjustments.append(float(d['goal_adjustment_xy']))
                if d.get('local_terrain_free_count', '').isdigit():
                    free.append(int(d['local_terrain_free_count']))
                    obstacle.append(int(d['local_terrain_obs_count']))
        elif topic == '/far/route_waypoint':
            evidence.update_route(msg, now)
            atomic.update_route(msg, now)
            last_session = msg.session_id
            if msg.active:
                counts['active'] += 1
                p = msg.waypoint.point
                waypoints.append((p.x, p.y, p.z))
                if .6 < fault_age < 3:
                    counts['active_during_fault'] += 1
                route_ids.add((msg.session_id, msg.goal_revision, msg.waypoint_revision, ns(msg.goal_stamp)))
            elif cancel_ns and msg.observed_ns >= cancel_ns:
                counts['revocations'] += 1
        elif topic == '/local_plan':
            c = msg.constraint
            stamp = ns(msg.path.header.stamp)
            if msg.path.header != c.header or stamp in plan_keys:
                raise RuntimeError('Mismatched or duplicate plan header')
            plan_keys[stamp] = (c.path_revision, ns(c.terrain_stamp), atomic.key(c.route))
            atomic.consume_plan(msg, time.time_ns(), now, goal_stamp, goal_stamp, last_session,
                                profile['bridge']['sensor_timeout_s'], odom_frame)
            if .6 < fault_age < 3:
                counts['plans_during_fault'] += 1
        elif topic == '/path':
            evidence.path_stamp = ns(msg.header.stamp) if len(msg.poses) > 1 else 0
            paths.add(ns(msg.header.stamp))
            if .6 < fault_age < 3:
                counts['paths_during_fault'] += 1
            if len(msg.poses) > 1:
                counts['motion_paths'] += 1
        elif topic == '/local_path_constraint':
            evidence.constraint = msg
            route = msg.route
            stamp = ns(msg.header.stamp)
            split_keys[stamp] = (msg.path_revision, ns(msg.terrain_stamp), evidence.key(route))
            terrain_ages.append((stamp - ns(msg.terrain_stamp)) / NS)
            constraints[stamp] = (route.session_id, route.goal_revision, route.waypoint_revision,
                                  ns(route.goal_stamp))
        elif topic == COMMAND:
            v = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
            if .6 < fault_age < 3:
                counts['samples_during_fault'] += 1
            if cancel_ns and now > cancel_ns + 500_000_000:
                counts['samples_after_cancel'] += 1
            if not all(map(math.isfinite, v)):
                raise ValueError('Non-finite follower output')
            speeds.append(math.hypot(*v[:2]))
            commands.append((ns(msg.header.stamp), v[:2]))
            if len(speeds) > 1 and not speeds[-1] and speeds[-2]:
                counts['xy_stops'] += 1
                if evidence.route is None:
                    stops['inactive'] += 1
                elif evidence.route != previous_motion_route:
                    stops['new_planar_route'] += 1
                else:
                    stops['same_route'] += 1
            if speeds[-1]:
                previous_motion_route = evidence.route
            if any(v):
                counts['nonzero'] += 1
                if relay is not None and not fault_start:
                    fault_start = now
                if .6 < fault_age < 3:
                    counts['nonzero_during_fault'] += 1
                if fault_age >= 3 and not cancel_ns:
                    counts['recovered'] += 1
                if not goal_stamp:
                    counts['before_goal'] += 1
                if cancel_ns and time.monotonic_ns() > cancel_ns + 500_000_000:
                    counts['late_after_cancel'] += 1
        if topic in ('/path', '/local_path_constraint'):
            pending = evidence.constraint
            age = evidence.consume(time.time_ns(), goal_stamp, goal_stamp, last_session)
            if age is not None and math.isfinite(age):
                counts['valid_path_evidence'] += 1
                pair_checks['accepted'] += 1
            elif age is not None:
                if evidence.route is None:
                    pair_checks['inactive'] += 1
                elif evidence.key(pending.route) != evidence.route:
                    pair_checks['different_current_route'] += 1
                else:
                    pair_checks['invalid_time_or_metadata'] += 1

    types = {'/state_estimation': Odometry, '/registered_scan': PointCloud2,
             '/terrain_map': PointCloud2, '/terrain_map_ext': PointCloud2,
             '/far/planner_status': DiagnosticArray, '/local_planner/status': DiagnosticArray,
             '/path_follower/status': DiagnosticArray, '/far/route_waypoint': RouteWaypoint,
             '/local_plan': LocalPlan,
             '/path': RosPath, '/local_path_constraint': LocalPathConstraint, COMMAND: TwistStamped}
    for topic, kind in types.items():
        node.create_subscription(kind, topic, lambda msg, t=topic: observe(t, msg), 32)

    def spin_until(deadline):
        while (remaining := deadline-time.monotonic_ns()) > 0:
            rclpy.spin_once(node, timeout_sec=min(.01, remaining/NS))

    def check_nodes():
        for name, process in processes.items():
            if process.poll() is not None:
                raise RuntimeError(f'{name} exited with code {process.returncode}')
        for topic in ('/cmd_vel', '/navigation/cmd_vel', '/api/sport/request', '/lowcmd'):
            if node.count_publishers(topic):
                raise RuntimeError('Unexpected publisher on ' + topic)

    spin_until(time.monotonic_ns()+3*NS)
    check_nodes()
    if any(not pub.get_subscription_count() for pub in (*pubs.values(), goal_pub, cancel_pub)):
        raise RuntimeError('Sensor, goal or cancellation subscriber missing')
    zero = time.monotonic_ns()
    offset = time.time_ns()-start
    for delay, topic, payload in records:
        msg = deserialize_message(payload, STREAMS[topic])
        stamp = msg.header.stamp
        stamp.sec, stamp.nanosec = divmod(ns(stamp)+offset, NS)
        spin_until(zero+delay)
        pubs[topic].publish(msg)
        counts[topic] += 1
        if not goal_stamp and delay >= 5*NS:
            goal = PointStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.point.x, goal.point.y = args.goal
            goal_stamp = ns(goal.header.stamp)
            goal_pub.publish(goal)
        if not cancel_ns and delay >= (args.seconds-2)*NS:
            cancel_ns = time.monotonic_ns()
            cancel_stamp = node.get_clock().now().nanoseconds
            cancel_pub.publish(Empty())
    spin_until(time.monotonic_ns()+300_000_000)
    check_nodes()
    pairs = paths.intersection(constraints)
    pair_checks['not_paired_in_stream'] = len(pairs) - sum(pair_checks.values())
    wrong = sum(r not in route_ids or r[-1] != goal_stamp for r in constraints.values())
    plan_mismatches = sum(plan_keys.get(k) != split_keys.get(k) or k not in paths
                          for k in plan_keys.keys() | split_keys.keys() | paths)
    result = dict(legacy_inputs=args.legacy_inputs, stale_terrain=args.stale_terrain,
                  pair_checks=pair_checks, xy_stops_by_observed_route=stops,
                  corrections=corrections, holds=holds, max_adjustment_m=max(adjustments, default=None),
                  xy_pauses_before_cancel=xy_pauses(commands, cancel_stamp),
                  follower=follower, atomic_observer=atomic.results, plan_mismatches=plan_mismatches,
                  command_steps=command_steps(commands, profile['local']['max_accel_mps2']),
                  bag=str(args.bag), duration_s=records[-1][0]/NS, distinct_routes=len(route_ids),
                  distinct_xy=len({p[:2] for p in waypoints}), distinct_xyz=len(set(waypoints)),
                  goal_xy=args.goal, peak_xy_mps=max(speeds, default=0), counts=counts, statuses=statuses,
                  max_free=max(free, default=0), max_obstacle=max(obstacle, default=0),
                  positive_free_samples=sum(x > 0 for x in free), far_samples=len(free),
                  paired_paths=len(pairs), wrong_route=wrong,
                  paths_during_fault=counts['paths_during_fault'],
                  nonzero_during_fault=counts['nonzero_during_fault'],
                  late_after_cancel=counts['late_after_cancel'], before_goal=counts['before_goal'],
                  max_terrain_age_s=max(terrain_ages, default=None),
                  odom_difference=compare(reference, measured))
    print(json.dumps(result, indent=2))
    if not all(counts[t+':nonempty'] for t in ('/registered_scan','/terrain_map','/terrain_map_ext')):
        raise RuntimeError('Missing nonempty output cloud')
    if (not free or not measured or counts['before_goal'] or counts['late_after_cancel']
            or not counts['samples_after_cancel']):
        raise RuntimeError('Missing diagnostics or unexpected output outside goal interval')
    if args.stale_terrain:
        if (not counts['stale_injected'] or not counts['samples_during_fault'] or
                not counts['active_during_fault'] or counts['paths_during_fault'] or counts['plans_during_fault'] or
                counts['nonzero_during_fault'] or not counts['recovered']):
            raise RuntimeError('Check terrain fault coverage, stop and recovery')
    if not args.legacy_inputs:
        if (plan_mismatches or not atomic.results['accepted'] or not follower.get('plans_accepted')
                or sum(follower[k] for k in ('plans_accepted', 'plans_stopped', 'plans_rejected'))
                != counts['/local_plan']):
            raise RuntimeError('Check plan identity and actual follower delivery counters')
        if not max(free) or not counts['motion_paths'] or not counts['nonzero'] or not counts['revocations']:
            raise RuntimeError('No free space, motion path, follower response or revocation')
        if (not pairs or len(pairs) != counts['/path'] or len(pairs) != counts['/local_path_constraint']
                or not counts['valid_path_evidence'] or wrong or not all(0 <= age <= timeout for age in terrain_ages)):
            raise RuntimeError('Check path pairing, route identity and terrain freshness')


def isolate_ros():
    os.environ.update(ROS_DOMAIN_ID='222', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
        '</Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery>'
        '<ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/>'
        '</Peers></Discovery></Domain></CycloneDDS>')
    for key in ('ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY'):
        os.environ.pop(key, None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--seconds', default=20, type=int)
    parser.add_argument('--goal', nargs=2, type=float, default=[1.5, 0.])
    parser.add_argument('--legacy-inputs', action='store_true', help='Only swap FAR inputs back to v2')
    parser.add_argument('--stale-terrain', action='store_true', help='Age local terrain by 2 s for 3 s')
    args = parser.parse_args()
    if not 10 <= args.seconds <= 300 or not all(map(math.isfinite, args.goal)):
        parser.error('Expected 10..300 seconds and finite goal coordinates')
    data = load_records(args.bag, args.seconds)
    isolate_ros()
    with tempfile.TemporaryDirectory(prefix='lidar-replay-') as name:
        tmp = Path(name)
        os.environ['ROS_LOG_DIR'] = str(tmp)
        specs = list(specifications(tmp, args))
        rclpy.init(args=[])
        node = rclpy.create_node('lidar_bag_replay')
        children = {}
        try:
            time.sleep(1.)
            if node.get_node_names() != [node.get_name()]:
                raise RuntimeError('Replay domain already in use')
            for name, cmd in specs:
                with (tmp / name).open('w') as log:
                    children[name] = subprocess.Popen(cmd, cwd=tmp, stdout=log, stderr=subprocess.STDOUT)
            replay(node, children, args, data)
        except Exception:
            for name in children:
                print(name, (tmp / name).read_text(errors='replace')[-750:])
            raise
        finally:
            for child in children.values():
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
            for child in children.values():
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
