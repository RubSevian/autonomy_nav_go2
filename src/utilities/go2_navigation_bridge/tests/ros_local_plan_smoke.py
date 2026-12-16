"""Loopback test of the actual follower and the bridge's ROS input callbacks.

The bridge timer is disabled. A synthetic goal/session replaces localization
and heartbeat admission. This tests plan transport, not mission readiness.
"""
import argparse
import copy
from unittest.mock import patch
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from types import SimpleNamespace

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from visibility_graph_msg.msg import LocalPlan, RouteWaypoint
import yaml

from ros_lidar_bag_replay import COMMAND, isolate_ros, launch_actions, specifications
from go2_navigation_bridge import NavigationBridge


def exercise(node, bridge, process):
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(bridge)
    pub = node.create_publisher(LocalPlan, '/local_plan', 5)
    odom = node.create_publisher(Odometry, '/state_estimation', 5)
    routes = node.create_publisher(RouteWaypoint, '/far/route_waypoint',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    samples = []
    node.create_subscription(TwistStamped, COMMAND, lambda m: samples.append(
        (m.twist.linear.x, m.twist.linear.y, m.twist.angular.z)), 32)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.005)
        if process.poll() is not None:
            raise RuntimeError('Follower exited')

    far_goals = []
    if bridge.room:
        node.create_subscription(PointStamped, '/go2/room/far_goal', far_goals.append, 1)
    spin(2.)
    if pub.get_subscription_count() != 2 or routes.get_subscription_count() != 2:
        raise RuntimeError('Expected exactly the follower and bridge on both inputs')
    for topic in ('/cmd_vel', '/navigation/cmd_vel', '/api/sport/request', '/lowcmd',
                  '/go2/mission/readiness', '/go2/mission/readiness_typed'):
        if node.count_publishers(topic):
            raise RuntimeError('Unexpected publisher on ' + topic)
    goal = node.get_clock().now()
    if bridge.room:
        # Exercise admission and both stamped outputs. Only the input
        # localization and stopped-R3 evidence are synthetic.
        bridge.room.epoch = 'fixture'
        bridge.goal_tf_valid = True
        bridge.stopped_observed = time.monotonic()
        request = dict(id='test-000000000001', session=bridge.session, epoch='old',
                       at=time.monotonic(), revision=0, pose=[.5, 0., 0., .3])
        with patch.object(bridge.gate, 'localization_ready', return_value=True):
            bridge.room.receive(String(data=json.dumps(request)))
            assert bridge.goals.revision == 0
            request['epoch'] = 'fixture'
            bridge.room.receive(String(data=json.dumps(request)))
            bridge.room.receive(String(data=json.dumps(request)))
        spin(.2)
        assert len(far_goals) == 1 and bridge.goals.revision == 1, (far_goals, bridge.goals.revision)
        assert far_goals[0].point.x == .5 and far_goals[0].header.frame_id == 'map'
        goal = rclpy.time.Time.from_msg(far_goals[0].header.stamp)
        assert goal.nanoseconds == bridge.goals.stamp_ns
    else:
        bridge.goals.accept((1., 0., 0.), 'map', goal.nanoseconds, time.monotonic())
    bridge.active_session = 'test'
    route = RouteWaypoint(active=True, session_id='test', goal_stamp=goal.to_msg(),
                          goal_revision=1, waypoint_revision=1)
    route.waypoint.header.frame_id = 'map'
    route.waypoint.header.stamp = goal.to_msg()
    route.waypoint.point.x = .5 if bridge.room else 1.
    cases = []
    revision = 0

    def check(case, expected_motion=False):
        nonlocal revision
        route.observed_ns = time.monotonic_ns()
        routes.publish(route)
        spin(.04)
        for i in range(6):
            now = node.get_clock().now().to_msg()
            pose = Odometry(child_frame_id='aft_mapped')
            pose.header.frame_id = 'camera_init'
            pose.header.stamp = now
            pose.pose.pose.orientation.w = 1.
            odom.publish(pose)
            plan = LocalPlan()
            plan.path.header.frame_id = 'vehicle'
            plan.path.header.stamp = now
            for j in range(1 if case == 'stop' else 21):
                p = PoseStamped()
                p.pose.position.x = j * .05
                p.pose.orientation.w = 1.
                plan.path.poses.append(p)
            c = plan.constraint
            c.header = copy.deepcopy(plan.path.header)
            c.source_pose.header, c.source_pose.pose = pose.header, pose.pose.pose
            c.terrain_stamp = copy.deepcopy(now)
            c.route = copy.deepcopy(route)
            c.route.active = True  # even on revocation, send a plausible old plan
            revision += 1
            c.path_revision = revision
            c.candidate_group_id, c.candidate_rotation_id, c.candidate_direction = 1, 0, 1
            if case == 'wrong_route':
                c.route.waypoint_revision += 1
            elif case == 'stale_map':
                c.terrain_stamp.sec -= 2
            elif case == 'different_headers':
                c.header.stamp.sec -= 1
            elif case == 'old_revision':
                c.path_revision = 1
            elif case == 'expired_route':
                c.route.observed_ns -= 2_000_000_000
            if i == 3:
                samples.clear()
            pub.publish(plan)
            spin(.05)
        moving = sum(any(v) for v in samples)
        accepted = bridge.gate.health.get('path') is not None
        if not samples or bool(moving) != expected_motion or accepted != expected_motion:
            raise RuntimeError(f'{case}: samples={samples}, bridge={bridge.path_evidence.results}')
        if bridge.room and expected_motion:
            # The straight route must ignore the deliberately nonzero goal yaw.
            assert all(abs(row[2]) < .01 for row in samples), samples
        cases.append(dict(case=case, samples=len(samples), nonzero=moving, bridge_path=accepted))

    try:
        for failure in ('wrong_route', 'stale_map', 'different_headers', 'old_revision',
                        'expired_route', 'stop', 'revoked'):
            check('valid', True)
            route.active = failure != 'revoked'
            check(failure)
        route.active = True
        route.waypoint_revision += 1
        check('new_route', True)
        print(json.dumps(dict(cases=cases, bridge=bridge.path_evidence.results), indent=2))
    finally:
        executor.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--room', action='store_true')
    room = parser.parse_args().room
    isolate_ros()
    with tempfile.TemporaryDirectory(prefix='plan-smoke-') as name:
        tmp = Path(name)
        os.environ['ROS_LOG_DIR'] = name
        action = next(a for a in launch_actions(tmp) if a['executable'] == 'go2_navigation_bridge.py')
        if room:
            action['parameters'][0]['room_navigation'] = True
        config = tmp / 'bridge.yaml'
        config.write_text(yaml.safe_dump({'go2_navigation_bridge': {'ros__parameters': action['parameters'][0]}}))
        args = ['--ros-args', '--params-file', str(config)]
        for source, target in action['remappings']:
            args.extend(['-r', source + ':=' + target])
        specs = dict(specifications(tmp, SimpleNamespace(stale_terrain=False, legacy_inputs=False)))
        if room:
            binary = Path(__file__).resolve().parents[6]/'build_nav_stack/local_planner/pathFollower'
            specs['pathFollower'][0] = str(binary)
            specs['pathFollower'].extend(['-p','roomHeading:=true'])
        rclpy.init(args=args)
        node = rclpy.create_node('plan_transport_test')
        bridge = process = None
        try:
            time.sleep(1.)
            if node.get_node_names() != [node.get_name()]:
                raise RuntimeError('Test domain already in use')
            bridge = NavigationBridge()
            for timer in bridge.timers:
                timer.cancel()
            with (tmp / 'follower.log').open('w') as log:
                process = subprocess.Popen(specs['pathFollower'], cwd=tmp, stdout=log, stderr=subprocess.STDOUT)
            exercise(node, bridge, process)
        finally:
            if process and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            if bridge:
                bridge.destroy_node()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
