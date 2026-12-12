"""Direct local plans, measurement age, and cancellation-aware pause metrics."""
import math
from types import SimpleNamespace as NS

from ros_lidar_bag_replay import NS as SECOND, xy_pauses
from navigation_contract import PathEvidence


def local_plan():
    stamp = NS(sec=10, nanosec=0)
    header = NS(frame_id='vehicle', stamp=stamp)
    pose = NS(position=NS(x=0., y=0., z=0.), orientation=NS(x=0., y=0., z=0., w=1.))
    origin = NS(header=NS(frame_id='map', stamp=NS(sec=9, nanosec=600000000)), pose=pose)
    return NS(path=NS(header=header, poses=[NS(pose=pose)] * 2),
              constraint=NS(header=header, path_revision=2, source_pose=origin, terrain_stamp=stamp))


def local_age(plan, after=0, now=10*SECOND):
    evidence = PathEvidence(.5, False, True)
    return evidence.consume_plan(plan, now, 0, 9*SECOND, after, '', 1., 'map')


def test_local_source_time_cannot_be_renewed_by_fresh_terrain():
    assert local_age(local_plan()) == .4
    assert math.isinf(local_age(local_plan(), now=10*SECOND + 100000001))
    assert math.isinf(local_age(local_plan(), after=10*SECOND))


def test_local_plan_requires_valid_geometry():
    plan = local_plan()
    plan.constraint.source_pose.pose.orientation.w = 0.
    assert math.isinf(local_age(plan))
    plan = local_plan()
    plan.path.poses[1].pose.position.y = math.nan
    assert math.isinf(local_age(plan))
    plan = local_plan()
    plan.constraint.source_pose.header.frame_id = 'camera_init'
    assert math.isinf(local_age(plan))


def test_pauses_exclude_start_and_cancel():
    v, zero = (.1, 0.), (0., 0.)
    rows = list(enumerate((zero, v, zero, zero, v, zero, zero, v)))
    samples = [(i*SECOND, xy) for i, xy in rows]
    assert xy_pauses(samples, 5*SECOND) == dict(count=1, total_s=2., max_s=2., clipped_at_cancel=False)
    assert xy_pauses(samples, 6*SECOND) == dict(count=2, total_s=3., max_s=2., clipped_at_cancel=True)
    assert xy_pauses(samples, 2*SECOND)['count'] == 0
