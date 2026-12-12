"""Compare displacement of the vehicle origin over preselected holds, in measurement time."""
import argparse
import csv
import json
import math
from pathlib import Path
import sqlite3
import sys
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from nav_motion_analyze import rotation

NS = 10**9
FIELDS = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')


def body(values, offset):
    rot = rotation(values[3:])
    p = values[:3] + rot @ offset
    return (p[0], p[1], p[2], math.atan2(rot[1, 0], rot[0, 0]))


def read_poses(path, offset):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    stamps, poses = [], []
    for row in rows:
        if row.get('finite', 'True') != 'True':
            raise ValueError('Non-finite pose')
        stamps.append(int(row['header_ns']))
        poses.append(body(np.array([float(row[k]) for k in FIELDS]), offset))
    return np.array(stamps, dtype=np.int64), np.asarray(poses)


def paired(a, b):
    # The publication rate limiter can make the output timestamps differ.
    i, j, ids = 0, 0, []
    while i < len(a) and j < len(b):
        delta = a[i] - b[j]
        if abs(delta) <= 1000:
            ids.append((i, j))
            i += 1
            j += 1
        elif delta < 0:
            i += 1
        else:
            j += 1
    if not ids:
        raise ValueError('No common odometry times')
    return np.array(ids).T


def metrics(t, xyz_yaw, start, end):
    selected = (t >= start) & (t < end)
    times, pose = t[selected], xyz_yaw[selected].copy()
    if (len(times) < 10 or not np.isfinite(pose).all() or np.min(np.diff(times)) <= 0
            or times[0] > start+.25 or times[-1] < end-.25 or np.max(np.diff(times)) > .25):
        raise ValueError(f'Incomplete hold {start}..{end}')
    pose[:, 3] = np.unwrap(pose[:, 3])
    first, last = pose[times < start+1], pose[times >= end-1]
    if min(len(first), len(last)) < 5:
        raise ValueError('Insufficient endpoint samples')
    delta = np.median(last, axis=0)-np.median(first, axis=0)
    movement = pose-np.median(first, axis=0)
    radius = 1000*np.linalg.norm(movement[:, :2], axis=1)
    return dict(samples=len(times), first_count=len(first), last_count=len(last),
                max_gap_ms=float(np.max(np.diff(times))*1000),
                dx_mm=1000*delta[0], dy_mm=1000*delta[1], dz_mm=1000*delta[2],
                final_xy_mm=1000*math.hypot(*delta[:2]), peak_xy_mm=float(max(radius)),
                p95_xy_mm=float(np.percentile(radius, 95)),
                final_yaw_deg=math.degrees(delta[3]),
                peak_yaw_deg=math.degrees(max(abs(movement[:, 3]))))


def describe(t, pose, start, end):
    result = metrics(t, pose, start, end)
    sensitivity = {}
    for width in (.5, 1, 2, 5):
        first = pose[(t >= start) & (t < start+width), :2]
        last = pose[(t >= end-width) & (t < end), :2]
        sensitivity[str(width)] = 1000*math.dist(np.median(first, axis=0), np.median(last, axis=0))
    result['final_xy_by_window_s_mm'] = sensitivity
    blocks = [metrics(t, pose, s, s+20) for s in range(start, end-19, 20)]
    result['blocks_20s_final_mm'] = [b['final_xy_mm'] for b in blocks]
    result['blocks_20s_median_mm'] = float(np.median(result['blocks_20s_final_mm']))
    return result


def check_state(bag, epoch, start, end):
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from geometry_msgs.msg import TwistStamped
    lower, upper = epoch+start*NS, epoch+end*NS
    result = {}
    with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro&immutable=1', uri=True) as db:
        for topic in ('/go2/locomotion_status','/cmd_vel','/navigation/cmd_vel'):
            samples = db.execute('SELECT timestamp,data FROM messages JOIN topics ON topic_id=topics.id '
                                 'WHERE name=? AND timestamp>=? AND timestamp<? ORDER BY timestamp',
                                 (topic, lower, upper))
            prev, gap, count = lower, 0, 0
            for stamp, raw in samples:
                gap = max(gap, stamp-prev)
                prev, count = stamp, count+1
                if topic == '/go2/locomotion_status':
                    status = yaml.load(deserialize_message(raw, String).data, Loader=yaml.CSafeLoader)
                    if status['phase'] != 'RL_ZERO' or status['motion_command'] != [0,0,0]:
                        raise ValueError(f'Nonstationary status at {stamp}')
                else:
                    v = deserialize_message(raw, TwistStamped).twist
                    if any((v.linear.x, v.linear.y, v.angular.z)):
                        raise ValueError(f'Nonzero command at {stamp}')
            gap = max(gap, upper-prev)/NS
            if gap > .75:
                raise ValueError(f'Gap in {topic} of {gap} s')
            result[topic] = dict(count=count, max_gap_s=gap)
    return result


def compare(run_dir, start, end, curves):
    from navigation_profile import load_profile
    profile = load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
    offset = np.array([-profile['robot']['sensor_offset_x_m'], -profile['robot']['sensor_offset_y_m'], 0.])
    meta = json.loads((run_dir/'run.json').read_text())
    status = check_state(Path(meta['bag']), meta['epoch_ns'], start, end)
    data = [read_poses(run_dir/(name+'.csv'), offset) for name in ('v2','v3')]
    ids = paired(data[0][0], data[1][0])
    common = (data[0][0][ids[0]]-meta['epoch_ns']) / NS
    stats = {}
    for name, (stamp, pose), idx in zip(('v2','v3'), data, ids):
        stats[name] = describe(common, pose[idx], start, end)
        stats[name]['all_publications'] = metrics((stamp-meta['epoch_ns'])/NS, pose, start, end)
        curves.append((name, common, pose[idx], start, end))
    return dict(run=meta, window_s=[start,end], input_check=status, paired=stats)


def historic(capture, curves):
    robot = yaml.safe_load((capture/'navigation_profile.yaml').read_text())['robot']
    offset = np.array([-robot['sensor_offset_x_m'], -robot['sensor_offset_y_m'], 0.])
    stamps, pose = read_poses(capture/'odometry.csv', offset)
    t = (stamps-stamps[0])/NS
    with (capture/'odometry.csv').open() as f:
        rows = list(csv.DictReader(f))
    mono0 = int(rows[0]['receipt_mono_ns'])
    evidence = []
    with (capture/'status.jsonl').open() as f:
        for line in f:
            record = json.loads(line)
            if record.get('topic') != '/go2/locomotion_status':
                continue
            seconds = (record['mono_ns']-mono0)/NS
            if 40 <= seconds < 240:
                status = record['data']
                if isinstance(status, str):
                    status = yaml.load(status, Loader=yaml.CSafeLoader)
                if status['phase'] != 'RL_ZERO' or status['motion_command'] != [0,0,0]:
                    raise ValueError('Missing steady state')
                evidence.append(seconds)
    if not evidence or max(np.diff([40, *evidence, 240])) > .75:
        raise ValueError('Insufficient RL phase coverage')
    curves.append(('archive', t, pose, 40, 240))
    # Event-time sensitivity. Compare instantaneous positions of the vehicle
    # origin, interpolated at 1 s start increments in the stationary window.
    event_windows = {}
    for duration in (106.478145368, 110.880280648):
        begin = np.arange(40, 240-duration, 1.)
        delta = np.stack([np.interp(begin+duration,t,axis)-np.interp(begin,t,axis)
                          for axis in pose[:, :2].T], axis=1)
        distances = 1000*np.linalg.norm(delta, axis=1)
        event_windows[str(duration)] = dict(count=len(begin), median_mm=float(np.median(distances)),
                                            p95_mm=float(np.percentile(distances,95)))
    # Retrospective measurement-time series. Receipt age is evaluated separately
    # by nav_stationary_noise.py, which intentionally splits runs on late messages.
    return dict(capture=capture.name, window_s=[40,240], statuses=len(evidence),
                max_status_gap_s=max(np.diff([40, *evidence, 240])),
                recorded=describe(t, pose, 40, 240), event_windows=event_windows)


def chart(curves, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 2, figsize=(12, 8), layout='constrained')
    titles = ['8 ноября  ·  200 с', '13 ноября, 16:49  ·  100 с', '13 ноября, 22:30  ·  65 с']
    colors = {'archive':'#455a77','v2':'#9b456d','v3':'#00796c'}
    for row, group in enumerate((curves[:1], curves[1:3], curves[3:])):
        for key,t,pose,start,end in group:
            p = pose.copy()
            p[:,3] = np.unwrap(p[:,3])
            medians = np.array([np.median(p[(t>=s)&(t<s+1)],axis=0) for s in range(start,end)])
            d = medians-medians[0]
            for col,y in enumerate((np.linalg.norm(d[:,:2],axis=1)*1000, np.rad2deg(d[:,3]))):
                ax = axes[row,col]
                x = np.arange(len(y))+.5
                label = 'Запись' if key == 'archive' else key
                ax.plot(x, y, color=colors[key], lw=1.6, label=label+'   '+format(y[-1],'.2f').replace('.',','))
                ax.plot(x[-1],y[-1],marker='o',ms=5,color=colors[key])
                ax.set_xlim(0,end-start)
        for col,ax in enumerate(axes[row]):
            ax.set_title(titles[row],loc='left',size=11,color='#20344f')
            ax.set_ylabel('Смещение XY, мм' if col==0 else 'Изменение курса, °')
            if col==0:
                ax.set_ylim(bottom=0)
            if row==2:
                ax.set_xlabel('От начала стойки в выбранном окне, с')
            ax.grid(alpha=.18)
            ax.spines[['top','right']].set_visible(False)
            ax.legend(loc='upper left',ncol=2,framealpha=.85,fontsize=9)
    fig.suptitle('Оценка положения корпуса при нулевой команде\nМедианы за 1 с. Подписи показывают значения в конце интервала.', fontsize=14)
    fig.savefig(output,dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('run_a', type=Path)
    parser.add_argument('run_b', type=Path)
    parser.add_argument('--chart', type=Path)
    args = parser.parse_args()
    curves = []
    summary = dict(nov08=historic(args.capture, curves),
                   nov13_164903=compare(args.run_a, 10, 110, curves),
                   nov13_223042=compare(args.run_b, 55, 120, curves))
    if args.chart:
        chart(curves, args.chart)
    print(json.dumps(summary, indent=2, allow_nan=False))
