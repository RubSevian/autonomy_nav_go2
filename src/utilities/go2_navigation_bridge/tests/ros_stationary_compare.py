"""Paired Point-LIO replay. Only transformed IMU and cloud samples leave the reader."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String

from ros_lidar_bag_replay import ROOT, NS, STREAMS, load_records, ns
from navigation_profile import component_parameters, load_profile


def run(node, processes, records, epoch, dest):
    imu = node.create_publisher(Imu, '/stationary/imu', 512)
    cloud = node.create_publisher(PointCloud2, '/stationary/cloud', 8)
    poses = {name: [] for name in processes}
    diagnostics = {name: {} for name in processes}
    offset = 0

    def odom(msg, name):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        poses[name].append((ns(msg.header.stamp)-offset, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def timing(msg, name):
        data = json.loads(msg.data)
        diagnostics[name] = {key: data[key] for key in
            ('dropped_lidar_scans', 'dropped_imu_samples', 'odom_published', 'odom_published_stale')}

    for name in processes:
        node.create_subscription(Odometry, '/stationary/'+name+'/pose',
                                 lambda msg, n=name: odom(msg, n), 512)
        node.create_subscription(String, '/stationary/'+name+'/timing',
                                 lambda msg, n=name: timing(msg, n), 5)

    def spin_until(deadline):
        while (remain := deadline-time.monotonic_ns()) > 0:
            rclpy.spin_once(node, timeout_sec=min(.01, remain/NS))

    def check():
        for proc in processes.values():
            if proc.poll() is not None:
                raise RuntimeError('Point-LIO terminated during replay')
        if any(pub.get_subscription_count() != len(processes) for pub in (imu, cloud)):
            raise RuntimeError('Expected exactly one subscriber per filter on each input')

    spin_until(time.monotonic_ns()+3*NS)
    check()
    # Integer seconds preserve the fractional part of the sensor timestamps.
    offset = ((time.time_ns()-epoch)//NS+1)*NS
    zero = time.monotonic_ns() + epoch + offset - time.time_ns()
    sent = {'cloud': 0, 'imu': 0}
    worst_late_ns = 0
    for delay, topic, data in records:
        msg = deserialize_message(data, STREAMS[topic])
        msg.header.stamp.sec += offset//NS
        spin_until(zero+delay)
        worst_late_ns = max(worst_late_ns, time.monotonic_ns()-zero-delay)
        if isinstance(msg, Imu):
            imu.publish(msg)
            sent['imu'] += 1
        else:
            cloud.publish(msg)
            sent['cloud'] += 1
        rclpy.spin_once(node, timeout_sec=0.)
    spin_until(time.monotonic_ns()+2*NS)
    check()
    for name, rows in poses.items():
        diag = diagnostics[name]
        if not diag or len(rows) < 10 or diag['odom_published'] != len(rows):
            raise RuntimeError(f'{name} incomplete odometry {len(rows)} vs {diag}')
        if diag['dropped_imu_samples'] or diag['dropped_lidar_scans']:
            raise RuntimeError(f'{name} queue drops {diag}')
        with (dest/(name+'.csv')).open('x') as out:
            writer = csv.writer(out)
            writer.writerow(('header_ns','x','y','z','qx','qy','qz','qw'))
            writer.writerows(rows)
    return dict(epoch_ns=epoch, sent=sent, timing=diagnostics, duration_s=records[-1][0]/NS,
                worst_late_ms=worst_late_ns/1e6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('v2', type=Path)
    parser.add_argument('v3', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    binaries = {'v2': args.v2.resolve(strict=True), 'v3': args.v3.resolve(strict=True)}
    if any(p.name != 'pointlio_mapping' for p in binaries.values()) or args.v2.samefile(args.v3):
        raise ValueError('Two distinct Point-LIO builds required')
    epoch, records, _ = load_records(args.bag, 200)
    dest = args.output.resolve()
    dest.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='224', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
        '</Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery>'
        '<ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/>'
        '</Peers></Discovery></Domain></CycloneDDS>')
    for key in ('ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY'):
        os.environ.pop(key, None)
    profile = load_profile(ROOT/'config/real_navigation.yaml')
    parameters = component_parameters(profile)['laserMapping']
    if parameters['runtime_pos_log_enable'] or parameters['pcd_save.pcd_save_en']:
        raise RuntimeError('Unexpected file output')
    parameters.update({'common.imu_topic':'/stationary/imu', 'common.lid_topic':'/stationary/cloud'})
    with tempfile.TemporaryDirectory(prefix='stationary-lio-') as name:
        tmp = Path(name)
        os.environ['ROS_LOG_DIR'] = name
        rclpy.init(args=[])
        node = rclpy.create_node('paired_lio_test')
        processes = {}
        try:
            time.sleep(1.)
            if node.get_node_names() != [node.get_name()]:
                raise RuntimeError('Domain already in use')
            for label, binary in binaries.items():
                prefix = '/stationary/'+label
                path = tmp/(label+'.yaml')
                params = dict(parameters, **{'timing.status_topic': prefix+'/timing'})
                path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
                cmd = [str(binary), '--ros-args', '--params-file', str(path),
                       '-r', '__node:=pointlio_'+label, '-r', '__ns:='+prefix,
                       '-r', '/aft_mapped_to_init:='+prefix+'/pose', '-r', '/tf:='+prefix+'/tf',
                       '-r', '/path:='+prefix+'/path', '-r', '/cloud_registered:='+prefix+'/scan',
                       '-r', '/point_lio/velocity:='+prefix+'/velocity']
                with (dest/(label+'.log')).open('x') as log:
                    processes[label] = subprocess.Popen(cmd, cwd=tmp, stdout=log, stderr=subprocess.STDOUT)
            summary = run(node, processes, records, epoch, dest)
            summary['bag'] = str(args.bag)
            summary['binary_sha256'] = {k:hashlib.sha256(v.read_bytes()).hexdigest()
                                        for k,v in binaries.items()}
            summary['parameters_sha256'] = hashlib.sha256(yaml.safe_dump(parameters).encode()).hexdigest()
            (dest/'run.json').write_text(json.dumps(summary, indent=2)+'\n')
            print(json.dumps(summary))
        finally:
            for proc in processes.values():
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
            for proc in processes.values():
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
