## @file ros_imu_diagnostics_smoke.py
# @brief Synthetic loopback only: diagnostic parity and a delayed Python callback.
"""Synthetic loopback only: diagnostic parity and a delayed Python callback."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

TOPIC = '/diagnostics/synthetic_raw_imu'


## @brief Publish an identity-oriented stationary IMU stream with original 4 ms source-time
#   increments.
def fixture():
    rclpy.init()
    node = Node('synthetic_imu_fixture')
    pub = node.create_publisher(Imu, TOPIC, qos_profile_sensor_data)
    message = Imu()
    message.orientation.w = 1.
    message.linear_acceleration.z = 9.81
    begin = time.monotonic()
    tick = 0
    try:
        while rclpy.ok():
            message.header.stamp.sec = 1_790_000_000 + tick // 250
            message.header.stamp.nanosec = (tick % 250) * 4_000_000
            pub.publish(message)
            tick += 1
            time.sleep(max(0., begin + tick * .004 - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


## @brief Require private loopback DDS and verify relay/Point-LIO timing diagnostics under a known
#   synthetic stall.
# @throws RuntimeError Raised with `'Smoke test requires explicit private domain229 and loopback
#   DDS'`.
# @throws AssertionError Raised with `'native observer exited early'`.
def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '229'
            or 'name="lo"' not in os.environ.get('CYCLONEDDS_URI', '')
            or '<AllowMulticast>false</AllowMulticast>' not in os.environ.get('CYCLONEDDS_URI', '')):
        raise RuntimeError('Smoke test requires explicit private domain229 and loopback DDS')
    if '--fixture' in sys.argv:
        fixture()
        return
    output = Path(os.environ.get('GO2_DIAG_TEST_OUTPUT', tempfile.mkdtemp(prefix='imu-diag-smoke-')))
    output.mkdir(parents=True, exist_ok=True)
    binary = Path(sys.argv[1])
    from transform_sensors.transform_everything import Repuber
    original = Repuber.imu_callback
    stalled = False
    ## @brief Inject one known 300 ms callback stall before continuing the original IMU callback.
    # @param message Value supplied to `original`.
    # @return Result of `original(self, message)`.
    def delayed(self, message):
        nonlocal stalled
        if self.input_diagnostics.stream('imu')['count'] > 200 and not stalled:
            stalled = True
            time.sleep(.30)  # Known stall, not evidence about the physical run.
        return original(self, message)
    Repuber.imu_callback = delayed
    params = ['--ros-args', '-p', 'input_diagnostics_enabled:=true',
              '-p', 'input_diagnostics_period_s:=0.5', '-p', f'raw_imu_topic:={TOPIC}',
              '-p', 'raw_cloud_topic:=/diagnostics/synthetic_cloud',
              '-p', 'raw_imu_output_topic:=/diagnostics/synthetic_mapped_imu',
              '-p', 'legacy_imu_output_topic:=/diagnostics/synthetic_legacy_imu',
              '-p', 'cloud_topic:=/diagnostics/synthetic_mapped_cloud',
              '-p', 'time_status_topic:=/diagnostics/synthetic_clock']
    children = []
    node = control = executor = None
    rclpy.init(args=params)
    report = {}
    try:
        node = Repuber()
        control = Node('imu_diagnostics_graph_check')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(control)
        with (output / 'native.log').open('w') as log:
            native = subprocess.Popen([str(binary), '--ros-args', '-p', f'raw_imu_topic:={TOPIC}',
                                       '-p', 'input_diagnostics_period_s:=0.5'], stdout=log, stderr=log)
            children.append(native)
            publisher = subprocess.Popen([sys.executable, __file__, '--fixture'],
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            children.append(publisher)
            samples = []
            max_rss_kib = 0
            deadline = time.monotonic() + 6.
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
                current = node.input_diagnostics.snapshot()
                if not samples or current['snapshot_mono_ns'] != samples[-1]['snapshot_mono_ns']:
                    samples.append(current)
                try:
                    for line in Path(f'/proc/{native.pid}/status').read_text().splitlines():
                        if line.startswith('VmRSS:'):
                            max_rss_kib = max(max_rss_kib, int(line.split()[1]))
                except FileNotFoundError:
                    raise AssertionError('native observer exited early')
            assert native.poll() is None and publisher.poll() is None
            for kind in ('publisher', 'client', 'service'):
                result = getattr(control, f'get_{kind}_names_and_types_by_node')(
                    'imu_input_diagnostics', '/')
                assert result == [], (kind, result)
            raw = []
            for line in (output / 'native.log').read_text().splitlines():
                if 'IMU_INPUT_DIAGNOSTICS ' in line:
                    raw.append(json.loads(line.split('IMU_INPUT_DIAGNOSTICS ', 1)[1]))
            assert len(raw) >= 3 and raw[-1]['count'] > 300, raw
            stats = [s['streams']['imu'] for s in samples if 'imu' in s['streams']]
            assert stalled and stats[-1]['count'] > 300
            assert max(s['wall_max_ns'] for s in stats) >= 290_000_000
            assert max(s['gap_max_ns'] for s in stats) >= 290_000_000
            report = dict(verdict='PASS', scope='synthetic250Hz on loopback; no physical devices',
                          native_max_rss_kib=max_rss_kib, native=raw, relay=samples,
                          no_native_publishers_clients_or_services=True)
    finally:
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=5)
        if executor is not None:
            executor.shutdown()
        for instance in (control, node):
            if instance is not None:
                instance.destroy_node()
        rclpy.try_shutdown()
    (output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: value for key, value in report.items() if key not in ('native', 'relay')}))


if __name__ == '__main__':
    main()
