#!/usr/bin/env python
## @file transform_everything.py
# @brief Transform real LiDAR/IMU samples while preserving acquisition and clock evidence.
from copy import deepcopy
import json
import os
import signal
import time

from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Vector3
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from std_msgs.msg import String
import yaml

from .bounded_time_alignment import BoundedConfig
from .bounded_time_alignment import BoundedTimeAlignment
from .bounded_time_alignment import finite_imu_fields
from .imu_alignment import GravityAlignment
from .imu_cdr import ImuCdr
from .point_records import PointRecords
from .relay_diagnostics import RelayDiagnostics
from .time_alignment import AlignmentConfig
from .time_alignment import SensorTimeAlignment


# Quaternion convention in ROS messages is [x, y, z, w].  Keeping these small
# helpers local avoids undeclared pip dependencies (tf_transformations and
# transforms3d) on the Jetson image.
## @brief Construct an XYZW quaternion from roll/pitch/yaw angles in radians.
# @param roll Roll angle in radians for the requested Cartesian orientation.
# @param pitch Pitch angle in radians for the requested Cartesian orientation.
# @param yaw Heading angle in radians in the associated map/vehicle frame.
# @return Result of `np.array([sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp *
#   sy - sr * sp * cy, cr * cp * cy + sr * sp * sy])`.
def quaternion_from_euler(roll, pitch, yaw):
    cr, sr = np.cos(roll * 0.5), np.sin(roll * 0.5)
    cp, sp = np.cos(pitch * 0.5), np.sin(pitch * 0.5)
    cy, sy = np.cos(yaw * 0.5), np.sin(yaw * 0.5)
    return np.array(
        [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ]
    )


## @brief Compose the supplied XYZW rotations using quaternion multiplication.
# @param first Already-received first sample; retained as part of the bounded batch.
# @param second Second quaternion in the explicitly ordered rotation composition.
# @return Result of `np.array([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 +
#   z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2])`.
def quaternion_multiply(first, second):
    x1, y1, z1, w1 = first
    x2, y2, z2, w2 = second
    return np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ]
    )


## @brief Conjugate an XYZW quaternion to reverse its unit rotation.
# @param quaternion XYZW rotation quaternion used by the existing transform formula.
# @return Result of `np.array([-x, -y, -z, w])`.
def quaternion_conjugate(quaternion):
    x, y, z, w = quaternion
    return np.array([-x, -y, -z, w])


## @brief Construct a homogeneous rotation matrix from an XYZW quaternion.
# @param quaternion XYZW rotation quaternion used by the existing transform formula.
# @return Depending on the accepted/rejected branch: `np.eye(...)`, `np.array(...)`.
def quaternion_matrix(quaternion):
    x, y, z, w = quaternion
    norm = x * x + y * y + z * z + w * w
    if norm < np.finfo(float).eps:
        return np.eye(3)
    x, y, z, w = np.array([x, y, z, w]) / np.sqrt(norm)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


## @brief Relay original LiDAR/IMU samples with configured frame corrections and bounded
#   common-clock evidence.
class Repuber(Node):
    ## @brief Declare sensor/clock settings and create original-sample subscriptions, relays and
    #   diagnostics.
    # @throws ValueError Raised with `'input_diagnostics_enabled must be boolean'`.
    # @throws ValueError Raised with `'input_diagnostics_period_s must be .5..10 seconds'`.
    # @throws ValueError Raised with `'imu_subscription_depth must be positive integer'`.
    # @throws ValueError Raised with `'unknown imu_transport_mode'`.
    # @throws ValueError Raised with `'unknown time alignment variant'`.
    # @throws ValueError Raised with `'calibration YAML must contain a mapping'`.
    # @throws ValueError Raised with `'imu_alignment_mode must be legacy_bias or
    #   gravity_rotation'`.
    # @throws ValueError Raised with `'IMU yaw correction requires gravity_rotation mode'`.
    def __init__(self):
        super().__init__('sensor_transformer')

        ## @brief Declare a relay parameter and read its resolved value.
        # @param name Stable identifier used in configuration lookup or diagnostics.
        # @param default Declared default parameter value used if no explicit ROS override is
        #   supplied.
        # @return `self.declare_parameter(name, default).value`.
        def param(name, default):
            return self.declare_parameter(name, default).value

        diagnostics_enabled = param('input_diagnostics_enabled', False)
        diagnostics_period = param('input_diagnostics_period_s', 1.0)
        if type(diagnostics_enabled) is not bool:
            raise ValueError('input_diagnostics_enabled must be boolean')
        if (type(diagnostics_period) not in (int, float)
                or not np.isfinite(diagnostics_period) or not .5 <= diagnostics_period <= 10.):
            raise ValueError('input_diagnostics_period_s must be .5..10 seconds')
        self.input_diagnostics = RelayDiagnostics(diagnostics_period) if diagnostics_enabled else None
        ## @brief Wrap a relay callback with optional input diagnostics while preserving its
        #   underlying operation.
        # @param name Stable identifier used in configuration lookup or diagnostics.
        # @param callback Existing callback to invoke with the original input sample.
        # @return `self.input_diagnostics.wrap(name, callback) if self.input_diagnostics else
        #   callback`.
        def measured(name, callback):
            return self.input_diagnostics.wrap(name, callback) if self.input_diagnostics else callback

        # Default events only log incompatibility warnings, but add waitables to
        # every 250 Hz executor pass. Sample validation/clock guards stay intact.
        sub_events = SubscriptionEventCallbacks(use_default_callbacks=False)
        pub_events = PublisherEventCallbacks(use_default_callbacks=False)

        imu_depth = param('imu_subscription_depth', 64)
        if type(imu_depth) is not int or imu_depth < 1:
            raise ValueError('imu_subscription_depth must be positive integer')
        self.imu_transport_mode = param('imu_transport_mode', 'ros_message')
        if self.imu_transport_mode not in ('ros_message', 'projected_cdr'):
            raise ValueError('unknown imu_transport_mode')
        self.imu_cdr = ImuCdr()
        self._imu_receive = measured('imu', self.imu_callback)
        self.imu_sub = self.create_subscription(
            Imu,
            param('raw_imu_topic', '/utlidar/imu'),
            self.imu_batch_callback,
            QoSProfile(depth=imu_depth, reliability=ReliabilityPolicy.BEST_EFFORT),
            raw=self.imu_transport_mode == 'projected_cdr',
            event_callbacks=sub_events,
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2,
            param('raw_cloud_topic', '/utlidar/cloud'),
            measured('cloud', self.cloud_callback),
            qos_profile_sensor_data,
            event_callbacks=sub_events,
        )

        self.imu_raw_pub = self.create_publisher(
            Imu, param('raw_imu_output_topic', '/utlidar/transformed_raw_imu'), 50,
            event_callbacks=pub_events,
        )
        self.imu_pub = self.create_publisher(
            Imu, param('legacy_imu_output_topic', '/utlidar/transformed_imu'), 50,
            event_callbacks=pub_events,
        )
        self.cloud_pub = self.create_publisher(
            PointCloud2, param('cloud_topic', '/utlidar/transformed_cloud'), 50,
            event_callbacks=pub_events,
        )

        self.imu_stationary_list = []

        variant = param('time_alignment_variant', 'bounded_common_v1')
        if variant not in ('fixed', 'bounded_common_v1'):
            raise ValueError('unknown time alignment variant')
        config_type, clock_type = (
            (BoundedConfig, BoundedTimeAlignment)
            if variant == 'bounded_common_v1'
            else (AlignmentConfig, SensorTimeAlignment)
        )
        self.time_alignment = clock_type(
            config_type(
                **{key: param('time_' + key, value) for key, value in vars(config_type()).items()}
            )
        )
        self.time_status_pub = self.create_publisher(
            String, param('time_status_topic', '/utlidar/time_alignment'), 1,
            event_callbacks=pub_events,
        )
        self.create_timer(
            param('time_status_period_s', 0.1 if variant == 'bounded_common_v1' else 1.0),
            self.publish_time_status,
        )
        self._time_state = self.time_alignment.state

        self.cam_offset = param('cam_offset_m', 0.046825)
        self.imu_tilt = param('imu_tilt_deg', 15.1) / 180 * 3.1415926

        self.declare_parameter('calibration_path', '')
        calibration_path = self.get_parameter('calibration_path').value
        calib_data = {
            'acc_bias_x': 0.0,
            'acc_bias_y': 0.0,
            'acc_bias_z': 0.0,
            'ang_bias_x': 0.0,
            'ang_bias_y': 0.0,
            'ang_bias_z': 0.0,
            'ang_z2x_proj': 0.15,
            'ang_z2y_proj': -0.28,
        }
        if not calibration_path:
            calibration_path = os.path.join(os.path.expanduser('~'), 'Desktop/imu_calib_data.yaml')
        try:
            with open(calibration_path, 'r', encoding='utf-8') as calib_file:
                loaded_calib_data = yaml.safe_load(calib_file) or {}
            if not isinstance(loaded_calib_data, dict):
                raise ValueError('calibration YAML must contain a mapping')
            calib_data.update(loaded_calib_data)
            self.get_logger().info(f'Loaded IMU calibration: {calibration_path}')
        except (OSError, ValueError, yaml.YAMLError) as error:
            self.get_logger().warn(f'Using default IMU calibration: {error}')

        self.acc_bias_x = calib_data['acc_bias_x']
        self.acc_bias_y = calib_data['acc_bias_y']
        self.acc_bias_z = calib_data['acc_bias_z']
        self.ang_bias_x = calib_data['ang_bias_x']
        self.ang_bias_y = calib_data['ang_bias_y']
        self.ang_bias_z = calib_data['ang_bias_z']
        self.ang_z2x_proj = calib_data['ang_z2x_proj']
        self.ang_z2y_proj = calib_data['ang_z2y_proj']
        mode = param('imu_alignment_mode', 'legacy_bias')
        if mode not in ('legacy_bias', 'gravity_rotation'):
            raise ValueError('imu_alignment_mode must be legacy_bias or gravity_rotation')
        yaw_correction = param('imu_yaw_correction_deg', 0.0)
        if mode == 'legacy_bias' and yaw_correction != 0.0:
            raise ValueError('IMU yaw correction requires gravity_rotation mode')
        self.gravity_alignment = (
            GravityAlignment(calib_data, yaw_correction_deg=yaw_correction)
            if mode == 'gravity_rotation' else None
        )
        if self.gravity_alignment is not None:
            self.get_logger().info(
                'IMU gravity_rotation: tilt %.2f deg, yaw-spin residual %.2f deg, z bias %.4f m/s^2, yaw correction %+.2f deg'
                % (self.gravity_alignment.tilt_deg, self.gravity_alignment.spin_residual_deg,
                   self.gravity_alignment.acc_z_bias, self.gravity_alignment.yaw_correction_deg))

        self.body2cloud_trans = TransformStamped()
        self.body2cloud_trans.header.stamp = self.get_clock().now().to_msg()
        self.body2cloud_trans.header.frame_id = 'body'
        self.body2cloud_trans.child_frame_id = 'utlidar_lidar_1'
        self.body2cloud_trans.transform.translation.x = 0.0
        self.body2cloud_trans.transform.translation.y = 0.0
        self.body2cloud_trans.transform.translation.z = 0.0
        quat = quaternion_from_euler(0, param('cloud_pitch_rad', 2.87820258505555555556), 0)
        self.body2cloud_trans.transform.rotation.x = quat[0]
        self.body2cloud_trans.transform.rotation.y = quat[1]
        self.body2cloud_trans.transform.rotation.z = quat[2]
        self.body2cloud_trans.transform.rotation.w = quat[3]

        self.body2imu_trans = TransformStamped()
        self.body2imu_trans.header.stamp = self.get_clock().now().to_msg()
        self.body2imu_trans.header.frame_id = 'body'
        self.body2imu_trans.child_frame_id = 'utlidar_imu_1'
        self.body2imu_trans.transform.translation.x = 0.0
        self.body2imu_trans.transform.translation.y = 0.0
        self.body2imu_trans.transform.translation.z = 0.0
        quat = quaternion_from_euler(
            0, param('imu_pitch_rad', 2.87820258505555555556), param('imu_yaw_rad', 3.14159265358)
        )
        self.body2imu_trans.transform.rotation.x = quat[0]
        self.body2imu_trans.transform.rotation.y = quat[1]
        self.body2imu_trans.transform.rotation.z = quat[2]
        self.body2imu_trans.transform.rotation.w = quat[3]
        # Geometry and calibration are constructor-owned for this session.
        self._cloud_rotation = quaternion_matrix(
            np.array(
                [
                    self.body2cloud_trans.transform.rotation.x,
                    self.body2cloud_trans.transform.rotation.y,
                    self.body2cloud_trans.transform.rotation.z,
                    self.body2cloud_trans.transform.rotation.w,
                ]
            )
        )
        self._cloud_translation = np.array(
            [
                self.body2cloud_trans.transform.translation.x,
                self.body2cloud_trans.transform.translation.y,
                self.body2cloud_trans.transform.translation.z,
            ]
        )
        self._imu_rotation = np.array(
            [
                self.body2imu_trans.transform.rotation.x,
                self.body2imu_trans.transform.rotation.y,
                self.body2imu_trans.transform.rotation.z,
                self.body2imu_trans.transform.rotation.w,
            ]
        )
        self._imu_cos, self._imu_sin = np.cos(self.imu_tilt), np.sin(self.imu_tilt)

        minimum = param('self_filter_min_m', [-0.7, -0.3, -0.6])
        maximum = param('self_filter_max_m', [-0.1, 0.3, 0.0])
        self.x_filter_min, self.y_filter_min, self.z_filter_min = minimum
        self.x_filter_max, self.y_filter_max, self.z_filter_max = maximum
        self.z_filter_min -= self.cam_offset
        self.z_filter_max -= self.cam_offset

    ## @brief Test a point against the configured axis-aligned exclusion box.
    # @param point Metric point coordinates checked against the configured axis-aligned
    #   sensor-frame filter box.
    # @return `is_in_box`.
    def is_in_filter_box(self, point):
        # Check if the point is in the filter box
        is_in_box = (
            point[0] > self.x_filter_min
            and point[0] < self.x_filter_max
            and point[1] > self.y_filter_min
            and point[1] < self.y_filter_max
            and point[2] > self.z_filter_min
            and point[2] < self.z_filter_max
        )
        return is_in_box

    ## @brief Map and transform a real LiDAR scan while preserving per-point acquisition evidence.
    # @param data Original PointCloud2 message whose raw records, source timing and field layout
    #   are retained.
    # @details Invokes `self.cloud_pub.publish` on the owned/configured resources.
    def cloud_callback(self, data):
        receive_ros_ns = self.get_clock().now().nanoseconds
        receive_mono_ns = time.monotonic_ns()
        if self.input_diagnostics:
            self.input_diagnostics.observe_header(
                'cloud', data.header.stamp.sec * 1_000_000_000 + data.header.stamp.nanosec)
        points = pc2.read_points(data)
        if points.dtype.names is None or not {'x', 'y', 'z', 'time'}.issubset(points.dtype.names):
            self.get_logger().error('Dropping cloud with no x/y/z/time point fields')
            return
        point_times = points['time']
        if not np.isfinite(point_times).all() or (point_times < 0).any():
            self.get_logger().error('Dropping cloud with invalid relative point times')
            return
        span_ns = int(np.ceil(float(point_times.max()) * 1e9)) if points.size else 0
        mapped_ns = self.map_sensor_stamp(
            'cloud', data.header.stamp, receive_ros_ns, receive_mono_ns, span_ns
        )
        if mapped_ns is None:
            return
        header = deepcopy(data.header)
        header.stamp = Time(nanoseconds=mapped_ns).to_msg()
        header.frame_id = 'body'
        if points.size == 0:
            elevated_cloud = pc2.create_cloud(header, data.fields, [], point_step=data.point_step)
            self.cloud_pub.publish(elevated_cloud)
            return

        # Keep the structured PointCloud2 dtype intact: LiDAR ring/time fields
        # must not be coerced to a common float array by NumPy.
        # Copy complete records. A structured NumPy copy/index operation only
        # copies named fields and can leave padding uninitialized. Unitree/PCL
        # records include homogeneous-coordinate bytes outside PointFields.
        records = PointRecords(points)
        transformed_points = records.points
        if isinstance(self.time_alignment, BoundedTimeAlignment):
            source_ns = data.header.stamp.sec * 1000000000 + data.header.stamp.nanosec
            transformed_points['time'] = self.time_alignment.map_relative_times(
                source_ns, point_times
            )
        xyz = np.column_stack((points['x'], points['y'], points['z']))
        valid_xyz = np.isfinite(xyz).all(axis=1)
        xyz = xyz @ self._cloud_rotation.T + self._cloud_translation
        xyz[:, 2] -= self.cam_offset
        transformed_points['x'] = xyz[:, 0]
        transformed_points['y'] = xyz[:, 1]
        transformed_points['z'] = xyz[:, 2]
        in_filter_box = (
            (transformed_points['x'] > self.x_filter_min)
            & (transformed_points['x'] < self.x_filter_max)
            & (transformed_points['y'] > self.y_filter_min)
            & (transformed_points['y'] < self.y_filter_max)
            & (transformed_points['z'] > self.z_filter_min)
            & (transformed_points['z'] < self.z_filter_max)
        )
        transformed_points = records.select(valid_xyz & ~in_filter_box)

        # read_points retains the input record size, including trailing padding.
        # Unitree points can occupy 32 bytes even when the last field ends at 28.
        elevated_cloud = pc2.create_cloud(
            header, data.fields, transformed_points, point_step=data.point_step
        )
        elevated_cloud.is_dense = bool(data.is_dense and valid_xyz.all())

        self.cloud_pub.publish(elevated_cloud)

    ## @brief Publish the current clock-alignment diagnostic snapshot.
    # @details Invokes `self.time_status_pub.publish` on the owned/configured resources.
    def publish_time_status(self):
        if isinstance(self.time_alignment, BoundedTimeAlignment):
            self.time_alignment.check_health(time.monotonic_ns())
        snapshot = self.time_alignment.status()
        self.report_time_transition(snapshot)
        if self.input_diagnostics:
            snapshot['relay_diagnostics'] = self.input_diagnostics.snapshot()
        snapshot['imu_transport'] = dict(mode=self.imu_transport_mode, **self.imu_cdr.status())
        snapshot['snapshot_mono_ns'] = time.monotonic_ns()
        self.time_status_pub.publish(String(data=json.dumps(snapshot)))

    ## @brief Map an original ROS sensor header through the configured bounded clock model.
    # @param stream Original input stream identity associated with the source timestamp.
    # @param stamp Original source timestamp or fixture stamp in the same units as its paired
    #   samples.
    # @param receive_ros_ns ROS-clock receipt timestamp in nanoseconds; distinct from source
    #   acquisition time.
    # @param receive_mono_ns Host-monotonic receipt timestamp in nanoseconds.
    # @param span_ns Acquisition span in nanoseconds from the supplied sample start.
    # @return Result of `self.map_sensor_values(stream, stamp.sec, stamp.nanosec, receive_ros_ns,
    #   receive_mono_ns, span_ns)`.
    def map_sensor_stamp(self, stream, stamp, receive_ros_ns, receive_mono_ns, span_ns=0):
        return self.map_sensor_values(
            stream, stamp.sec, stamp.nanosec, receive_ros_ns, receive_mono_ns, span_ns
        )

    ## @brief Map original sensor seconds/nanoseconds while retaining receipt-clock evidence.
    # @param stream Original input stream identity passed into the common sensor-to-host clock
    #   mapper.
    # @param sec Original source timestamp's integer whole-second component.
    # @param nanosec Original source timestamp's integer fractional component within [0,
    #   1000000000).
    # @param receive_ros_ns ROS-clock receipt timestamp in nanoseconds; distinct from source
    #   acquisition time.
    # @param receive_mono_ns Host-monotonic receipt timestamp in nanoseconds.
    # @param span_ns Acquisition span in nanoseconds from the supplied sample start.
    # @return `mapped`.
    def map_sensor_values(self, stream, sec, nanosec, receive_ros_ns, receive_mono_ns, span_ns=0):
        source_ns = sec * 1000000000 + nanosec
        if sec < 0 or not 0 <= nanosec < 1000000000:
            source_ns = 0
        mapped = self.time_alignment.map_stamp(
            stream, source_ns, receive_ros_ns, receive_mono_ns, span_ns
        )
        if self.time_alignment.state != self._time_state:
            self.report_time_transition(self.time_alignment.status())
        return mapped

    ## @brief Report only meaningful clock-alignment state/reason changes.
    # @param snapshot Clock-alignment diagnostic snapshot whose state transition is reported.
    # @details Updates stored `_time_state`.
    def report_time_transition(self, snapshot):
        state = snapshot['state']
        if state == self._time_state:
            return
        self._time_state = state
        message = 'Sensor time alignment: ' + json.dumps(snapshot)
        if state in ('DEGRADED', 'FAULT'):
            self.get_logger().error(message)
        else:
            self.get_logger().info(message)

    ## @brief Rotate one measured vector using the configured quaternion.
    # @param vector Original three-axis vector in the incoming message frame.
    # @param rotation XYZW quaternion rotating the original message vector into the configured
    #   output frame.
    # @return `ret_vec`.
    def transform_vector(self, vector, rotation):
        # Transform a vector using a given quaternion rotation
        q_vector = [vector.x, vector.y, vector.z, 0.0]
        q_rotated = quaternion_multiply(
            quaternion_multiply(rotation, q_vector), quaternion_conjugate(rotation)
        )

        ret_vec = Vector3()
        ret_vec.x = q_rotated[0]
        ret_vec.y = q_rotated[1]
        ret_vec.z = q_rotated[2]
        return ret_vec

    ## @brief Consume a bounded queued IMU batch through the original measured callback.
    # @param data Already received first raw IMU sample, retained with its original receipt
    #   metadata before bounded draining.
    # @param info Original ROS middleware message information associated with the received sample.
    # @return Result of `drain_imu(self.imu_sub, data, info, self._imu_receive)`.
    def imu_batch_callback(self, data, info):
        from .imu_batch import drain_imu
        return drain_imu(self.imu_sub, data, info, self._imu_receive)

    ## @brief Bias-correct and rotate one IMU sample using the qualified original timestamp.
    # @param data Original raw/message IMU sample decoded or projected while retaining its source
    #   identity.
    # @details Invokes `self.imu_raw_pub.publish`, `self.imu_pub.publish` on the owned/configured
    #   resources.
    def imu_callback(self, data):
        sec, nanosec, orientation, angular, acceleration = self.imu_cdr.read(data)
        if self.input_diagnostics:
            self.input_diagnostics.observe_header('imu', sec * 1_000_000_000 + nanosec)
        if isinstance(self.time_alignment, BoundedTimeAlignment):
            values = angular + acceleration + orientation
            if not finite_imu_fields(values):
                self.time_alignment._drop('imu', 'invalid_imu_fields')
                return
        mapped_ns = self.map_sensor_values(
            'imu', sec, nanosec, self.get_clock().now().nanoseconds, time.monotonic_ns()
        )
        if mapped_ns is None:
            return
        transformed_orientation = quaternion_multiply(self._imu_rotation, orientation)

        x = angular[0]
        y = -angular[1]
        z = -angular[2]

        x2 = self._imu_cos * x - self._imu_sin * z
        y2 = y
        z2 = self._imu_sin * x + self._imu_cos * z

        acc_x = acceleration[0]
        acc_y = -acceleration[1]
        acc_z = -acceleration[2]

        acc_x2 = self._imu_cos * acc_x - self._imu_sin * acc_z
        acc_y2 = acc_y
        acc_z2 = self._imu_sin * acc_x + self._imu_cos * acc_z
        if self.gravity_alignment is not None:
            x2, y2, z2 = self.gravity_alignment.gyro(x2, y2, z2)
            calibrated_acc = self.gravity_alignment.accel(acc_x2, acc_y2, acc_z2)
        else:
            x2 -= self.ang_bias_x
            y2 -= self.ang_bias_y
            z2 -= self.ang_bias_z
            x2 += self.ang_z2x_proj * z2
            y2 += self.ang_z2y_proj * z2
            calibrated_acc = (
                acc_x2 - self.acc_bias_x,
                acc_y2 - self.acc_bias_y,
                acc_z2 - self.acc_bias_z,
            )
        if self.imu_transport_mode == 'projected_cdr' and self.imu_cdr.template is not None:
            self.imu_raw_pub.publish(
                self.imu_cdr.encode(
                    mapped_ns, transformed_orientation, (x2, y2, z2), calibrated_acc
                )
            )
            if self.imu_pub.get_subscription_count():
                self.imu_pub.publish(
                    self.imu_cdr.encode(mapped_ns, (0.0, 0.0, 0.0, 1.0), (x2, y2, z2), (0.0, 0.0, 0.0))
                )
            return
        transformed_angular_velocity = Vector3()
        transformed_angular_velocity.x = x2
        transformed_angular_velocity.y = y2
        transformed_angular_velocity.z = z2
        transformed_linear_acceleration = Vector3()
        transformed_linear_acceleration.x = calibrated_acc[0]
        transformed_linear_acceleration.y = calibrated_acc[1]
        transformed_linear_acceleration.z = calibrated_acc[2]

        transformed_imu = Imu()
        transformed_imu.header.stamp = Time(nanoseconds=mapped_ns).to_msg()
        transformed_imu.header.frame_id = 'body'
        transformed_imu.orientation.x = transformed_orientation[0]
        transformed_imu.orientation.y = transformed_orientation[1]
        transformed_imu.orientation.z = transformed_orientation[2]
        transformed_imu.orientation.w = transformed_orientation[3]
        transformed_imu.angular_velocity = transformed_angular_velocity
        transformed_imu.linear_acceleration = transformed_linear_acceleration

        self.imu_raw_pub.publish(transformed_imu)
        if not self.imu_pub.get_subscription_count():
            return

        transformed_imu.orientation.x = 0.0
        transformed_imu.orientation.y = 0.0
        transformed_imu.orientation.z = 0.0
        transformed_imu.orientation.w = 1.0

        transformed_imu.linear_acceleration.x = 0.0
        transformed_imu.linear_acceleration.y = 0.0
        transformed_imu.linear_acceleration.z = 0.0

        self.imu_pub.publish(transformed_imu)


## @brief Spin the original-sample sensor relay with explicit signal handling and bounded DDS
#   cleanup.
# @param args Optional command-line argument list passed to rclpy initialization.
# @details Invokes `worker.start` on the owned/configured resources.
def main(args=None):
    import os
    import sys
    import threading
    from rclpy.signals import SignalHandlerOptions
    stopping=False
    ## @brief Mark relay shutdown requested and interrupt its ROS spin loop.
    # @param unused Unused compatibility argument accepted to match the existing callback, adapter
    #   or regression-fixture signature.
    def interrupt(*unused):
        nonlocal stopping
        stopping=True
        raise KeyboardInterrupt
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,interrupt)
    signal.signal(signal.SIGTERM,interrupt)
    transform_node=None
    try:
        transform_node=Repuber()
        rclpy.spin(transform_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        signal.signal(signal.SIGTERM,signal.SIG_IGN)
        outcome=[]
        ## @brief Destroy the relay node and record whether ROS context cleanup succeeds.
        def cleanup():
            try:
                if transform_node is not None:transform_node.destroy_node()
                rclpy.try_shutdown();outcome.append(True)
            except Exception:outcome.append(False)
        worker=threading.Thread(target=cleanup,daemon=True)
        worker.start();worker.join(5.)
        if not outcome or not outcome[0] or worker.is_alive():
            print('Sensor relay DDS cleanup timed out or failed',file=sys.stderr,flush=True)
            os._exit(70)
        if stopping:
            sys.stdout.flush();sys.stderr.flush();os._exit(0)


if __name__ == '__main__':
    main()
