## @file navigation_profile.py
# @brief Validated source profile, independent of ROS and physical robot ownership.
"""Validated source profile, independent of ROS and physical robot ownership."""
import math
import copy
from pathlib import Path
import yaml


## @brief Read and validate the shared source navigation profile.
# @param path Input/output filesystem path used by the operation.
# @return `data`.
# @throws ValueError Raised with `'Navigation profile must be a mapping'`.
# @throws ValueError Raised with `f'{section}.{name} must be finite'`.
# @throws ValueError Raised with `f'{section}.{name} must be positive'`.
# @throws ValueError Raised with `'Invalid NAV linear norm limit'`.
# @throws ValueError Raised with `'Follower and bridge norm limits differ'`.
# @throws ValueError Raised with `'Invalid mission_health_timeout_s (maximum 0.5 s)'`.
# @throws ValueError Raised with `'Invalid progress noise bound'`.
# @throws ValueError Raised with `'Motion endpoint windows overlap'`.
# @throws ValueError Raised with `'Repetition excursion must leave the region'`.
# @throws ValueError Raised with `'Invalid repetition limit'`.
# @throws ValueError Raised with `'Goal waiting budget must exceed arrival confirmation time'`.
# @throws ValueError Raised with `'Invalid goal settling tolerance'`.
# @throws ValueError Raised with `'Calibration speed exceeds the original 1.396 rad/s scenario'`.
# @throws ValueError Raised with `'Acceptable arrival radius must cover desired accuracy'`.
# @throws ValueError Raised with `'Approach minimum exceeds planar command limits'`.
# @throws ValueError Raised with `'Localization recovery requires five new valid samples'`.
# @throws ValueError Raised with `'Path recovery timeout must be 10 seconds'`.
# @throws ValueError Raised with `'Invalid tf_timeout_s (maximum 2 seconds)'`.
# @throws ValueError Raised with `'TF pair history must cover tf_timeout_s'`.
# @throws ValueError Raised with `'TF pair history must cover sensor_timeout_s'`.
# @throws ValueError Raised with `'TF pair sample cap must be a positive integer'`.
# @throws ValueError Raised with `'Odometry subscription depth must be a positive integer'`.
# @throws ValueError Raised with `'Unknown follower motion model'`.
# @throws ValueError Raised with `name + ' must be a boolean'`.
# @throws ValueError Raised with `'This correspondence library profile requires path_scale=0.75'`.
# @throws ValueError Raised with `'Collision radius smaller than robot circumscribed radius'`.
# @throws ValueError Raised with `'Require stop_distance < goal_tolerance <= slow_distance'`.
# @throws ValueError Raised with `'Require near_goal_distance > goal_tolerance: approach must start
#   before arrival'`.
# @throws ValueError Raised with `'Command timeout exceeds existing R3 NAV contract (0.25 s)'`.
# @throws ValueError Raised with `'Follower limits exceed bridge limits'`.
# @throws ValueError Raised with `'input_diagnostics_enabled must be boolean'`.
# @throws ValueError Raised with `'input_diagnostics_period_s must be .5..10 seconds'`.
# @throws ValueError Raised with `'Unknown IMU transport mode'`.
# @throws ValueError Raised with `'Invalid sensor topic: ' + key`.
# @throws ValueError Raised with `'Sensor inputs/outputs must be distinct'`.
# @throws ValueError Raised with `'Sensor time parameter must be finite and positive: ' + key`.
# @throws ValueError Raised with `'Sensor time sample count must be a positive integer: ' + key`.
# @throws ValueError Raised with `'Sensor time margin + max scan duration must be smaller than max
#   age'`.
# @throws ValueError Raised with `'Sensor relay max age must not exceed bridge sensor timeout'`.
# @throws ValueError Raised with `'Sensor dropout must be between measurement age limit and 2
#   seconds'`.
# @throws ValueError Raised with `'Invalid sensor transform: ' + key`.
# @throws ValueError Raised with `'Unknown IMU alignment mode'`.
# @throws ValueError Raised with `'Invalid IMU yaw correction'`.
# @throws ValueError Raised with `'IMU yaw correction requires gravity_rotation mode'`.
# @throws ValueError Raised with `'IMU tilt must match the existing 15.1 degree calibration
#   routine'`.
# @throws ValueError Raised with `'Sensor filter bounds must contain three finite numbers'`.
# @throws ValueError Raised with `'Sensor filter min must be smaller than max'`.
# @throws ValueError Raised with `'Missing node parameter mapping: ' + name`.
# @throws ValueError Raised with `f'Invalid parameter {name}.{key}'`.
# @throws ValueError Raised with `'mapping.imu_init_samples must be a positive integer'`.
# @throws ValueError Raised with `'Invalid Point-LIO queue: ' + key`.
# @throws ValueError Raised with `'Invalid Point-LIO timing: ' + key`.
# @throws ValueError Raised with `'Invalid Point-LIO odometry.max_publish_rate_hz'`.
# @throws ValueError Raised with `'Invalid Point-LIO timing topic'`.
# @throws ValueError Raised with `'Recorder and Point-LIO timing topics must match'`.
# @throws ValueError Raised with `'FAR opencv_threads must be an integer in 1..16'`.
# @throws ValueError Raised with `'Invalid follower speedDeadband'`.
# @throws ValueError Raised with `'RL navigation requires Sport output disabled and continuously
#   refreshed paths'`.
# @throws ValueError Raised with `'Real stack requires Unitree handler, IMU and registered scans'`.
# @throws ValueError Raised with `'Invalid Point-LIO vector: ' + key`.
# @throws ValueError Raised with `'FAR parameter must be positive: ' + key`.
# @throws ValueError Raised with `'Invalid FAR approach parameter: ' + key`.
# @throws ValueError Raised with `'FAR continuation must have room beyond follower stop radius'`.
# @throws ValueError Raised with `'FAR clearance smaller than robot envelope'`.
# @throws ValueError Raised with `'Current real stack requires map world frame'`.
def load_profile(path):
    data = yaml.safe_load(Path(path).expanduser().read_text())
    if not isinstance(data, dict):
        raise ValueError('Navigation profile must be a mapping')
    if 'motion_limits_profile' in data:
        source=Path(data.pop('motion_limits_profile')).expanduser()
        if not source.is_absolute():source=Path(path).expanduser().parent/source
        limits=yaml.safe_load(source.read_text())['motion_limits']['full_navigation_mission']
        data['local'].update(max_speed_mps=limits['max_linear_speed'],max_yaw_rate_rps=limits['max_wz'],
                             max_accel_mps2=limits['max_linear_acceleration'])
        data['bridge'].update(vx_limit=limits['max_linear_speed'],vy_limit=limits['max_linear_speed'],
                              wz_limit=limits['max_wz'],max_linear_speed=limits['max_linear_speed'])
    data['local'].setdefault('goal_acceptable_m',data['local']['goal_tolerance_m'])
    data['local'].setdefault('min_approach_speed_mps',0.)
    fields = {
        'calibration': ('rotation_speed_rps',),
        'robot': ('length_m', 'width_m', 'sensor_offset_x_m', 'sensor_offset_y_m'),
        'local': ('search_radius_m', 'path_scale', 'max_speed_mps', 'max_yaw_rate_rps',
                  'max_accel_mps2', 'goal_tolerance_m', 'stop_distance_m', 'slow_distance_m', 'near_goal_distance_m'),
        'bridge': ('vx_limit', 'vy_limit', 'wz_limit', 'command_timeout_s', 'sensor_timeout_s',
                   'goal_dwell_s', 'goal_wait_budget_s', 'goal_progress_window_s', 'goal_progress_endpoint_s', 'goal_progress_route_tolerance_m', 'goal_progress_repeat_radius_m', 'goal_progress_repeat_excursion_m', 'goal_progress_repeat_limit', 'goal_settle_position_m', 'goal_settle_yaw_rad', 'tick_period_s', 'status_period_s', 'tf_check_period_s',
                   'graph_check_period_s', 'far_status_timeout_s', 'cancel_timeout_s', 'cancel_retry_s',
                   'tf_pair_history_s', 'tf_pair_position_tolerance_m', 'tf_pair_quaternion_tolerance'),
    }
    for section, names in fields.items():
        for name in names:
            value = data[section][name]
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f'{section}.{name} must be finite')
            if 'offset' not in name and value <= 0:
                raise ValueError(f'{section}.{name} must be positive')
    b=data['bridge']
    norm_limit=b.get('max_linear_speed',data['local']['max_speed_mps'])
    if type(norm_limit) not in (int,float) or not math.isfinite(norm_limit) or norm_limit<=0:
        raise ValueError('Invalid NAV linear norm limit')
    b['max_linear_speed']=norm_limit
    if norm_limit!=data['local']['max_speed_mps']:
        raise ValueError('Follower and bridge norm limits differ')
    mission_ttl=b.get('mission_health_timeout_s',.5)
    if type(mission_ttl) not in (int,float) or not math.isfinite(mission_ttl) or not 0<mission_ttl<=.5:
        raise ValueError('Invalid mission_health_timeout_s (maximum 0.5 s)')
    bound=b.get('goal_progress_noise_bound_m')
    if type(bound) not in (int,float) or not math.isfinite(bound) or bound<0:
        raise ValueError('Invalid progress noise bound')
    if b['goal_progress_window_s']<=2*b['goal_progress_endpoint_s']:
        raise ValueError('Motion endpoint windows overlap')
    if b['goal_progress_repeat_excursion_m']<=2*b['goal_progress_repeat_radius_m']:
        raise ValueError('Repetition excursion must leave the region')
    if type(b['goal_progress_repeat_limit']) is not int or not 2<=b['goal_progress_repeat_limit']<=20:
        raise ValueError('Invalid repetition limit')
    if data['bridge']['goal_wait_budget_s']<=data['bridge']['goal_dwell_s']:
        raise ValueError('Goal waiting budget must exceed arrival confirmation time')
    if data['bridge']['goal_settle_position_m']>=data['local']['goal_tolerance_m'] or data['bridge']['goal_settle_yaw_rad']>math.pi:
        raise ValueError('Invalid goal settling tolerance')
    if data['calibration']['rotation_speed_rps'] > 1.396:
        raise ValueError('Calibration speed exceeds the original 1.396 rad/s scenario')
    local, robot, bridge = data['local'], data['robot'], data['bridge']
    acceptable=local['goal_acceptable_m']; minimum=local['min_approach_speed_mps']
    if type(acceptable) not in (int,float) or not math.isfinite(acceptable) or acceptable<local['goal_tolerance_m']:
        raise ValueError('Acceptable arrival radius must cover desired accuracy')
    if type(minimum) not in (int,float) or not math.isfinite(minimum) or not 0<=minimum<=min(local['max_speed_mps'],bridge['vx_limit'],bridge['vy_limit']):
        raise ValueError('Approach minimum exceeds planar command limits')
    if type(bridge.get('localization_recovery_samples',5)) is not int or bridge.get('localization_recovery_samples',5)!=5:
        raise ValueError('Localization recovery requires five new valid samples')
    recovery_timeout=bridge.get('path_recovery_timeout_s',10.)
    if type(recovery_timeout) not in (int,float) or not math.isfinite(recovery_timeout) or recovery_timeout!=10.:
        raise ValueError('Path recovery timeout must be 10 seconds')
    tf_timeout=bridge.get('tf_timeout_s',bridge['sensor_timeout_s'])
    if type(tf_timeout) not in (int,float) or not math.isfinite(tf_timeout) or not 0<tf_timeout<=2.:
        raise ValueError('Invalid tf_timeout_s (maximum 2 seconds)')
    if bridge['tf_pair_history_s'] < tf_timeout:
        raise ValueError('TF pair history must cover tf_timeout_s')
    if bridge['tf_pair_history_s'] < bridge['sensor_timeout_s']:
        raise ValueError('TF pair history must cover sensor_timeout_s')
    if type(bridge['tf_pair_max_samples']) is not int or bridge['tf_pair_max_samples'] < 1:
        raise ValueError('TF pair sample cap must be a positive integer')
    if type(bridge['odometry_subscription_depth']) is not int or bridge['odometry_subscription_depth'] < 1:
        raise ValueError('Odometry subscription depth must be a positive integer')
    if local['follower_motion_model'] not in ('holonomic', 'unicycle'):
        raise ValueError('Unknown follower motion model')
    for name in ('narrow_passage', 'orientation_aware', 'narrow_recovered_selection'):
        if type(local[name]) is not bool:
            raise ValueError(name + ' must be a boolean')
    if local['path_scale'] != .75:
        raise ValueError('This correspondence library profile requires path_scale=0.75')
    if local['search_radius_m'] * local['path_scale'] < math.hypot(robot['length_m'], robot['width_m']) / 2:
        raise ValueError('Collision radius smaller than robot circumscribed radius')
    if not local['stop_distance_m'] < local['goal_tolerance_m'] <= local['slow_distance_m']:
        raise ValueError('Require stop_distance < goal_tolerance <= slow_distance')
    if local['near_goal_distance_m'] <= local['goal_tolerance_m']:
        raise ValueError('Require near_goal_distance > goal_tolerance: approach must start before arrival')
    if bridge['command_timeout_s'] > .25:
        raise ValueError('Command timeout exceeds existing R3 NAV contract (0.25 s)')
    if local['max_speed_mps'] > bridge['vx_limit'] or local['max_yaw_rate_rps'] > bridge['wz_limit']:
        raise ValueError('Follower limits exceed bridge limits')
    sensors, nodes = data['sensors'], data['nodes']
    if type(sensors.get('input_diagnostics_enabled', False)) is not bool:
        raise ValueError('input_diagnostics_enabled must be boolean')
    diagnostic_period = sensors.get('input_diagnostics_period_s', 1.)
    if (type(diagnostic_period) not in (int, float) or not math.isfinite(diagnostic_period)
            or not .5 <= diagnostic_period <= 10.):
        raise ValueError('input_diagnostics_period_s must be .5..10 seconds')
    if sensors.get('imu_transport_mode','ros_message') not in ('ros_message','projected_cdr'):
        raise ValueError('Unknown IMU transport mode')
    sensor_topics = ('raw_cloud_topic', 'raw_imu_topic', 'cloud_topic', 'raw_imu_output_topic',
                     'legacy_imu_output_topic', 'time_status_topic')
    for key in sensor_topics:
        topic = sensors[key]
        if not isinstance(topic, str) or not topic.startswith('/') or any(c.isspace() for c in topic):
            raise ValueError('Invalid sensor topic: ' + key)
    if len({sensors[key] for key in sensor_topics}) != len(sensor_topics):
        raise ValueError('Sensor inputs/outputs must be distinct')
    for key in ('time_warmup_s', 'time_margin_s', 'time_max_age_s', 'time_clock_jump_s',
                'time_max_scan_duration_s', 'time_status_period_s'):
        value = sensors[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('Sensor time parameter must be finite and positive: ' + key)
    for key in ('time_min_cloud_samples', 'time_min_imu_samples'):
        if type(sensors[key]) is not int or sensors[key] < 1:
            raise ValueError('Sensor time sample count must be a positive integer: ' + key)
    if sensors['time_margin_s'] + sensors['time_max_scan_duration_s'] >= sensors['time_max_age_s']:
        raise ValueError('Sensor time margin + max scan duration must be smaller than max age')
    if sensors['time_max_age_s'] > bridge['sensor_timeout_s']:
        raise ValueError('Sensor relay max age must not exceed bridge sensor timeout')
    dropout = sensors.get('time_sensor_dropout_s', 1.0)
    if (type(dropout) not in (int, float) or not math.isfinite(dropout)
            or not sensors['time_max_age_s'] <= dropout <= 2.0):
        raise ValueError('Sensor dropout must be between measurement age limit and 2 seconds')
    for key in ('cam_offset_m', 'cloud_pitch_rad', 'imu_pitch_rad', 'imu_yaw_rad', 'imu_tilt_deg'):
        if type(sensors[key]) not in (int, float) or not math.isfinite(sensors[key]):
            raise ValueError('Invalid sensor transform: ' + key)
    if sensors.get('imu_alignment_mode', 'legacy_bias') not in ('legacy_bias', 'gravity_rotation'):
        raise ValueError('Unknown IMU alignment mode')
    yaw = sensors.get('imu_yaw_correction_deg', 0.0)
    if (type(yaw) not in (int, float) or not math.isfinite(yaw) or not -180.0 <= yaw <= 180.0):
        raise ValueError('Invalid IMU yaw correction')
    if yaw != 0.0 and sensors.get('imu_alignment_mode', 'legacy_bias') != 'gravity_rotation':
        raise ValueError('IMU yaw correction requires gravity_rotation mode')
    if sensors['imu_tilt_deg'] != 15.1:
        raise ValueError('IMU tilt must match the existing 15.1 degree calibration routine')
    for key in ('self_filter_min_m', 'self_filter_max_m'):
        v = sensors[key]
        if not isinstance(v, list) or len(v) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in v):
            raise ValueError('Sensor filter bounds must contain three finite numbers')
    if any(a >= b for a,b in zip(sensors['self_filter_min_m'], sensors['self_filter_max_m'])):
        raise ValueError('Sensor filter min must be smaller than max')
    for name in ('localPlanner', 'pathFollower', 'terrainAnalysis', 'terrainAnalysisExt', 'laserMapping', 'far_planner', 'graph_decoder'):
        if not isinstance(nodes.get(name), dict):
            raise ValueError('Missing node parameter mapping: ' + name)
        for key,value in nodes[name].items():
            sequence = value if isinstance(value, list) else [value]
            if any(type(v) not in (int, float, str, bool) or type(v) in (int, float) and not math.isfinite(v) for v in sequence):
                raise ValueError(f'Invalid parameter {name}.{key}')
    follower, point, far = nodes['pathFollower'], nodes['laserMapping'], nodes['far_planner']
    init_samples = point.get('mapping.imu_init_samples')
    if type(init_samples) is not int or init_samples < 1:
        raise ValueError('mapping.imu_init_samples must be a positive integer')
    for key,minimum,maximum in [('queues.lidar_subscription_depth',1,2000),
                                ('queues.imu_subscription_depth',1,4000),
                                ('queues.lidar_buffer_capacity',2,200),
                                ('queues.imu_buffer_capacity',2,4000)]:
        if type(point.get(key)) is not int or not minimum <= point[key] <= maximum:
            raise ValueError('Invalid Point-LIO queue: ' + key)
    for key in ('timing.status_period_s','timing.warn_age_s'):
        if type(point.get(key)) not in (int,float) or not math.isfinite(point[key]) or point[key]<=0:
            raise ValueError('Invalid Point-LIO timing: ' + key)
    publication_rate=point.get('odometry.max_publish_rate_hz')
    if type(publication_rate) not in (int,float) or not math.isfinite(publication_rate) or not 0 <= publication_rate <= 1000:
        raise ValueError('Invalid Point-LIO odometry.max_publish_rate_hz')
    topic=point.get('timing.status_topic')
    if not isinstance(topic,str) or not topic.startswith('/') or any(c.isspace() for c in topic):
        raise ValueError('Invalid Point-LIO timing topic')
    if data['recording'].get('point_lio_timing_topic')!=topic:
        raise ValueError('Recorder and Point-LIO timing topics must match')
    if type(far.get('opencv_threads')) is not int or not 1 <= far['opencv_threads'] <= 16:
        raise ValueError('FAR opencv_threads must be an integer in 1..16')
    deadband = follower.get('speedDeadband', .02)
    if type(deadband) not in (int, float) or not math.isfinite(deadband) or not 0 <= deadband < local['max_speed_mps']:
        raise ValueError('Invalid follower speedDeadband')
    if follower['sendSportCommand'] is not False or follower['is_real_robot'] is not False or follower['allowStaticPath'] is not False:
        raise ValueError('RL navigation requires Sport output disabled and continuously refreshed paths')
    if point['preprocess.lidar_type'] != 5 or point['mapping.imu_en'] is not True or point['publish.scan_publish_en'] is not True:
        raise ValueError('Real stack requires Unitree handler, IMU and registered scans')
    for key,length in (('mapping.extrinsic_T',3), ('mapping.extrinsic_R',9), ('mapping.gravity',3), ('mapping.gravity_init',3)):
        if not isinstance(point[key],list) or len(point[key]) != length or any(type(v) not in (int,float) for v in point[key]):
            raise ValueError('Invalid Point-LIO vector: ' + key)
    for key in ('main_run_freq', 'vehicle_height', 'robot_dim', 'voxel_dim'):
        if type(far[key]) not in (int,float) or far[key] <= 0:
            raise ValueError('FAR parameter must be positive: ' + key)
    for key in ('goal_correction_stable_s','goal_continuation_margin_m'):
        if type(far.get(key)) not in (int,float) or not math.isfinite(far[key]) or far[key]<=0:
            raise ValueError('Invalid FAR approach parameter: '+key)
    if local['stop_distance_m']+far['goal_continuation_margin_m']>=local['goal_tolerance_m']:
        raise ValueError('FAR continuation must have room beyond follower stop radius')
    if far['robot_dim']/2 + far['voxel_dim'] < math.hypot(robot['length_m'],robot['width_m'])/2:
        raise ValueError('FAR clearance smaller than robot envelope')
    if any(nodes[name][key] != 'map' for name,key in (('terrainAnalysis','worldFrame'), ('terrainAnalysisExt','worldFrame'), ('far_planner','world_frame'), ('graph_decoder','world_frame'))):
        raise ValueError('Current real stack requires map world frame')
    # Reject duplicates instead of silently ignoring an operator's edit.
    component_parameters(data)
    return data


## @brief Derive shared node parameters from the validated source profile.
# @param data Validated common navigation profile with robot, local, sensor and explicit node
#   settings.
# @return Mapping containing `localPlanner`, `pathFollower`, `far_planner`, `laserMapping`.
def _derived_parameters(data):
    robot, local, sensors = data['robot'], data['local'], data['sensors']
    offsets = dict(sensorOffsetX=float(robot['sensor_offset_x_m']), sensorOffsetY=float(robot['sensor_offset_y_m']))
    speed = dict(maxSpeed=float(local['max_speed_mps']), autonomySpeed=float(local['max_speed_mps']))
    return {
        'localPlanner': dict(offsets, **speed, vehicleLength=float(robot['length_m']), vehicleWidth=float(robot['width_m']),
                             narrowFootprintLength=float(robot['length_m']), narrowFootprintWidth=float(robot['width_m']),
                             pathScale=float(local['path_scale']), minPathScale=float(local['path_scale']),
                             searchRadius=float(local['search_radius_m']), goalCloseDis=float(local['near_goal_distance_m']),
                             enableNarrowPassageMode=local['narrow_passage'], enableOrientationAwareCheck=local['orientation_aware'],
                             enableNarrowRecoveredSelection=local['narrow_recovered_selection']),
        'pathFollower': dict(offsets, **speed, maxYawRate=math.degrees(local['max_yaw_rate_rps']),
                             minApproachSpeed=float(local.get('min_approach_speed_mps',0.)),
                             maxAccel=float(local['max_accel_mps2']), stopDisThre=float(local['stop_distance_m']),
                             slowDwnDisThre=float(local['slow_distance_m']), goalCloseDis=float(local['near_goal_distance_m']),
                             followerMotionModel=local['follower_motion_model'], enableNarrowPassageMode=local['narrow_recovered_selection']),
        'far_planner': {'sensor_offset_x':offsets['sensorOffsetX'], 'sensor_offset_y':offsets['sensorOffsetY'],
                        'g_planner/converge_distance':float(local['goal_tolerance_m']),
                        'goal_follower_stop_distance_m':float(local['stop_distance_m']),
                        'goal_max_adjustment_m':float(data['nodes']['far_planner']['g_planner/goal_adjust_radius']),
                        'goal_correction_stable_distance_m':float(data['nodes']['far_planner']['voxel_dim'])/2},
        'laserMapping': {'common.lid_topic':sensors['cloud_topic'], 'common.imu_topic':sensors['raw_imu_output_topic']},
    }


## @brief Resolve shared settings once; no I/O, ROS or additional config files.
# @param data Validated navigation profile whose explicit node parameters override derived common
#   values.
# @return `result`.
# @throws ValueError Raised with `f'{name}: derived parameters must not be duplicated:
#   {sorted(overlap)}'`.
# @throws ValueError Raised with `'Real navigation requires use_sim_time=false'`.
def component_parameters(data):
    """Resolve shared settings once; no I/O, ROS or additional config files."""
    result = copy.deepcopy(data['nodes'])
    for name,parameters in _derived_parameters(data).items():
        overlap = parameters.keys() & result[name].keys()
        if overlap:
            raise ValueError(f'{name}: derived parameters must not be duplicated: {sorted(overlap)}')
        result[name].update(parameters)
    for parameters in result.values():
        if parameters.get('use_sim_time', False) is not False:
            raise ValueError('Real navigation requires use_sim_time=false')
        parameters['use_sim_time'] = False
    return result
