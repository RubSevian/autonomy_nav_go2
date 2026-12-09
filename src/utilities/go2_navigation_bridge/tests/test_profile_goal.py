## @file test_profile_goal.py
# @brief Exercise offline regressions for profile goal.
import copy
from pathlib import Path
import sys
import tempfile
import unittest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from navigation_profile import load_profile, component_parameters
from navigation_goal import GoalTracker
from navigation_gate import NavigationGate

## @brief Group the profile goal regression cases and their isolated fixtures.
class ProfileGoalTest(unittest.TestCase):
    ## @brief Verify optional input diagnostics reject invalid settings.
    def test_optional_input_diagnostics_reject_invalid_settings(self):
        source=Path(__file__).resolve().parents[1]/'config/real_navigation.yaml'
        profile=load_profile(source)
        for key,value in [('input_diagnostics_enabled',1),('input_diagnostics_enabled','false'),
                          ('input_diagnostics_period_s',True),('input_diagnostics_period_s',.49),
                          ('input_diagnostics_period_s',10.1),('input_diagnostics_period_s',float('nan'))]:
            invalid=copy.deepcopy(profile);invalid['sensors'][key]=value
            with tempfile.TemporaryDirectory() as directory:
                path=Path(directory)/'nav.yaml';path.write_text(yaml.safe_dump(invalid))
                with self.assertRaisesRegex(ValueError,'input_diagnostics'):load_profile(path)

    ## @brief Verify source motion profile survives checkout relocation.
    def test_source_motion_profile_survives_checkout_relocation(self):
        import shutil
        source = Path(__file__).resolve().parents[1] / 'config/real_navigation.yaml'
        raw = yaml.safe_load(source.read_text())
        linked = Path(raw['motion_limits_profile'])
        self.assertFalse(linked.is_absolute())
        expected = load_profile(source)
        with tempfile.TemporaryDirectory(prefix='relocated checkout ') as directory:
            moved = Path(directory) / 'repos/autonomy_nav_go2/src/utilities/go2_navigation_bridge/config/real_navigation.yaml'
            moved.parent.mkdir(parents=True)
            shutil.copyfile(source, moved)
            moved_limits = (moved.parent / linked).resolve()
            moved_limits.parent.mkdir(parents=True)
            shutil.copyfile((source.parent / linked).resolve(), moved_limits)
            self.assertEqual(load_profile(moved), expected)
            moved_limits.unlink()
            with self.assertRaises(FileNotFoundError):
                load_profile(moved)

    ## @brief Verify mission lease 500ms is independent of command and tf.
    def test_mission_lease_500ms_is_independent_of_command_and_tf(self):
        import json
        from mission_health import MissionHealth
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        b=profile['bridge']
        self.assertEqual(b['mission_health_timeout_s'],.5)
        self.assertEqual(b['tf_timeout_s'],2.)
        self.assertLessEqual(b['command_timeout_s'],.25)
        health=MissionHealth(b['mission_health_timeout_s']);health.graph([b'a'],1)
        message=dict(observed_ns=1_000_000_000,session_id='m',navigation_session_id='n',ready=True,physical=True)
        health.observe(json.dumps(message),b'a',1_000_000_001,'n')
        self.assertTrue(health.valid(1_300_000_000,'n'))
        self.assertTrue(health.valid(1_500_000_000,'n'))
        self.assertFalse(health.valid(1_501_000_000,'n'))
        # Duplicate handling is deliberately unchanged by this lease correction.
        health.observe(json.dumps(message),b'a',1_020_000_000,'n')
        self.assertFalse(health.valid(1_020_000_000,'n'))
        for value in (True,0.,.501,float('nan')):
            invalid=copy.deepcopy(profile);invalid['bridge']['mission_health_timeout_s']=value
            with tempfile.TemporaryDirectory() as directory:
                path=Path(directory)/'nav.yaml';path.write_text(yaml.safe_dump(invalid))
                with self.assertRaisesRegex(ValueError,'mission_health_timeout_s'):load_profile(path)

    ## @brief Verify profile speed is accepted by runtime gate.
    def test_profile_speed_is_accepted_by_runtime_gate(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        limits=tuple(profile['bridge'][k] for k in ('vx_limit','vy_limit','wz_limit'))
        self.assertEqual(NavigationGate(limits=limits).limits,(.35,.35,.35))
        import math
        self.assertAlmostEqual(math.radians(component_parameters(profile)['pathFollower']['maxYawRate']),.35)
        for sign in (-1,1):
            gate=NavigationGate('command_test',limits=limits)
            gate.locomotion(True,10.);gate.goal();gate.planner_active(True,10.)
            for name in ('path','stop'):gate.observe(name,True,10.)
            self.assertTrue(gate.accept((0.,0.,sign*.35),0.,'vehicle',10.))
            self.assertEqual(gate.output(10.),(0.,0.,sign*.35))
            self.assertTrue(gate.accept((0.,0.,sign*.9),0.,'vehicle',10.))
            self.assertAlmostEqual(gate.output(10.)[2],sign*.35)
            self.assertEqual(gate.output(10.251),(0.,0.,0.))
        for invalid in ((0,.1,.1),(.35,-1,.1),(.35,.1,float("nan"))):
            with self.assertRaises(ValueError):NavigationGate(limits=invalid)

    ## @brief Verify configured limits have no second numeric ceiling.
    def test_configured_limits_have_no_second_numeric_ceiling(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        profile['local'].update(max_speed_mps=.6,max_yaw_rate_rps=.8,max_accel_mps2=.4)
        profile['bridge'].update(vx_limit=.6,vy_limit=.6,wz_limit=.8,max_linear_speed=.6)
        with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
            yaml.safe_dump(profile,file);file.flush();loaded=load_profile(file.name)
        self.assertEqual(NavigationGate(limits=(.6,.6,.8),max_linear_speed=.6).limits,(.6,.6,.8))
        self.assertEqual(loaded['local']['max_speed_mps'],.6)

    ## @brief Verify nominal profile.
    def test_nominal_profile(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        self.assertEqual(profile['robot']['length_m'],.62)
        self.assertEqual(profile['local']['follower_motion_model'],'holonomic')
        params=component_parameters(profile)
        for name in ('localPlanner','pathFollower'):
            self.assertTrue(params[name]['twoWayDrive'])
        self.assertFalse(profile['local']['narrow_recovered_selection'])
        self.assertEqual(profile['calibration']['rotation_speed_rps'],.7)

    ## @brief Verify incompatible geometry and limits.
    def test_incompatible_geometry_and_limits(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        for section,key,value in [('calibration','rotation_speed_rps',0.),('calibration','rotation_speed_rps',2.),('robot','width_m',1.),('bridge','wz_limit',0),('bridge','vx_limit',0),('bridge','command_timeout_s',.5),('local','stop_distance_m',.3),('local','search_radius_m',float('nan')),('local','narrow_passage','false')]:
            changed=copy.deepcopy(profile);changed[section][key]=value
            with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
                yaml.safe_dump(changed,file);file.flush()
                with self.assertRaises(ValueError):load_profile(file.name)

    ## @brief Verify invalid pairing profile settings.
    def test_invalid_pairing_profile_settings(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        for key,value in [('tf_pair_history_s',.4),('tf_pair_max_samples',True),
                          ('tf_pair_max_samples',1.5),('tf_pair_max_samples',0),
                          ('tf_pair_position_tolerance_m',float('nan')),
                          ('tf_pair_quaternion_tolerance',0.)]:
            changed=copy.deepcopy(profile);changed['bridge'][key]=value
            with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
                yaml.safe_dump(changed,file);file.flush()
                with self.assertRaises(ValueError,msg=key):load_profile(file.name)

    ## @brief Verify invalid pointlio queue settings.
    def test_invalid_pointlio_queue_settings(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        for key,value in [('queues.lidar_subscription_depth',0),('queues.imu_subscription_depth',True),
                          ('queues.lidar_buffer_capacity',1),('queues.imu_buffer_capacity',4001),
                          ('timing.status_period_s',0.),('timing.warn_age_s',float('nan')),
                          ('odometry.max_publish_rate_hz',float('nan')),
                          ('odometry.max_publish_rate_hz',-1.),
                          ('timing.status_topic','/different_recorder_topic')]:
            changed=copy.deepcopy(profile);changed['nodes']['laserMapping'][key]=value
            with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
                yaml.safe_dump(changed,file);file.flush()
                with self.assertRaises(ValueError,msg=key):load_profile(file.name)

    ## @brief Verify duplicate cancel and new goal.
    def test_duplicate_cancel_and_new_goal(self):
        g=GoalTracker();self.assertTrue(g.accept((1.,0.,0.),'map',100,1.))
        self.assertFalse(g.accept((1.,0.,0.),'map',101,2.))
        self.assertEqual(g.revision,1)
        g.active();g.finish('CANCELLED',3.)
        g.reset();self.assertTrue(g.accept((1.,0.,0.),'map',200,4.))
        self.assertEqual(g.revision,2)

    ## @brief Verify pointlio unique initialization count.
    def test_pointlio_unique_initialization_count(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        self.assertEqual(component_parameters(profile)['laserMapping']['mapping.imu_init_samples'],100)
        for value in (0,-1,True,1.5,None):
            changed=copy.deepcopy(profile)
            changed['nodes']['laserMapping']['mapping.imu_init_samples']=value
            with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
                yaml.safe_dump(changed,file);file.flush()
                with self.assertRaises(ValueError):load_profile(file.name)

    ## @brief Verify invalid sensor time settings.
    def test_invalid_sensor_time_settings(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        edits=[('time_warmup_s',0.),('time_margin_s',float('nan')),('time_status_period_s',0.),
               ('time_min_cloud_samples',1.5),('time_min_imu_samples',True),
               ('time_max_age_s',profile['bridge']['sensor_timeout_s']+.1),('time_max_scan_duration_s',.5),
               ('time_status_topic','/utlidar/cloud'),('time_sensor_dropout_s',2.01),
               ('imu_yaw_correction_deg',float('nan')),('imu_yaw_correction_deg',True),
               ('imu_yaw_correction_deg',181.),('imu_alignment_mode','legacy_bias')]
        for key,value in edits:
            changed=copy.deepcopy(profile);changed['sensors'][key]=value
            with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
                yaml.safe_dump(changed,file);file.flush()
                with self.assertRaises(ValueError,msg=key):load_profile(file.name)

    ## @brief Verify no duplicate derived values or wrong sensor contract.
    def test_no_duplicate_derived_values_or_wrong_sensor_contract(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        edits=[('pathFollower','maxSpeed',.5),('pathFollower','sendSportCommand',True),
               ('pathFollower','speedDeadband',float('nan')),
               ('pathFollower','speedDeadband',-.01),
               ('pathFollower','speedDeadband',True),
               ('pathFollower','speedDeadband',profile['local']['max_speed_mps']),
               ('laserMapping','mapping.imu_en',False),('far_planner','robot_dim',.01),
               ('far_planner','opencv_threads',0),('far_planner','opencv_threads',True),
               ('far_planner','opencv_threads',17),
               ('terrainAnalysis','worldFrame','odom'),('laserMapping','mapping.extrinsic_R',[1.])]
        for section,key,value in edits:
            changed=copy.deepcopy(profile);changed['nodes'][section][key]=value
            with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
                yaml.safe_dump(changed,file);file.flush()
                with self.assertRaises(ValueError,msg=f'{section}.{key}'):load_profile(file.name)

    ## @brief Verify common values propagate without mutating source.
    def test_common_values_propagate_without_mutating_source(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        profile['robot']['sensor_offset_x_m']=.31
        profile['local']['goal_tolerance_m']=.3
        nodes=component_parameters(profile)
        self.assertAlmostEqual(nodes['pathFollower']['maxYawRate'],20.0535228296)
        self.assertEqual(nodes['localPlanner']['sensorOffsetX'],.31)
        self.assertEqual(nodes['pathFollower']['speedDeadband'],.02)
        self.assertEqual(nodes['far_planner']['sensor_offset_x'],.31)
        self.assertEqual(nodes['localPlanner']['goalCloseDis'],profile['local']['near_goal_distance_m'])
        self.assertEqual(nodes['pathFollower']['goalCloseDis'],profile['local']['near_goal_distance_m'])
        self.assertEqual(nodes['far_planner']['g_planner/converge_distance'],.3)
        self.assertNotIn('sensorOffsetX',profile['nodes']['localPlanner'])

    ## @brief Verify approach radius is independent of arrival and stop.
    def test_approach_radius_is_independent_of_arrival_and_stop(self):
        profile=load_profile(Path(__file__).resolve().parents[1]/'config/real_navigation.yaml')
        profile['local']['near_goal_distance_m']=.9
        nodes=component_parameters(profile)
        self.assertEqual(nodes['localPlanner']['goalCloseDis'],.9)
        self.assertEqual(nodes['pathFollower']['goalCloseDis'],.9)
        self.assertEqual(nodes['pathFollower']['stopDisThre'],.07)
        self.assertEqual(nodes['far_planner']['g_planner/converge_distance'],.10)
        goal=GoalTracker(profile['local']['goal_tolerance_m'])
        goal.accept((0.,0.,0.),'map',100,1.)
        goal.position(.35,0.,2.,True);goal.position(.35,0.,4.,True)
        self.assertNotEqual(goal.state,'SUCCEEDED')
        for value in (0.,.05,.1,float('nan'),True):
            changed=copy.deepcopy(profile);changed['local']['near_goal_distance_m']=value
            with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as file:
                yaml.safe_dump(changed,file);file.flush()
                with self.assertRaises(ValueError):load_profile(file.name)

    ## @brief Verify local arrival dwell and departure.
    def test_local_arrival_dwell_and_departure(self):
        g=GoalTracker();g.accept((1.,0.,0.),'map',100,1.)
        g.position(.8,0.,2.,True);g.position(.7,0.,2.4,True)
        self.assertEqual(g.state,'REQUESTED')
        g.position(.8,0.,3.,True);g.position(.8,0.,3.6,True)
        self.assertEqual(g.state,'SUCCEEDED')
        g.position(0.,0.,4.,True);self.assertEqual(g.state,'SUCCEEDED')

    ## @brief Verify local dwell restarts after readiness loss.
    def test_local_dwell_restarts_after_readiness_loss(self):
        g=GoalTracker();g.accept((1.,0.,0.),'map',100,1.)
        g.position(.9,0.,2.,True);g.position(.9,0.,2.4,False)
        g.position(.9,0.,3.,True)
        self.assertEqual(g.state,'REQUESTED')
        g.position(.9,0.,3.6,True)
        self.assertEqual(g.state,'SUCCEEDED')

    ## @brief Verify far requested vs adjusted and stale status.
    def test_far_requested_vs_adjusted_and_stale_status(self):
        g=GoalTracker();g.accept((1.,0.,0.),'map',100,1.)
        fields=dict(goal_original_x='1',goal_original_y='0',goal_original_z='0',reason_code='GOAL_REACHED')
        g.position(.5,0.,2.)
        self.assertFalse(g.far_status(fields,110,2.))
        g.position(.9,0.,3.)
        self.assertFalse(g.far_status(fields,99,3.))
        fields['goal_original_x']='2'
        self.assertFalse(g.far_status(fields,110,3.))
        fields['goal_original_x']='1';fields['reason_code']='ADJUSTED_GOAL_OUTSIDE_TOLERANCE'
        self.assertTrue(g.far_status(fields,110,3.))
        self.assertEqual(g.state,'STOPPED_ADJUSTED')

if __name__=='__main__':unittest.main()
