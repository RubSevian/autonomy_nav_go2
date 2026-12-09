## @file test_navigation_gate.py
# @brief Exercise offline regressions for navigation gate.
import sys
import unittest
from types import SimpleNamespace
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from navigation_gate import NavigationGate, ZERO
from navigation_contract import valid_cloud_layout, locomotion_ready

## @brief Group the navigation gate regression cases and their isolated fixtures.
class GateTest(unittest.TestCase):
    ## @brief Build a navigation gate with fresh synthetic sensors, authority, planner and goal
    #   evidence.
    # @param mode Explicit control/calibration mode selected before the relevant operation.
    # @return `g`.
    def ready(self, mode='command_test'):
        g=NavigationGate(mode, limits=(.2,.1,.1))
        g.locomotion(True,10.)
        for key in ('lidar','imu','odom','tf','path','stop'):g.observe(key,True,10.)
        g.planner_active(True,10.);g.goal()
        return g
    ## @brief Verify tf can be one second without relaxing other sensors.
    def test_tf_can_be_one_second_without_relaxing_other_sensors(self):
        g=NavigationGate('stack',tf_timeout=1., limits=(.2,.1,.1))
        for key in ('lidar','imu','odom'):g.observe(key,True,10.9)
        g.observe('tf',True,10.)
        self.assertTrue(g.localization_ready(10.999))
        self.assertFalse(g.localization_ready(11.001))
        for key in ('lidar','imu'):
            g=NavigationGate('stack',tf_timeout=1., limits=(.2,.1,.1))
            for name in ('lidar','imu','odom','tf'):g.observe(name,True,10.9)
            g.observe(key,True,10.)
            self.assertFalse(g.localization_ready(10.9))

    ## @brief Verify tf odom two seconds then immediate failure.
    def test_tf_odom_two_seconds_then_immediate_failure(self):
        g=NavigationGate('stack',sensor_timeout=1.,tf_timeout=2., limits=(.2,.1,.1))
        for key in ('odom','tf'):g.observe(key,True,100.)
        for key in ('lidar','imu'):g.observe(key,True,101.9)
        g.goal()
        self.assertTrue(g.localization_ready(101.999))
        self.assertTrue(g.localization_ready(102.))
        self.assertFalse(g.localization_ready(102.001))
        self.assertTrue(g.goal_invalidated)
        self.assertFalse(g.goal_received)
        self.assertEqual(g.output(102.001),ZERO)
        for key in ('odom','tf'):g.observe(key,True,102.1)
        self.assertTrue(g.localization_ready(102.1))
        self.assertFalse(g.goal_received)

    ## @brief Verify directions and clamp.
    def test_directions_and_clamp(self):
        for axis in range(3):
            for sign in (-1,1):
                g=self.ready();v=[0.,0.,0.];v[axis]=sign*9
                self.assertTrue(g.accept(v,0,'vehicle',10.))
                self.assertEqual(g.output(10.),tuple(sign*(.2,.1,.1)[i] if i==axis else 0. for i in range(3)))
    ## @brief Verify full lateral reverse and diagonal norm.
    def test_full_lateral_reverse_and_diagonal_norm(self):
        import math
        for command in ((0,.35,0),(-.35,0,0),(-.35,-.35,.1)):
            g=self.ready();g.limits=(.35,.35,.1);g.max_linear_speed=.35
            self.assertTrue(g.accept(command,0,'vehicle',10.))
            out=g.output(10.)
            self.assertAlmostEqual(math.hypot(*out[:2]),.35)
            ratios=[a/b for a,b in zip(out,command) if b]
            self.assertTrue(all(abs(r-ratios[0])<1e-12 for r in ratios))
            g.cancel();self.assertEqual(g.output(10.),ZERO)

    ## @brief Verify configured norm limit scales translation and yaw.
    def test_configured_norm_limit_scales_translation_and_yaw(self):
        import math
        for limit in (.15,.25,.35):
            g=self.ready();g.limits=(limit,limit,.35);g.max_linear_speed=limit
            self.assertTrue(g.accept((limit,limit,.2),0,'vehicle',10.))
            out=g.output(10.)
            self.assertAlmostEqual(math.hypot(*out[:2]),limit)
            self.assertAlmostEqual(out[0],limit/math.sqrt(2))
            self.assertAlmostEqual(out[2],.2/math.sqrt(2))

    ## @brief Verify header and receive deadline.
    def test_header_and_receive_deadline(self):
        g=self.ready();g.accept((.1,0,0),.2,'vehicle',10.)
        self.assertNotEqual(g.output(10.04),ZERO)
        self.assertEqual(g.output(10.06),ZERO)
    ## @brief Verify twist scaling preserves direction and curvature.
    def test_twist_scaling_preserves_direction_and_curvature(self):
        for v in ((.141,.141,.08),(-.141,.141,-.08),(.1,-.2,.3),(0.,0.,.4),(.03,.01,.02)):
            g=self.ready()
            self.assertTrue(g.accept(v,0,'vehicle',10.))
            out=g.output(10.)
            ratios=[a/b for a,b in zip(out,v) if b]
            self.assertTrue(all(abs(r-ratios[0])<1.e-12 for r in ratios))
            self.assertTrue(all(abs(a)<=limit for a,limit in zip(out,g.limits)))
        g=self.ready();g.accept((.141,.141,.08),0,'vehicle',10.)
        self.assertAlmostEqual(g.output(10.)[0],.1)
        self.assertAlmostEqual(g.output(10.)[1],.1)
    ## @brief Verify invalid revokes previous.
    def test_invalid_revokes_previous(self):
        for value,age,frame in [((float('nan'),0,0),0,'vehicle'),((.1,0,0),-.01,'vehicle'),((.1,0,0),.26,'vehicle'),((.1,0,0),0,'map')]:
            g=self.ready();g.accept((.1,0,0),0,'vehicle',10.)
            self.assertFalse(g.accept(value,age,frame,10.01));self.assertEqual(g.output(10.01),ZERO)
    ## @brief Verify cancel resume no replay.
    def test_cancel_resume_no_replay(self):
        g=self.ready();g.accept((.1,0,0),0,'vehicle',10.)
        g.cancel();self.assertEqual(g.output(10.),ZERO)
        self.assertFalse(g.accept((.1,0,0),0,'vehicle',10.))
        g.resume();self.assertEqual(g.output(10.),ZERO)
        self.assertTrue(g.accept((.1,0,0),0,'vehicle',10.01))
    ## @brief Verify sensor dropout not emergency.
    def test_sensor_dropout_not_emergency(self):
        for key in ('lidar','imu','odom','tf'):
            g=self.ready('stack');g.accept((.1,0,0),0,'vehicle',10.)
            g.observe(key,False,10.01);self.assertEqual(g.output(10.01),ZERO)
            g.observe(key,True,10.02);self.assertEqual(g.output(10.02),ZERO)
    ## @brief Verify stale localization.
    def test_stale_localization(self):
        g=self.ready('stack');g.locomotion(True,10.6);g.planner_active(True,10.6)
        self.assertFalse(g.localization_ready(10.6));self.assertEqual(g.output(10.6),ZERO)
    ## @brief Verify path stop and active.
    def test_path_stop_and_active(self):
        for kind in ('path','stop','active'):
            g=self.ready('stack');g.accept((.1,0,0),0,'vehicle',10.)
            if kind=='active':g.planner_active(False,10.01)
            else:g.observe(kind,False,10.01)
            self.assertEqual(g.output(10.01),ZERO)
    ## @brief Verify fsm not active.
    def test_fsm_not_active(self):
        g=self.ready();g.accept((.1,0,0),0,'vehicle',10.)
        g.locomotion(False,10.01);self.assertEqual(g.output(10.01),ZERO)
        g.locomotion(True,10.02);self.assertEqual(g.output(10.02),ZERO)
    ## @brief Verify readiness independent of leg activation.
    def test_readiness_independent_of_leg_activation(self):
        g=NavigationGate('command_test', limits=(.2,.1,.1));self.assertTrue(g.localization_ready(10.))
        self.assertFalse(g.accept((.1,0,0),0,'vehicle',10.))
    ## @brief Verify source age not renewed by receipt.
    def test_source_age_not_renewed_by_receipt(self):
        g=self.ready('stack')
        g.observe('odom',True,10.,.4)
        self.assertFalse(g.localization_ready(10.11))
    ## @brief Verify resume requires new goal and preserves external stop.
    def test_resume_requires_new_goal_and_preserves_external_stop(self):
        g=self.ready('stack');g.observe('stop',False,10.)
        g.cancel();g.resume()
        g.observe('path',True,10.01)
        self.assertFalse(g.enabled(10.01))
        g.goal();self.assertFalse(g.enabled(10.01))
        g.observe('stop',True,10.02);self.assertTrue(g.enabled(10.02))
    ## @brief Verify heartbeat must not be refreshed from cached intent.
    def test_heartbeat_must_not_be_refreshed_from_cached_intent(self):
        g=self.ready('stack')
        for name in ('lidar','imu','odom','tf','path'):g.observe(name,True,10.6)
        g.locomotion(True,10.6)
        self.assertFalse(g.enabled(10.6));self.assertEqual(g.block_reason,'planner_inactive')
    ## @brief Verify configured freshness applies to path heartbeat and locomotion.
    def test_configured_freshness_applies_to_path_heartbeat_and_locomotion(self):
        for stale,reason in [('path','path_unavailable'),('heartbeat','planner_inactive'),('locomotion','locomotion_not_active')]:
            g=NavigationGate('stack',sensor_timeout=.1, limits=(.2,.1,.1))
            for key in ('lidar','imu','odom','tf','path','stop'):g.observe(key,True,10.11)
            g.goal();g.locomotion(True,10.11);g.planner_active(True,10.11)
            self.assertTrue(g.enabled(10.11))
            if stale=='path':g.observe('path',True,10.)
            elif stale=='heartbeat':g.planner_active(True,10.)
            else:g.locomotion(True,10.)
            self.assertFalse(g.enabled(10.11));self.assertEqual(g.block_reason,reason)
    ## @brief Verify cloud layout rejects corrupt structure.
    def test_cloud_layout_rejects_corrupt_structure(self):
        fields=[SimpleNamespace(name=name,offset=i*4,datatype=7,count=1) for i,name in enumerate(('x','y','z','intensity','time'))]
        msg=SimpleNamespace(fields=fields,width=1,height=1,point_step=20,row_step=20,data=bytes(20))
        self.assertTrue(valid_cloud_layout(msg))
        msg.row_step=19;self.assertFalse(valid_cloud_layout(msg));msg.row_step=20
        fields[0].datatype=2;self.assertFalse(valid_cloud_layout(msg));fields[0].datatype=7
        fields[-1].offset=20;self.assertFalse(valid_cloud_layout(msg));fields[-1].offset=16
        fields[-1].name='t';self.assertFalse(valid_cloud_layout(msg));fields[-1].name='time'
        fields[-1].datatype=6;self.assertFalse(valid_cloud_layout(msg));fields[-1].datatype=7
        fields.append(fields[0]);self.assertFalse(valid_cloud_layout(msg))
    ## @brief Verify cancel rpc keeps one future and backs off.
    def test_cancel_rpc_keeps_one_future_and_backs_off(self):
        import ast
        source=ast.parse((Path(__file__).resolve().parents[1]/'scripts/go2_navigation_bridge.py').read_text())
        cls=next(n for n in source.body if isinstance(n,ast.ClassDef) and n.name == 'NavigationBridge')
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='cancel_far_tick')
        ns={'Trigger':SimpleNamespace(Request=lambda:None)}
        exec(compile(ast.fix_missing_locations(ast.Module(body=[method],type_ignores=[])),'<actual cancel_far_tick>','exec'),ns)
        sent=[];removed=[]
        ## @brief Record a single unresolved cancellation future to verify RPC backoff without
        #   duplicate requests.
        # @param request Unused compatibility argument accepted to match the existing callback,
        #   adapter or regression-fixture signature.
        # @return `future`.
        def send(request):
            future=SimpleNamespace(done=lambda:False);sent.append(future);return future
        state=SimpleNamespace(cancel_retry=.5,cancel_timeout=1.,far_cancel_future=None,far_cancel_pending=True,far_cancel_started=0.,far_cancel_retry_at=0.,far_cancel_client=SimpleNamespace(service_is_ready=lambda:True,call_async=send,remove_pending_request=removed.append))
        tick=ns['cancel_far_tick']
        tick(state,0.)
        for i in range(1,100):tick(state,i*.01)
        self.assertEqual(len(sent),1)
        tick(state,1.1);self.assertEqual(len(removed),1)
        tick(state,1.2);self.assertEqual(len(sent),1)
        tick(state,1.61);self.assertEqual(len(sent),2)
    ## @brief Verify unknown mode.
    def test_unknown_mode(self):
        with self.assertRaises(ValueError):NavigationGate('sim', limits=(.2,.1,.1))

## @brief Group the navigation gate regression cases and their isolated fixtures.
class LocomotionContractTest(unittest.TestCase):
    ## @brief Serialize valid locomotion readiness with explicit per-test field overrides.
    # @param changes Explicit field overrides applied to the synthetic status/goal fixture.
    # @return Result of `yaml.safe_dump(status)`.
    def payload(self, **changes):
        import yaml
        status = dict(state='ACTIVE', phase='RL_ZERO', output_enabled=True,
                      fault_latched=False, command_source='NAVIGATION')
        status.update(changes)
        return yaml.safe_dump(status)

    ## @brief Verify active navigation and remote are distinct.
    def test_active_navigation_and_remote_are_distinct(self):
        for phase in ('RL_ZERO', 'RL_ACTIVE'):
            self.assertTrue(locomotion_ready(self.payload(phase=phase)))
            self.assertFalse(locomotion_ready(self.payload(phase=phase, command_source='REMOTE')))

    ## @brief Verify each readiness condition can revoke.
    def test_each_readiness_condition_can_revoke(self):
        for changes in (dict(state='STANDBY'), dict(phase='HOLDING'),
                        dict(output_enabled=False), dict(fault_latched=True)):
            with self.subTest(changes=changes):
                self.assertFalse(locomotion_ready(self.payload(**changes)))

    ## @brief Verify malformed missing fields and unsafe tags revoke.
    def test_malformed_missing_fields_and_unsafe_tags_revoke(self):
        for payload in ('', 'null', '[]', '42', '{}', '{state: ACTIVE}',
                        '{broken:', '!!python/object/apply:builtins.str [123]'):
            with self.subTest(payload=payload):
                self.assertFalse(locomotion_ready(payload))

    ## @brief Verify safe python fallback preserves contract.
    def test_safe_python_fallback_preserves_contract(self):
        import yaml
        from unittest.mock import patch
        with patch('navigation_contract._SAFE_LOADER', yaml.SafeLoader):
            self.assertTrue(locomotion_ready(self.payload()))
            self.assertFalse(locomotion_ready(self.payload(fault_latched=True)))

if __name__=='__main__':unittest.main()
