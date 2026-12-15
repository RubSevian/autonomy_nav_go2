## @file test_ros_startup.py
# @brief Construct the real Jazzy node on an isolated DDS domain, without spinning.
"""Construct the real Jazzy node on an isolated DDS domain, without spinning.

No timers execute, no messages are published and no hardware nodes are started.
Unlike the launch contract test this exercises rclpy parameter declaration.
"""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import rclpy
from rclpy.node import Node
from launch import LaunchContext
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from go2_navigation_bridge import NavigationBridge


## @brief Group the ros startup regression cases and their isolated fixtures.
class RosStartupTest(unittest.TestCase):
    ## @brief Capture bridge parameters derived by the real launch function for the requested stage.
    # @param stage Explicit navigation launch stage whose derived bridge parameters are captured.
    # @return Result of `next((node['parameters'][0] for node in captured if node['executable'] ==
    #   'go2_navigation_bridge.py'))`.
    def parameters(self, stage):
        spec = importlib.util.spec_from_file_location(
            'startup_nav_launch', PACKAGE / 'launch/real_navigation.launch.py')
        launch = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch)
        source = PACKAGE.parents[1]
        packages = {
            'go2_navigation_bridge': PACKAGE,
            'local_planner': source / 'base_autonomy/local_planner',
        }
        captured = []
        with tempfile.TemporaryDirectory() as directory:
            calibration = Path(directory) / 'calibration.yaml'
            calibration.write_text(yaml.safe_dump(dict.fromkeys((
                'acc_bias_x', 'acc_bias_y', 'acc_bias_z', 'ang_bias_x',
                'ang_bias_y', 'ang_bias_z', 'ang_z2x_proj', 'ang_z2y_proj'), 0.)))
            context = LaunchContext()
            context.launch_configurations.update(
                stage=stage, observe_only='false', calibration_path=str(calibration),
                sensor_offset_x='', sensor_offset_y='',
                profile_path=str(PACKAGE / 'config/real_navigation.yaml'))
            with patch.object(launch, 'Node', side_effect=lambda **kw: captured.append(kw)), \
                    patch.object(launch, 'get_package_share_directory',
                                 side_effect=lambda name: str(packages[name])):
                launch._stack(context)
        return next(node['parameters'][0] for node in captured
                    if node['executable'] == 'go2_navigation_bridge.py')

    ## @brief Construct an isolated bridge and check resolved parameter immutability and readiness
    #   transport setup.
    # @param parameters Object exposing `items` used by this operation.
    def construct(self, parameters):
        created = []
        original_init = Node.__init__

        ## @brief Construct a ROS node through its original initializer and track it for guaranteed
        #   cleanup.
        # @param node Existing passive ROS node on which thermal/state subscriptions are created.
        # @param args Positional arguments forwarded to original_init.
        # @param kwargs Keyword arguments forwarded to original_init.
        def remember(node, *args, **kwargs):
            original_init(node, *args, **kwargs)
            created.append(node)

        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'params.yaml'
            config.write_text(yaml.safe_dump({'go2_navigation_bridge': {
                'ros__parameters': parameters}}))
            rclpy.init(args=['--ros-args', '--params-file', str(config)], domain_id=231)
            try:
                with patch.object(Node, '__init__', remember):
                    node = NavigationBridge()
                # Readiness transport exists, and all loaded settings remain immutable.
                self.assertEqual(node.typed_ready_pub.topic_name, '/go2/mission/readiness_typed')
                if node.local_route or node.far_route:
                    topics = {sub.topic_name for sub in node.subscriptions}
                    if parameters.get('room_navigation'):
                        self.assertIn('/go2/room/goal', topics)
                        self.assertNotIn('/goal_point', topics)
                    self.assertIn('/local_plan', topics)
                    self.assertNotIn('/path', topics)
                    self.assertNotIn('/local_path_constraint', topics)
                for name, value in parameters.items():
                    if not node.has_parameter(name):
                        continue  # Some settings apply only to stack/clock-aligned stages.
                    self.assertEqual(node.get_parameter(name).value, value, name)
                    if name != 'use_sim_time':  # rclpy owns this built-in parameter.
                        self.assertTrue(node.describe_parameter(name).read_only, name)
            finally:
                for node in created:
                    if hasattr(node, 'graph_snapshot'):
                        node.destroy_node()
                    else:
                        Node.destroy_node(node)
                rclpy.try_shutdown()

    ## @brief Verify actual constructor accepts every launch stage.
    def test_room_subscribes_only_to_validated_requests(self):
        self.construct(dict(self.parameters('far'), room_navigation=True))

    def test_actual_constructor_accepts_every_launch_stage(self):
        for stage in ('command_test', 'localization', 'local', 'far'):
            with self.subTest(stage=stage):
                self.construct(self.parameters(stage))

    ## @brief Verify missing settings fail with parameter name.
    def test_missing_settings_fail_with_parameter_name(self):
        for name in ('input_mode', 'local_route', 'command_timeout_s'):
            parameters = self.parameters('far')
            del parameters[name]
            with self.subTest(parameter=name), self.assertRaisesRegex(
                    ValueError, 'Missing configured NAV parameter: ' + name):
                self.construct(parameters)

    ## @brief Verify wrong parameter type fails.
    def test_wrong_parameter_type_fails(self):
        parameters = self.parameters('far')
        parameters['local_route'] = 'false'
        with self.assertRaises(rclpy.exceptions.InvalidParameterTypeException):
            self.construct(parameters)


if __name__ == '__main__':
    unittest.main()
