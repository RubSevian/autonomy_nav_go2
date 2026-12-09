## @file test_profile_install.py
# @brief Exercise CMake profile generation using temporary package copies.
"""Exercise CMake profile generation using temporary package copies."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import yaml

PACKAGE = Path(__file__).resolve().parents[1]


## @brief Group the profile install regression cases and their isolated fixtures.
class ProfileInstallTest(unittest.TestCase):
    ## @brief Create the isolated Profile Install Test regression inputs before execution.
    # @details Updates stored `directory`, `source`, `build`, `profile`, `original`, `line`.
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='nav profile install ')
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.source = self.directory / 'source'
        self.build = self.directory / 'build'
        shutil.copytree(PACKAGE, self.source,
                        ignore=shutil.ignore_patterns('__pycache__', '.pytest_cache'))
        self.profile = self.source / 'config/real_navigation.yaml'
        self.original = self.profile.read_text()
        self.line = next(line for line in self.original.splitlines()
                         if line.startswith('motion_limits_profile:'))
        self.limits = self.directory / 'shared limits.yaml'
        self.limits.write_text('motion_limits: {}\n')

    ## @brief Replace the temporary profile's motion-limit path and capture CMake configuration
    #   output.
    # @param value Operand used in `'motion_limits_profile: ' + value`.
    # @return Result of `subprocess.run(['cmake', '-S', str(self.source), '-B', str(self.build),
    #   '-DBUILD_TESTING=OFF'], capture_output=True, text=True)`.
    def configure(self, value):
        self.profile.write_text(self.original.replace(
            self.line, 'motion_limits_profile: ' + value))
        return subprocess.run(['cmake', '-S', str(self.source), '-B', str(self.build),
                               '-DBUILD_TESTING=OFF'], capture_output=True, text=True)

    ## @brief Verify paths and comments preserve profile.
    def test_paths_and_comments_preserve_profile(self):
        relative = os.path.relpath(self.limits, self.profile.parent)
        for value in (str(self.limits), json.dumps(str(self.limits)),
                      str(self.limits) + ' # shared profile', json.dumps(relative)):
            with self.subTest(value=value):
                result = self.configure(value)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                expected = yaml.safe_load(self.original)
                expected['motion_limits_profile'] = str(self.limits)
                generated = yaml.safe_load((self.build / 'real_navigation.yaml').read_text())
                self.assertEqual(generated, expected)

    ## @brief Verify invalid source fails configuration.
    def test_invalid_source_fails_configuration(self):
        for value in ('/missing/go2-profile.yaml', '[invalid, path]'):
            with self.subTest(value=value):
                result = self.configure(value)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('Cannot prepare navigation profile', result.stderr)

    ## @brief Verify incremental build regenerates edited profile.
    def test_incremental_build_regenerates_edited_profile(self):
        result = self.configure(json.dumps(str(self.limits)))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        edited = yaml.safe_load(self.profile.read_text())
        edited['local']['goal_tolerance_m'] = .12
        self.profile.write_text(yaml.safe_dump(edited, sort_keys=False))
        result = subprocess.run(['cmake', '--build', str(self.build), '--parallel', '1',
                                 '--target', 'imu_input_diagnostics'], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        generated = yaml.safe_load((self.build / 'real_navigation.yaml').read_text())
        self.assertEqual(generated['local']['goal_tolerance_m'], .12)


if __name__ == '__main__':
    unittest.main()
