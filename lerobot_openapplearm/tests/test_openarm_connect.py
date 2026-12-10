"""Native OpenArm connection preserves zeros; calibration stays an explicit CLI action."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from lerobot.robots.openarm_follower import OpenArmFollower, OpenArmFollowerConfig
from lerobot.robots.openarm_follower.config_openarm_follower import OpenArmFollowerConfigBase
from lerobot.robots.bi_openarm_follower import BiOpenArmFollower, BiOpenArmFollowerConfig
from lerobot.teleoperators.openarm_leader import OpenArmLeader, OpenArmLeaderConfig
from lerobot.teleoperators.openarm_leader.config_openarm_leader import OpenArmLeaderConfigBase
from lerobot.teleoperators.bi_openarm_leader import BiOpenArmLeader, BiOpenArmLeaderConfig

from mock_devices import MockDamiaoMotorsBus


class CalibrationBus(MockDamiaoMotorsBus):
    """Public API double for exercising the unmodified native calibration methods."""

    def __init__(self, *args, calibration=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.calibration = calibration if calibration is not None else {}
        self.positions = dict.fromkeys(self.motors, 12.0)

    @property
    def is_calibrated(self):
        return bool(self.calibration)

    def write_calibration(self, calibration_dict, cache=True):
        self.log('write_calibration')
        if cache:
            self.calibration = calibration_dict

    def configure_motors(self):
        self.log('configure_motors')

    @contextlib.contextmanager
    def torque_disabled(self, motors=None):
        self.disable_torque(motors)
        try:
            yield
        finally:
            self.enable_torque(motors)


KINDS = ('openarm_leader', 'openarm_follower', 'bi_openarm_leader', 'bi_openarm_follower')


class NativeConnectTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='openarm-connect-')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        MockDamiaoMotorsBus.instances.clear()
        MockDamiaoMotorsBus.events.clear()
        for target in (
            'lerobot.teleoperators.openarm_leader.openarm_leader.DamiaoMotorsBus',
            'lerobot.robots.openarm_follower.openarm_follower.DamiaoMotorsBus',
        ):
            replacement = patch(target, CalibrationBus)
            replacement.start()
            self.addCleanup(replacement.stop)
        guard = patch('can.interface.Bus', side_effect=AssertionError('Physical CAN must not open'))
        guard.start()
        self.addCleanup(guard.stop)

    def configuration(self, kind, calibrated):
        folder = self.root / kind
        folder.mkdir(exist_ok=True)
        options = dict(id='test_arm', calibration_dir=folder)
        if kind.startswith('bi_'):
            base = OpenArmLeaderConfigBase if kind.endswith('leader') else OpenArmFollowerConfigBase
            options.update(left_arm_config=base(port='mock_left'), right_arm_config=base(port='mock_right'))
            cls, config_class = ((BiOpenArmLeader, BiOpenArmLeaderConfig) if kind.endswith('leader')
                                 else (BiOpenArmFollower, BiOpenArmFollowerConfig))
            paths = [folder / f'test_arm_{side}.json' for side in ('left', 'right')]
        else:
            options['port'] = 'mock_single'
            cls, config_class = ((OpenArmLeader, OpenArmLeaderConfig) if kind.endswith('leader')
                                 else (OpenArmFollower, OpenArmFollowerConfig))
            paths = [folder / 'test_arm.json']
        if calibrated:
            rows = {name: dict(id=index, drive_mode=0, homing_offset=0, range_min=-90, range_max=90)
                    for index, name in enumerate([*(f'joint_{i}' for i in range(1, 8)), 'gripper'], 1)}
            for path in paths:
                path.write_text(json.dumps(rows))
        return cls, config_class(**options), paths

    def device(self, kind, calibrated):
        cls, config, _ = self.configuration(kind, calibrated)
        obj = cls(config)
        self.addCleanup(lambda: obj.disconnect() if obj.is_connected else None)
        return obj

    def assert_no_zero(self, bus):
        self.assertFalse(any(call[0] == 'set_zero_position' for call in bus.calls))
        self.assertEqual(set(bus.positions.values()), {12.0})

    def test_saved_single_calibration_connects_without_prompt_or_zero(self):
        for kind in KINDS[:2]:
            with self.subTest(kind=kind):
                obj = self.device(kind, calibrated=True)
                with patch.object(obj, 'calibrate', side_effect=AssertionError('Implicit calibration')), \
                     patch('builtins.input', side_effect=AssertionError('Unexpected prompt')):
                    obj.connect()
                self.assertTrue(obj.is_connected)
                self.assert_no_zero(obj.bus)

    def test_missing_calibration_fails_before_bus_connect(self):
        for kind in KINDS:
            with self.subTest(kind=kind):
                obj = self.device(kind, calibrated=False)
                with self.assertRaisesRegex(RuntimeError, 'lerobot-calibrate'):
                    obj.connect()
                buses = (obj.left_arm.bus, obj.right_arm.bus) if kind.startswith('bi_') else (obj.bus,)
                for bus in buses:
                    self.assertFalse(bus.is_connected)
                    self.assertEqual(bus.calls, [])

    def test_calibration_connection_never_sets_zero_even_with_existing_file(self):
        for kind in KINDS:
            for calibrated in (False, True):
                with self.subTest(kind=kind, calibrated=calibrated):
                    obj = self.device(kind, calibrated)
                    with patch('builtins.input', side_effect=AssertionError('Unexpected prompt')):
                        obj.connect(calibrate=False)
                    buses = (obj.left_arm.bus, obj.right_arm.bus) if kind.startswith('bi_') else (obj.bus,)
                    for bus in buses:
                        self.assert_no_zero(bus)
                    obj.disconnect()

    def test_saved_bimanual_calibration_preserves_both_zeros(self):
        for kind in KINDS[2:]:
            with self.subTest(kind=kind):
                obj = self.device(kind, calibrated=True)
                with patch('builtins.input', side_effect=AssertionError('Unexpected prompt')):
                    obj.connect()
                self.assertTrue(obj.is_connected)
                self.assert_no_zero(obj.left_arm.bus)
                self.assert_no_zero(obj.right_arm.bus)

    def run_cli(self, kind, calibrated, recalibrate, save_to_flash=False):
        from lerobot.scripts.lerobot_calibrate import main
        _, config, paths = self.configuration(kind, calibrated)
        prefix = 'teleop' if kind.endswith('leader') else 'robot'
        args = ['lerobot-calibrate', f'--{prefix}.type={kind}', f'--{prefix}.id={config.id}',
                f'--{prefix}.calibration_dir={config.calibration_dir}']
        if kind.startswith('bi_'):
            args.extend([f'--{prefix}.left_arm_config.port=mock_left',
                         f'--{prefix}.right_arm_config.port=mock_right'])
        else:
            args.append(f'--{prefix}.port=mock_single')
        if save_to_flash:
            fields = ('left_arm_config.', 'right_arm_config.') if kind.startswith('bi_') else ('',)
            args.extend(f'--teleop.{field}save_to_flash=true' for field in fields)

        def answer(prompt):
            MockDamiaoMotorsBus.events.append(('ui', 'input', prompt))
            return 'c' if recalibrate and "type 'c'" in prompt else ''
        before = len(MockDamiaoMotorsBus.instances)
        with patch.object(sys, 'argv', args), patch('builtins.input', side_effect=answer), \
             patch('lerobot.scripts.lerobot_calibrate.init_logging'), contextlib.redirect_stdout(io.StringIO()):
            main()
        buses = MockDamiaoMotorsBus.instances[before:]
        self.assertEqual(len(buses), len(paths))
        for path in paths:
            self.assertEqual(len(json.loads(path.read_text())), 8)
        for bus in buses:
            self.assertFalse(bus.is_connected)
            self.assertFalse(bus.enabled)
        return buses

    def test_explicit_calibration_cli_still_sets_zero_and_saves(self):
        for kind in KINDS:
            with self.subTest(kind=kind):
                for bus in self.run_cli(kind, calibrated=False, recalibrate=False):
                    self.assertEqual(sum(call[0] == 'set_zero_position' for call in bus.calls), 1)
                    self.assertEqual(set(bus.positions.values()), {0.0})

    def test_cli_reusing_calibration_does_not_reset_zero(self):
        for kind in KINDS:
            with self.subTest(kind=kind):
                for bus in self.run_cli(kind, calibrated=True, recalibrate=False):
                    self.assert_no_zero(bus)

    def test_bimanual_flash_calibration_aligns_limits_and_saves_after_readback(self):
        for bus in self.run_cli('bi_openarm_leader', calibrated=True, recalibrate=True, save_to_flash=True):
            commands = [call[0] for call in bus.calls]
            self.assertEqual(bus.calls[0], ('connect', False))
            self.assertNotIn('enable_torque', commands)
            first_read, second_read = (i for i, name in enumerate(commands) if name == 'sync_read_all_states')
            self.assertLess(commands.index('check_dmh3510_mit_limits'), first_read)
            self.assertLess(first_read, commands.index('set_zero_position'))
            self.assertLess(commands.index('set_zero_position'), second_read)
            self.assertLess(second_read, commands.index('store_parameters'))
            self.assertLess(commands.index('store_parameters'), commands.index('write_calibration'))

    def test_flash_calibration_stops_when_gripper_does_not_reach_zero(self):
        original_zero = CalibrationBus.set_zero_position

        def incomplete_zero(bus, motors=None):
            original_zero(bus, motors)
            bus.frozen.add('gripper')
            bus.positions['gripper'] = 12.0

        with patch.object(CalibrationBus, 'set_zero_position', incomplete_zero):
            with self.assertRaisesRegex(RuntimeError, 'Flash not started.*gripper'):
                self.run_cli('openarm_leader', calibrated=True, recalibrate=True, save_to_flash=True)

        bus = MockDamiaoMotorsBus.instances[-1]
        self.assertFalse(bus.is_connected)
        self.assertFalse(any(call[0] in ('store_parameters', 'write_calibration') for call in bus.calls))

    def test_cli_recalibration_sets_zero_only_after_pose_confirmation(self):
        for kind in KINDS:
            with self.subTest(kind=kind):
                MockDamiaoMotorsBus.events.clear()
                for bus in self.run_cli(kind, calibrated=True, recalibrate=True):
                    self.assertEqual(sum(call[0] == 'set_zero_position' for call in bus.calls), 1)
                last_prompt = ''
                for _, action, *details in MockDamiaoMotorsBus.events:
                    if action == 'input':
                        last_prompt = details[0]
                    elif action == 'set_zero_position':
                        self.assertIn('Press ENTER when ready', last_prompt)
                        last_prompt = ''


if __name__ == '__main__':
    unittest.main()
