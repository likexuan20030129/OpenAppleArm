"""Read native OpenArm zero records without changing SI coordinates or hardware zeros."""
from dataclasses import asdict
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from lerobot.utils.constants import HF_LEROBOT_CALIBRATION
from lerobot_robot_openapplearm.config_robot import OpenAppleArmRobotConfig
from lerobot_robot_openapplearm.motor_bus import BusConfig
from lerobot_robot_openapplearm.robot import OpenAppleArmRobot
from lerobot_teleoperator_openapplearm.config_teleoperator import OpenAppleArmTeleoperatorConfig
from lerobot_teleoperator_openapplearm.teleoperator import OpenAppleArmTeleoperator
from mock_devices import MockDamiaoMotorsBus


def native_rows():
    return {name: dict(id=index, drive_mode=0, homing_offset=0, range_min=-90, range_max=90)
            for index, name in enumerate([*(f'joint_{i}' for i in range(1, 8)), 'gripper'], 1)}


class OfficialCalibrationTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='official-openarm-calibration-')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        replacement = patch('lerobot_robot_openapplearm.motor_bus.DamiaoMotorsBus', MockDamiaoMotorsBus)
        replacement.start()
        self.addCleanup(replacement.stop)
        guard = patch('can.interface.Bus', side_effect=AssertionError('Physical CAN must not open'))
        guard.start()
        self.addCleanup(guard.stop)

    def config(self, leader=False, sides=('left', 'right')):
        config_class = OpenAppleArmTeleoperatorConfig if leader else OpenAppleArmRobotConfig
        folder = self.root / ('leader' if leader else 'follower')
        folder.mkdir(exist_ok=True)
        return config_class(calibration_dir=folder, buses={
            side: BusConfig(backend='mock', channel='mock_'+side, allow_motion=True) for side in sides})

    def save(self, config, sides=('left', 'right'), rows=None):
        for side in sides:
            path = config.calibration_dir / f'{config.id}_{side}.json'
            path.write_text(json.dumps(rows if rows is not None else native_rows()))

    def device(self, config, leader=False):
        cls = OpenAppleArmTeleoperator if leader else OpenAppleArmRobot
        obj = cls(config)
        self.addCleanup(obj.disconnect)
        return obj

    def test_defaults_use_official_directories_and_shared_id_stems(self):
        robot = OpenAppleArmRobotConfig()
        leader = OpenAppleArmTeleoperatorConfig()
        self.assertEqual(robot.id, 'my_openarm_follower')
        self.assertEqual(leader.id, 'my_openarm_leader')
        self.assertEqual(robot.calibration_dir, HF_LEROBOT_CALIBRATION / 'robots/openarm_follower')
        self.assertEqual(leader.calibration_dir, HF_LEROBOT_CALIBRATION / 'teleoperators/openarm_leader')
        self.assertEqual(robot.calibration_format, 'lerobot')
        self.assertEqual(leader.calibration_format, 'lerobot')

    def test_native_records_keep_configured_signs_offsets_models_and_limits(self):
        for leader in (False, True):
            with self.subTest(leader=leader):
                config = self.config(leader)
                config.joints['left_joint_1'].direction = -1
                config.joints['left_joint_1'].offset_rad = .3
                before = {n: asdict(spec) for n, spec in config.joints.items()}
                self.save(config)
                obj = self.device(config, leader)
                self.assertTrue(obj.is_calibrated)
                self.assertEqual({n: asdict(spec) for n, spec in obj._joint_specs.items()}, before)
                self.assertEqual(obj._joint_specs['left_joint_4'].min_rad, 0.)
                self.assertGreater(obj._joint_specs['left_joint_4'].max_rad, 2.)
                self.assertEqual(len(obj._calibration_rows), 16)

    def test_single_side_uses_the_same_bimanual_file_naming(self):
        for leader in (False, True):
            config = self.config(leader, ('right',))
            self.save(config, ('right',))
            obj = self.device(config, leader)
            self.assertTrue(obj.is_calibrated)
            self.assertEqual(obj.calibration_paths, {'right': config.calibration_dir / f'{config.id}_right.json'})
            self.assertEqual(len(obj._calibration_rows), 8)

    def test_missing_side_cannot_be_replaced_by_mock_backend_or_other_side(self):
        for leader in (False, True):
            config = self.config(leader)
            self.save(config, ('left',))
            if leader:
                config.allow_missing_signals = False
            obj = self.device(config, leader)
            self.assertFalse(obj.is_calibrated)
            with self.assertRaisesRegex(RuntimeError, f'{config.id}_right.json'):
                obj.connect()
            self.assertTrue(all(not bus.enabled_by_us for bus in obj.buses.values()))

    def test_unpaired_legacy_file_does_not_imply_both_sides_were_calibrated(self):
        config = self.config()
        old = config.calibration_dir / f'{config.id}.json'
        old.write_text(json.dumps(native_rows()))
        original = old.read_bytes()
        obj = self.device(config)
        self.assertFalse(obj.is_calibrated)
        self.assertEqual(old.read_bytes(), original)
        self.assertEqual(list(config.calibration_dir.glob('*.json')), [old])

    def test_wrong_motor_id_and_nondefault_native_mapping_are_rejected(self):
        config = self.config()
        for field, value in (('id', 9), ('drive_mode', 1), ('homing_offset', 100)):
            with self.subTest(field=field):
                rows = native_rows()
                rows['joint_1'][field] = value
                self.save(config, rows=rows)
                with self.assertRaisesRegex(ValueError, 'mismatch|nondefault'):
                    OpenAppleArmRobot(config)

    def test_loading_and_passive_connection_do_not_write_files_or_zero_motors(self):
        for leader in (False, True):
            config = self.config(leader)
            self.save(config)
            before = {path.name: path.read_bytes() for path in config.calibration_dir.glob('*.json')}
            obj = self.device(config, leader)
            obj.connect(calibrate=False)
            obj.disconnect()
            self.assertEqual({path.name: path.read_bytes() for path in config.calibration_dir.glob('*.json')}, before)
            for bus in obj.buses.values():
                self.assertTrue(all(call[0] in ('connect', 'read', 'sync_read_all_states', 'disconnect')
                                    for call in bus.native.calls))

    def test_plugin_cannot_overwrite_native_files_with_si_calibration(self):
        for leader in (False, True):
            config = self.config(leader)
            self.save(config)
            obj = self.device(config, leader)
            with self.assertRaisesRegex(RuntimeError, 'native|openarm_follower'):
                obj.calibrate()
            with self.assertRaisesRegex(RuntimeError, 'read-only'):
                obj._save_calibration()
            self.assertFalse((config.calibration_dir / f'{config.id}.json').exists())


if __name__ == '__main__':
    unittest.main()
