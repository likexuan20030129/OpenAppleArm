"""Fake-leader integration boundaries; physical motors are never opened."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml

from fake_leader import ConstantLeaderConfig
from mock_devices import MockDamiaoMotorsBus as Fake
from record_with_fake_leader import (
    DEFAULT_CONFIG, load_follower, main, make_parser, make_targets,
    mock_follower, read_startup, recording_config,
)
from lerobot.teleoperators import make_teleoperator_from_config
from lerobot_robot_openapplearm.config_robot import JOINT_NAMES, OpenAppleArmRobotConfig
from lerobot_robot_openapplearm.robot import OpenAppleArmRobot


class FakeLeaderRecordTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.config = load_follower(DEFAULT_CONFIG)
        Fake.instances.clear()
        Fake.events.clear()

    def test_factory_makes_a_software_only_leader(self):
        targets = {f"{name}.pos": 0.0 for name in JOINT_NAMES}
        leader = make_teleoperator_from_config(ConstantLeaderConfig(targets=targets))
        with self.assertRaises(RuntimeError):
            leader.get_action()
        leader.connect()
        self.assertEqual(leader.action_features, dict.fromkeys(targets, float))
        action = leader.get_action()
        self.assertEqual(action, targets)
        action["left_joint_1.pos"] = 1
        self.assertEqual(leader.get_action(), targets)
        leader.disconnect()
        self.assertEqual(Fake.instances, [])

    def test_follower_matches_production_joint_and_controller_defaults(self):
        default = OpenAppleArmRobotConfig()
        self.assertEqual(self.config.joints, default.joints)
        self.assertEqual(self.config.buses, default.buses)
        for field in ("id", "calibration_format", "calibration_dir", "kp", "kd",
                      "kp_overrides", "kd_overrides", "max_target_step_rad"):
            self.assertEqual(getattr(self.config, field), getattr(default, field))

    def test_existing_full_config_preserves_custom_mapping_and_gains(self):
        data = yaml.safe_load(DEFAULT_CONFIG.read_text())
        data["robot"].update(kp=7.0, kd=0.3)
        data["robot"]["buses"]["left"]["channel"] = "can2"
        data["teleop"] = {"type": "unused_real_leader"}
        path = self.root / "production.yaml"
        path.write_text(yaml.safe_dump(data))
        cfg = load_follower(path)
        self.assertEqual((cfg.kp, cfg.kd), (7.0, 0.3))
        self.assertEqual(cfg.buses["left"].channel, "can2")

    def test_readonly_preflight_never_enables_even_mock_motors(self):
        cfg = mock_follower(self.config, self.root)
        positions = read_startup(cfg)
        self.assertEqual(set(positions), {f"{name}.pos" for name in JOINT_NAMES})
        for native in Fake.instances:
            self.assertFalse(native.is_connected)
            self.assertTrue(all(c[0] in ("connect", "read", "disconnect") for c in native.calls))
            self.assertEqual(native.calls[0], ("connect", False))
            self.assertEqual(native.calls[-1], ("disconnect", False))

    def test_missing_right_record_fails_before_can_and_keeps_legacy_file(self):
        cfg = copy.deepcopy(self.config)
        cfg.calibration_dir = self.root
        rows = {name: {"id": i, "drive_mode": 0, "homing_offset": 0,
                       "range_min": -90, "range_max": 90}
                for i, name in enumerate([*(f"joint_{j}" for j in range(1, 8)), "gripper"], 1)}
        left = self.root / f"{cfg.id}_left.json"
        legacy = self.root / f"{cfg.id}.json"
        left.write_text(json.dumps(rows))
        legacy.write_text(json.dumps(rows))
        before = {p.name: p.read_bytes() for p in self.root.glob("*.json")}
        with patch("lerobot_robot_openapplearm.motor_bus.DamiaoMotorsBus", Fake), \
             patch.object(Fake, "connect", side_effect=AssertionError("CAN must not open")):
            with self.assertRaisesRegex(RuntimeError, "Missing follower calibration files") as error:
                read_startup(cfg)
        message = str(error.exception)
        self.assertIn(f"{cfg.id}_right.json", message)
        self.assertNotIn(left.name, message)
        self.assertIn("cannot automatically replace", message)
        self.assertTrue(all(not native.calls for native in Fake.instances))
        self.assertEqual({p.name: p.read_bytes() for p in self.root.glob("*.json")}, before)

    def test_preflight_rejects_near_zero_negative_j4_without_enabling(self):
        cfg = mock_follower(self.config, self.root)
        cfg.cameras = {}
        probe = OpenAppleArmRobot(cfg)
        probe.buses["right"].native.positions["right_joint_4"] = -0.4
        with patch("record_with_fake_leader.OpenAppleArmRobot", return_value=probe):
            with self.assertRaisesRegex(ValueError, "right_joint_4: startup pose -0.4000 deg"):
                read_startup(cfg)
        for native in Fake.instances:
            self.assertFalse(native.is_connected)
            self.assertFalse(native.enabled)
            self.assertTrue(all(c[0] in ("connect", "read", "disconnect") for c in native.calls))

    def test_zero_targets_keep_all_sixteen_position_features(self):
        positions = {f"{name}.pos": 0.0 for name in JOINT_NAMES}
        targets = make_targets(self.config, positions, "zero")
        self.assertEqual(targets, positions)
        self.assertEqual(list(targets), [f"{name}.pos" for name in JOINT_NAMES])

    def test_zero_target_jump_fails_before_enable(self):
        positions = {f"{name}.pos": 0.0 for name in JOINT_NAMES}
        positions["left_joint_4.pos"] = 1.0
        with self.assertRaisesRegex(ValueError, "max_target_step_rad"):
            make_targets(self.config, positions, "zero")
        self.assertEqual(make_targets(self.config, positions, "current"), positions)
        self.assertEqual(Fake.instances, [])

    def test_record_config_only_changes_permission_and_uses_native_record(self):
        args = make_parser().parse_args([])
        targets = {f"{name}.pos": 0.0 for name in JOINT_NAMES}
        cfg = recording_config(self.config, targets, args, self.root)
        for side, bus in cfg.robot.buses.items():
            self.assertTrue(bus.allow_motion)
            restored = copy.deepcopy(bus)
            restored.allow_motion = False
            self.assertEqual(restored, self.config.buses[side])
        self.assertEqual(cfg.robot.joints, self.config.joints)
        self.assertEqual(cfg.robot.cameras, self.config.cameras)
        self.assertFalse(cfg.dataset.push_to_hub)
        self.assertEqual(cfg.dataset.root, self.root / "dataset")
        self.assertEqual(cfg.teleop.targets, targets)
        self.assertTrue(all(not b.allow_motion for b in self.config.buses.values()))

    def test_default_is_plan_only_without_any_device_construction(self):
        with patch("record_with_fake_leader.OpenAppleArmRobot", side_effect=AssertionError("hardware opened")), \
             patch("builtins.print"):
            self.assertIsNone(main(["--output-root", str(self.root / "new_run")]))
        self.assertFalse((self.root / "new_run").exists())

    def test_selecting_wrists_excludes_realsense_before_device_construction(self):
        with patch("record_with_fake_leader.OpenAppleArmRobot", side_effect=AssertionError("hardware opened")), \
             patch("builtins.print") as output:
            main(["--cameras", "left_wrist", "right_wrist"])
        plan = yaml.safe_load(output.call_args_list[0].args[0])
        self.assertEqual(set(plan["robot"]["cameras"]), {"left_wrist", "right_wrist"})
        self.assertEqual(set(plan["robot"]["joints"]), set(JOINT_NAMES))

    def test_real_failure_is_not_replaced_by_simulation(self):
        with patch("record_with_fake_leader.read_startup", side_effect=ConnectionError("no motor")), \
             patch("record_with_fake_leader.mock_follower", side_effect=AssertionError("fallback")), \
             patch("builtins.print"):
            with self.assertRaisesRegex(ConnectionError, "no motor"):
                main(["--run", "--output-root", str(self.root / "new_run")])


if __name__ == "__main__":
    unittest.main()
