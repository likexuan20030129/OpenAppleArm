"""Behavioral checks at the documented LeRobot API boundary; no CAN simulation."""
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from mock_devices import MockDamiaoMotorsBus as Fake, MockCameraConfig, register_mock_devices
from lerobot.motors.damiao import DamiaoMotorsBus
from lerobot_robot_openapplearm.motor_bus import BusConfig, JointSpec, MotorBus
from lerobot_robot_openapplearm.config_robot import OpenAppleArmRobotConfig, default_joints
from lerobot_robot_openapplearm.robot import OpenAppleArmRobot
from lerobot_teleoperator_openapplearm.config_teleoperator import OpenAppleArmTeleoperatorConfig
from lerobot_teleoperator_openapplearm.teleoperator import OpenAppleArmTeleoperator


class PublicApiTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        Fake.instances.clear(); Fake.events.clear()
        self.patch = patch('lerobot_robot_openapplearm.motor_bus.DamiaoMotorsBus', Fake)
        self.patch.start(); self.addCleanup(self.patch.stop)

    def bus(self, allow=False, direction=1, offset=.3):
        return MotorBus(BusConfig(channel='can0', allow_motion=allow),
                        {'left_joint_1': JointSpec(1,0x11,'dm8009',direction,offset,-2.,2.)})

    def robot(self, motion=True, cameras=None):
        register_mock_devices()
        cfg=OpenAppleArmRobotConfig(id='test',calibration_format='si',calibration_dir=Path(self.tmp.name),gravity_compensation=False,
            buses={'left':BusConfig(backend='mock',channel='mock_left')},cameras=cameras or {})
        obj=OpenAppleArmRobot(cfg)
        self.addCleanup(obj.disconnect)
        obj.connect(calibrate=motion)
        return obj

    def test_real_constructor_is_lerobot_class_without_subclass(self):
        with patch('lerobot_robot_openapplearm.motor_bus.DamiaoMotorsBus', DamiaoMotorsBus):
            bus=self.bus()
        self.assertIs(type(bus.native),DamiaoMotorsBus)
        self.assertEqual(bus.native.motors['left_joint_1'].recv_id,0x11)

    def test_readonly_lifecycle_has_no_motor_writes_or_enables(self):
        bus=self.bus();bus.connect();bus.read_states();bus.disconnect()
        self.assertEqual(bus.native.calls[0],('connect',False))
        self.assertEqual(bus.native.calls[-1],('disconnect',False))
        self.assertTrue(all(c[0] in ('connect','read','read_state','disconnect') for c in bus.native.calls))
        self.assertEqual([c for c in bus.native.calls if c[0]=='read_state'],
                         [('read_state','left_joint_1',bus.config.state_timeout_s,True)])

    def test_missing_reply_is_failure_and_closes_bus(self):
        bus=self.bus();bus.native.missing.add('left_joint_1')
        with self.assertRaises(ConnectionError):bus.connect()
        self.assertFalse(bus.is_connected)
        self.assertFalse(bus.native.enabled)

    def test_degree_radian_sign_and_offset_mapping(self):
        bus=self.bus(direction=-1);bus.connect()
        bus.native.positions['left_joint_1']=math.degrees(.7)
        bus.native.velocities['left_joint_1']=math.degrees(.2)
        state=bus.read_states()['left_joint_1']
        self.assertAlmostEqual(state.position,-.4)
        self.assertAlmostEqual(state.velocity,-.2)
        self.assertAlmostEqual(bus._goal('left_joint_1',.4),math.degrees(-.1))
        bus.disconnect()

    def test_physical_motion_requires_explicit_permission(self):
        bus=self.bus();bus.connect()
        with self.assertRaises(PermissionError):bus.enable()
        with self.assertRaises(PermissionError):bus.write_positions({'left_joint_1':.2})
        bus.disconnect()
        self.assertFalse(any(c[0]=='enable_torque' for c in bus.native.calls))

    def test_selected_enable_uses_public_gains_and_position_then_cleanup(self):
        bus=self.bus(allow=True);bus.connect()
        bus.set_gains({'left_joint_1':(70.,2.75)})
        bus.enable();bus.write_positions({'left_joint_1':.1});bus.disconnect()
        self.assertFalse(bus.native.enabled)
        self.assertTrue(('sync_write','Kp',{'left_joint_1':0.}) in bus.native.calls)
        self.assertTrue(('enable_torque',('left_joint_1',)) in bus.native.calls)
        self.assertTrue(('disable_torque',('left_joint_1',)) in bus.native.calls)
        goals=[c[3] for c in bus.native.calls if c[:2]==('write','Goal_Position')]
        self.assertAlmostEqual(goals[-1],math.degrees(.4))

    def test_partial_enable_failure_still_disables(self):
        bus=self.bus(allow=True);bus.connect();bus.native.fail_enable=True
        with self.assertRaisesRegex(RuntimeError,'enable failure'):bus.enable()
        self.assertFalse(bus.native.enabled)
        bus.disconnect()

    def test_disable_failure_is_not_reported_as_success(self):
        bus=self.bus(allow=True);bus.connect();bus.enable();bus.native.fail_disable=True
        with self.assertRaisesRegex(RuntimeError,'cleanup failed'):bus.disconnect()
        self.assertFalse(bus.is_connected)

    def test_model_and_duplicate_ids_rejected(self):
        with self.assertRaises(ValueError):
            MotorBus(BusConfig(),{'left_joint_1':JointSpec(1,17,'unknown')})
        with self.assertRaises(ValueError):
            MotorBus(BusConfig(),{'left_joint_1':JointSpec(1,17,'dm8009'),
                                 'left_joint_2':JointSpec(1,18,'dm8009')})

    def test_j4_boundary_is_preserved(self):
        spec=default_joints()['left_joint_4']
        bus=MotorBus(BusConfig(),{'left_joint_4':spec})
        self.assertGreater(bus._goal('left_joint_4',0.),0.)
        with self.assertRaises(ValueError):bus._goal('left_joint_4',-.001)

    def test_zero_settles_before_first_public_readback(self):
        bus=self.bus(allow=True);bus.connect();self.addCleanup(bus.disconnect)
        bus.native.calls.clear()
        with patch('lerobot_robot_openapplearm.motor_bus.time.sleep',
                   side_effect=lambda delay:bus.native.calls.append(('settle',delay))):
            bus.set_zero('left_joint_1')
        self.assertEqual([call[0] for call in bus.native.calls],['set_zero_position','settle','read'])
        self.assertEqual(bus.joints['left_joint_1'].offset_rad,0.)

    def test_overheat_and_nonfinite_telemetry_stop_reads(self):
        bus=self.bus();bus.connect();bus.native.temperatures['left_joint_1']=71
        with self.assertRaises(RuntimeError):bus.read_states()
        bus.native.temperatures['left_joint_1']=25
        bus.native.positions['left_joint_1']=math.nan
        with self.assertRaises(ValueError):bus.read_positions()
        bus.disconnect()

    def test_robot_readonly_connection_does_not_enable(self):
        robot=self.robot(motion=False)
        self.assertEqual(len(robot.get_observation()),8)
        self.assertFalse(robot.buses['left'].native.enabled)
        with self.assertRaises(PermissionError):robot.send_action(robot.get_observation())

    def test_calibration_connection_accepts_pose_before_zero_is_established(self):
        register_mock_devices()
        cfg=OpenAppleArmRobotConfig(id='before_zero',calibration_format='si',calibration_dir=Path(self.tmp.name),
            buses={'left':BusConfig(backend='mock',channel='mock_left')})
        obj=OpenAppleArmRobot(cfg);self.addCleanup(obj.disconnect)
        obj.buses['left'].native.positions['left_joint_4']=-10.
        obj.connect(calibrate=False)
        self.assertTrue(obj.is_connected)
        self.assertFalse(obj.buses['left'].native.enabled)

    def test_motion_connection_still_rejects_pose_outside_joint_limits(self):
        register_mock_devices()
        cfg=OpenAppleArmRobotConfig(id='invalid_pose',calibration_format='si',calibration_dir=Path(self.tmp.name),
            buses={'left':BusConfig(backend='mock',channel='mock_left')})
        obj=OpenAppleArmRobot(cfg);self.addCleanup(obj.disconnect)
        obj.buses['left'].native.positions['left_joint_4']=-10.
        with self.assertRaisesRegex(ValueError,'outside calibrated limits'):
            obj.connect(calibrate=True)
        self.assertFalse(obj.buses['left'].native.enabled)

    def test_physical_calibration_reads_only_current_joint_position(self):
        cfg=OpenAppleArmRobotConfig(id='physical_calibration',calibration_format='si',calibration_dir=Path(self.tmp.name),
            buses={'left':BusConfig(channel='can0',allow_motion=True)})
        obj=OpenAppleArmRobot(cfg);self.addCleanup(obj.disconnect)
        obj.connect(calibrate=False)
        native=obj.buses['left'].native
        def answer(prompt):
            name=prompt.split(':',1)[0]
            if 'type ZERO' in prompt:
                native.positions[name]=0.
                return 'ZERO'
            if 'small distance' in prompt:
                native.positions[name]=math.degrees(.05)
            elif 'first allowed endpoint' in prompt:
                native.positions[name]=0. if name.endswith(('joint_4','gripper')) else math.degrees(-.2)
            elif 'other allowed endpoint' in prompt:
                native.positions[name]=math.degrees(.1)
            return ''
        with patch('builtins.input',side_effect=answer),patch('lerobot_robot_openapplearm.motor_bus.time.sleep'):
            obj.calibrate()
        self.assertTrue(obj.is_calibrated)
        self.assertFalse(obj.calibration_fpath.with_suffix('.pending').exists())
        self.assertTrue(all(c[1]=='Present_Position' for c in native.calls if c[0]=='read'))
        self.assertEqual(sum(c[0]=='set_zero_position' for c in native.calls),8)
        self.assertFalse(native.enabled)

    def test_robot_actions_keep_radians_outside_native_degree_api(self):
        robot=self.robot();action=robot.get_observation()
        action['left_joint_1.pos']=.1
        self.assertEqual(robot.send_action(action),action)
        self.assertAlmostEqual(robot.buses['left'].native.positions['left_joint_1'],math.degrees(.1))

    def test_robot_accepts_optional_feedforward_without_changing_position_actions(self):
        robot=self.robot();action=robot.get_observation()
        returned=robot.send_action(action,velocities={'left_joint_1':.1},torques={'left_joint_1':1.2})
        self.assertEqual(returned,action)
        native=robot.buses['left'].native
        self.assertAlmostEqual(native.velocities['left_joint_1'],math.degrees(.1))
        self.assertEqual(native.torques['left_joint_1'],1.2)
        robot.send_action(action)
        self.assertEqual(native.torques['left_joint_1'],0.)

    def test_boundary_action_returns_applied_targets_and_hold_keeps_them(self):
        robot=self.robot();action=robot.get_observation()
        action['left_joint_4.pos']=0.
        applied=robot.send_action(action)
        self.assertGreater(applied['left_joint_4.pos'],0.)
        native=robot.buses['left'].native
        self.assertAlmostEqual(applied['left_joint_4.pos'],math.radians(native.positions['left_joint_4']))
        self.assertEqual(robot.hold(),applied)
        self.assertEqual(set(applied),set(robot.action_features))
        self.assertEqual(action['left_joint_4.pos'],0.)

    def test_bus_reports_boundary_clipping_in_reversed_joint_coordinates(self):
        bus=self.bus(allow=True,direction=-1);bus.connect();self.addCleanup(bus.disconnect)
        bus.enable()
        requested={'left_joint_1':bus.joints['left_joint_1'].max_rad}
        applied=bus.write_positions(requested)
        self.assertLess(applied['left_joint_1'],requested['left_joint_1'])
        self.assertAlmostEqual(applied['left_joint_1'],bus.read_positions()['left_joint_1'])

    def test_invalid_action_rejected_before_any_goal_is_written(self):
        robot=self.robot();native=robot.buses['left'].native;before=len(native.calls)
        action=robot.get_observation();action['left_joint_4.pos']=-.1
        with self.assertRaises(ValueError):robot.send_action(action)
        self.assertFalse(any(c[0]=='write' for c in native.calls[before:]))

    def test_lost_feedback_disables_owned_motors_and_latches_fault(self):
        robot=self.robot();native=robot.buses['left'].native;native.missing.add('left_joint_3')
        with self.assertRaises(RuntimeError):robot.get_observation()
        self.assertFalse(native.enabled)
        native.missing.clear()
        with self.assertRaisesRegex(RuntimeError,'stopped'):robot.hold()

    def test_camera_observation_and_mock_calibration(self):
        robot=self.robot(motion=False,cameras={'front':MockCameraConfig(seed=3)})
        self.assertEqual(robot.get_observation()['front'].shape,(120,160,3))
        robot.calibrate()
        self.assertTrue(robot.calibration_fpath.is_file())

    def test_passive_leader_never_enables_or_writes(self):
        cfg=OpenAppleArmTeleoperatorConfig(id='leader',calibration_format='si',calibration_dir=Path(self.tmp.name),
            buses={'left':BusConfig(backend='mock',channel='mock_left')})
        obj=OpenAppleArmTeleoperator(cfg);obj.connect();self.addCleanup(obj.disconnect)
        self.assertEqual(len(obj.get_action()),8)
        self.assertFalse(any(c[0] in ('write','enable_torque') for c in obj.buses['left'].native.calls))

    def test_bimanual_leader_maps_directions_and_gripper_open_zero(self):
        cfg = OpenAppleArmTeleoperatorConfig(id='leader_mapping', calibration_format='si',
            calibration_dir=Path(self.tmp.name),
            buses={side: BusConfig(backend='mock', channel=f'mock_{side}') for side in ('left', 'right')})
        leader = OpenAppleArmTeleoperator(cfg)
        self.addCleanup(leader.disconnect)
        raw_degrees = (6, -6, -7, -8, -9, 10, 11)
        expected_degrees = {"left": (6, 6, 7, 8, 9, 10, 11), "right": (6, 6, -7, 8, -9, 10, 11)}
        for side, bus in leader.buses.items():
            self.assertTrue(all(motor.model == 'dmh3510' for motor in bus.native.motors.values()))
            bus.native.frozen.update(bus.joints)
            for joint, angle in enumerate(raw_degrees, 1):
                bus.native.positions[f'{side}_joint_{joint}'] = angle
        leader.connect()
        opened = leader.get_action()
        specs = default_joints()
        left_open = specs['left_gripper'].max_rad
        right_open = specs['right_gripper'].min_rad
        for side in ('left', 'right'):
            for joint, angle in enumerate(expected_degrees[side], 1):
                self.assertAlmostEqual(opened[f'{side}_joint_{joint}.pos'], math.radians(angle))
        self.assertAlmostEqual(opened['left_gripper.pos'], left_open)
        self.assertAlmostEqual(opened['right_gripper.pos'], right_open)

        for left_raw, right_raw, left_target, right_target in (
            (-15, 15, left_open - math.radians(15), right_open + math.radians(15)),
            (5, -5, left_open, right_open),
            (-65, 65, specs['left_gripper'].min_rad, specs['right_gripper'].max_rad),
        ):
            leader.buses['left'].native.positions['left_gripper'] = left_raw
            leader.buses['right'].native.positions['right_gripper'] = right_raw
            action = leader.get_action()
            self.assertAlmostEqual(action['left_gripper.pos'], left_target)
            self.assertAlmostEqual(action['right_gripper.pos'], right_target)
            self.assertAlmostEqual(leader.last_states['left_gripper'].position, math.radians(left_raw))
            self.assertAlmostEqual(leader.last_states['right_gripper'].position, math.radians(right_raw))
        leader.disconnect()
        for bus in leader.buses.values():
            self.assertEqual(bus.native.calls[0], ('connect', False))
            self.assertEqual(bus.native.calls[-1], ('disconnect', False))
            self.assertTrue(all(call[0] in ('connect', 'sync_read_all_states', 'disconnect') for call in bus.native.calls))

    def test_removed_low_level_files_are_absent(self):
        root=Path(__file__).resolve().parents[1]/'lerobot_robot_openapplearm/lerobot_robot_openapplearm'
        for file in ('_socketcan.py','_damiao_codec.py','_sdk_can.py','gravity.py'):
            self.assertFalse((root/file).exists(),file)

    def test_right_teleop_stays_at_command_endpoint_and_steps_large_live_changes(self):
        from teleoperate_right import PositionTargetRamp

        cfg = OpenAppleArmTeleoperatorConfig(
            id='right_targets', calibration_format='si', calibration_dir=Path(self.tmp.name),
            buses={'right': BusConfig(backend='mock', channel='mock_right')},
            clamp_position_targets=True,
        )
        leader = OpenAppleArmTeleoperator(cfg)
        leader.connect()
        self.addCleanup(leader.disconnect)
        motor = leader.buses['right'].native
        motor.frozen.update(motor.positions)
        motor.positions['right_joint_4'] = 12.
        motor.positions['right_joint_6'] = 70.
        target = leader.get_action()
        self.assertEqual(target['right_joint_4.pos'], cfg.joints['right_joint_4'].min_rad)
        self.assertEqual(target['right_joint_6.pos'], cfg.joints['right_joint_6'].max_rad)
        self.assertAlmostEqual(leader.last_states['right_joint_4'].position, math.radians(-12))

        robot_config = OpenAppleArmRobotConfig(buses={'right': BusConfig(channel='can3')})
        ramp = PositionTargetRamp(robot_config)
        ramp.apply(target, target)
        ramp.apply(target, target)
        self.assertTrue(ramp.aligned)
        destination = {**target, 'right_joint_1.pos': math.radians(55)}
        previous = target
        for _ in range(10):
            command = ramp.apply(destination, target)
            step = abs(command['right_joint_1.pos'] - previous['right_joint_1.pos'])
            self.assertLess(step, robot_config.max_target_step_rad)
            previous = command
        self.assertEqual(previous, destination)

    def test_active_leader_uses_zero_gains_and_stops_on_lost_feedback(self):
        cfg = OpenAppleArmTeleoperatorConfig(
            id='active_leader', calibration_format='si', calibration_dir=Path(self.tmp.name),
            buses={'left': BusConfig(channel='can0', fd=False, allow_motion=True)},
        )
        leader = OpenAppleArmTeleoperator(cfg)
        leader._save_calibration()
        self.addCleanup(leader.disconnect)
        leader.connect()
        native = leader.buses['left'].native
        commands = next(call[1] for call in native.calls if call[0] == 'sync_write_mit')
        self.assertEqual(len(commands), 8)
        self.assertTrue(all((kp, kd, dq, tau) == (0., 0., 0., 0.) for kp, kd, _, dq, tau in commands.values()))
        self.assertEqual(len(native.enabled), 8)
        native.missing.add('left_gripper')
        with self.assertRaises(RuntimeError):
            leader.get_action()
        self.assertFalse(leader.is_connected)
        self.assertFalse(native.enabled)
        native.missing.clear()
        with self.assertRaisesRegex(RuntimeError, 'disconnected'):
            leader.get_action()
        self.assertEqual(sum(call[0] == 'enable_torque' for call in native.calls), 1)


if __name__=='__main__':unittest.main()
