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

    def test_removed_low_level_files_are_absent(self):
        root=Path(__file__).resolve().parents[1]/'lerobot_robot_openapplearm/lerobot_robot_openapplearm'
        for file in ('_socketcan.py','_damiao_codec.py','_sdk_can.py','gravity.py'):
            self.assertFalse((root/file).exists(),file)


if __name__=='__main__':unittest.main()
