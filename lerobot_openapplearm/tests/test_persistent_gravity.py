"""Exercise signal loss and the real CLI loops without opening physical CAN."""
import math
from contextlib import contextmanager
from pathlib import Path
import tempfile
from threading import Event, Lock, Thread, current_thread
import time
import unittest
from unittest.mock import Mock, patch

from mock_devices import MockDamiaoMotorsBus as Fake
from lerobot.processor import make_default_processors
from lerobot_robot_openapplearm.config_robot import OpenAppleArmRobotConfig
from lerobot_robot_openapplearm.motor_bus import BusConfig
from lerobot_robot_openapplearm.robot import OpenAppleArmRobot
from lerobot_teleoperator_openapplearm.config_teleoperator import OpenAppleArmTeleoperatorConfig
from lerobot_teleoperator_openapplearm.teleoperator import OpenAppleArmTeleoperator


class PersistentGravityTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        api = patch('lerobot_robot_openapplearm.motor_bus.DamiaoMotorsBus', Fake)
        api.start()
        self.addCleanup(api.stop)
        guard = patch('can.interface.Bus', side_effect=AssertionError('Physical CAN must not open'))
        guard.start()
        self.addCleanup(guard.stop)

    def wait_for(self, predicate):
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(.005)
        self.fail('Controller did not reach the expected state')

    def robot(self, motion=True, sides=('left', 'right')):
        config = OpenAppleArmRobotConfig(
            id='gravity_test', calibration_format='si', calibration_dir=self.root,
            buses={s:BusConfig(backend='mock', channel='mock_'+s) for s in sides})
        robot = OpenAppleArmRobot(config)
        self.addCleanup(robot.disconnect)
        for bus in robot.buses.values():
            bus.native.frozen.update(bus.joints)
            bus.native.positions[next(n for n in bus.joints if n.endswith('joint_4'))] = 45.
        robot.connect(calibrate=motion)
        return robot

    def leader(self, missing=False):
        config = OpenAppleArmTeleoperatorConfig(
            id='leader_test', calibration_format='si', calibration_dir=self.root,
            buses={'left':BusConfig(backend='mock', channel='mock_leader')},
            retry_interval_s=.02)
        leader = OpenAppleArmTeleoperator(config)
        self.addCleanup(leader.disconnect)
        if missing:
            leader.buses['left'].native.missing.add('left_joint_4')
        leader.connect()
        return leader

    @contextmanager
    def paused_feedback(self, robot, error=None):
        """Pause one worker read without blocking mock CAN in other threads."""
        control = robot._gravity
        native = next(iter(robot.buses.values())).native
        original = native.read_state
        entered, release = Event(), Event()

        def read(*args, **kwargs):
            if current_thread() is control.thread and not entered.is_set():
                entered.set()
                if not release.wait(2):
                    raise TimeoutError('Test did not release the feedback read')
                if error is not None:
                    raise error
            return original(*args, **kwargs)

        with patch.object(native, 'read_state', side_effect=read):
            try:
                self.assertTrue(entered.wait(1), 'Worker did not enter the read')
                yield release
            finally:
                release.set()

    def test_observation_uses_complete_snapshot_without_waiting_for_can(self):
        robot = self.robot()
        completed, errors, observations = Event(), [], []

        def observe():
            try:
                observations.append(robot.get_observation())
            except Exception as exc:
                errors.append(exc)
            finally:
                completed.set()

        with self.paused_feedback(robot) as release:
            observer = Thread(target=observe)
            observer.start()
            returned_during_read = completed.wait(.1)
            release.set()
            observer.join(2)
        self.assertFalse(observer.is_alive())
        self.assertTrue(returned_during_read, 'Observation waited for the CAN lock')
        self.assertEqual(errors, [])
        self.assertEqual(set(observations[0]), set(robot.action_features))

    def test_normal_disconnect_during_feedback_is_not_a_control_fault(self):
        robot = self.robot()
        control, errors = robot._gravity, []

        def disconnect():
            try:
                robot.disconnect()
            except Exception as exc:
                errors.append(exc)

        with patch.object(control, 'on_error', wraps=control.on_error) as fault:
            with self.paused_feedback(robot) as release:
                closer = Thread(target=disconnect)
                closer.start()
                self.assertTrue(control.stop_event.wait(1))
                release.set()
                closer.join(2)
            self.assertFalse(closer.is_alive())
            self.assertEqual(errors, [])
            fault.assert_not_called()
        self.assertIsNone(robot._fault)
        self.assertFalse(control.thread.is_alive())
        self.assertTrue(all(not b.native.enabled for b in robot.buses.values()))

    def test_real_read_failure_is_reported_even_when_disconnect_is_requested(self):
        robot = self.robot(sides=('left',))
        control = robot._gravity
        error = ConnectionError('Injected feedback failure during shutdown')
        with patch.object(control, 'on_error', wraps=control.on_error) as fault:
            with self.paused_feedback(robot, error) as release:
                closer = Thread(target=robot.disconnect)
                closer.start()
                self.assertTrue(control.stop_event.wait(1))
                release.set()
                closer.join(2)
            self.assertFalse(closer.is_alive())
            fault.assert_called_once_with(error)
        self.assertIs(robot._fault, error)
        self.assertFalse(control.thread.is_alive())

    def test_no_actions_keeps_both_arms_enabled_and_updates_gravity_when_dragged(self):
        robot = self.robot()
        control = robot._gravity
        old = control.feedback_at
        self.wait_for(lambda: control.feedback_at > old+.02)
        for bus in robot.buses.values():
            self.assertEqual(bus.native.enabled, set(bus.joints))
            self.assertEqual(bus.gains[next(n for n in bus.joints if n.endswith('joint_4'))], (0., .2))
            self.assertFalse(any(c[0] == 'disable_torque' for c in bus.native.calls))
        native = robot.buses['left'].native
        before = native.torques['left_joint_4']
        with robot._control_lock:
            native.positions['left_joint_4'] = 70.
        self.wait_for(lambda: abs(control.positions['left_joint_4']-math.radians(70)) < 1e-6)
        self.wait_for(lambda: abs(native.torques['left_joint_4']-before) > .01)
        self.assertIsNone(robot._fault)

    def test_missing_actions_keep_last_target_gains_and_feedforward(self):
        robot = self.robot(sides=('left',))
        bus = robot.buses['left']
        action = robot.get_observation()
        action['left_joint_4.pos'] += .1
        applied = robot.send_action(action, torques={'left_joint_4':.3})
        self.assertEqual(set(applied), set(robot.action_features))
        self.assertEqual(bus.gains['left_joint_4'][0], robot.config.kp)
        old = robot._gravity.feedback_at
        self.wait_for(lambda: robot._gravity.feedback_at > old+.3)
        with robot._control_lock:
            expected = robot._gravity.feedforward(
                robot._gravity.positions, {'left_joint_4':.3})['left_joint_4']
            self.assertAlmostEqual(bus.native.torques['left_joint_4'], expected)
            self.assertEqual(robot._gravity.targets['left_joint_4'], action['left_joint_4.pos'])
        self.assertEqual(bus.gains['left_joint_4'], (robot.config.kp, robot.config.kd))
        self.assertEqual(bus.gains['left_gripper'][0], robot.config.kp)
        self.assertEqual(bus.native.enabled, set(bus.joints))
        # Empty samples also preserve the same target and gains.
        self.assertEqual(robot.send_action({}), applied)
        self.assertTrue(robot._gravity.mode)
        self.assertTrue(bus.native.enabled)
        self.assertFalse(any(c[0] == 'disable_torque' for c in bus.native.calls))
        # A stationary leader still supplies valid position samples.
        self.assertEqual(robot.send_action(action), applied)
        with robot._control_lock:
            expected = robot._gravity.feedforward(robot._gravity.positions)['left_joint_4']
            self.assertAlmostEqual(bus.native.torques['left_joint_4'], expected)

    def test_startup_supplies_gravity_immediately_after_each_enable(self):
        robot = self.robot(sides=('left',))
        calls = robot.buses['left'].native.calls
        for i, call in enumerate(calls):
            if call[0] == 'enable_torque':
                self.assertEqual(calls[i+1][0:2], ('write_mit', call[1][0]))
        first = next(c for c in calls if c[:2] == ('write_mit', 'left_joint_4'))
        self.assertEqual(first[2:4], (0., .2))
        self.assertGreater(abs(first[-1]), .1)

    def test_background_feedback_fault_stops_without_an_observation_call(self):
        robot = self.robot()
        control = robot._gravity
        with robot._control_lock:
            robot.buses['left'].native.missing.add('left_joint_4')
        self.wait_for(lambda: robot._fault is not None)
        control.thread.join(2)
        self.assertFalse(control.thread.is_alive())
        self.assertTrue(all(not b.native.enabled for b in robot.buses.values()))
        with self.assertRaisesRegex(RuntimeError, 'Controller stopped'):
            robot.send_action({})

    def test_readonly_connection_has_no_worker_or_motor_writes(self):
        robot = self.robot(motion=False)
        self.assertIsNone(robot._gravity)
        robot.get_observation()
        robot.disconnect()
        for bus in robot.buses.values():
            self.assertTrue(all(c[0] in ('connect', 'read', 'disconnect') for c in bus.native.calls))

    def test_leader_calibration_connection_accepts_a_pose_before_zero(self):
        config = OpenAppleArmTeleoperatorConfig(
            calibration_format='si', calibration_dir=self.root,
            buses={'left':BusConfig(backend='mock', channel='mock_leader')})
        leader = OpenAppleArmTeleoperator(config)
        self.addCleanup(leader.disconnect)
        native = leader.buses['left'].native
        native.frozen.update(native.motors)
        native.positions['left_joint_4'] = -100.
        leader.connect(calibrate=False)
        self.assertTrue(leader.is_connected)
        self.assertTrue(all(c[0] in ('connect', 'sync_read_all_states') for c in native.calls))

    def test_robot_calls_and_worker_do_not_read_or_write_can_concurrently(self):
        robot = self.robot(sides=('left',))
        native = robot.buses['left'].native
        guard = Lock()

        def serialize_check(method):
            def checked(*args, **kwargs):
                if not guard.acquire(blocking=False):
                    raise AssertionError('Concurrent access to the same CAN bus')
                try:
                    time.sleep(.001)
                    return method(*args, **kwargs)
                finally:
                    guard.release()
            return checked

        with patch.object(native, 'read_state', side_effect=serialize_check(native.read_state)), \
             patch.object(native, 'sync_write', side_effect=serialize_check(native.sync_write)):
            for _ in range(3):
                robot.send_action(robot.get_observation())
                old = robot._gravity.feedback_at
                self.wait_for(lambda: robot._gravity.feedback_at > old)
            self.assertIsNone(robot._fault)

    def test_disconnect_joins_worker_before_disabling_and_never_writes_afterwards(self):
        robot = self.robot()
        control = robot._gravity
        robot.disconnect()
        self.assertFalse(control.thread.is_alive())
        for bus in robot.buses.values():
            calls = bus.native.calls
            stop = next(i for i,c in enumerate(calls) if c[0] == 'disable_torque')
            self.assertFalse(any(c[0] in ('write', 'sync_write', 'write_mit') for c in calls[stop+1:]))
            self.assertFalse(bus.native.enabled)

    def test_passive_leader_absent_at_start_can_recover_and_drop_again(self):
        leader = self.leader(missing=True)
        native = leader.buses['left'].native
        self.assertTrue(leader.is_connected)
        self.assertFalse(leader.signal_available)
        self.assertEqual(leader.get_action(), {})
        native.missing.clear()
        self.wait_for(lambda: bool(leader.get_action()))
        self.assertTrue(leader.signal_available)
        native.missing.add('left_joint_4')
        self.assertEqual(leader.get_action(), {})
        self.assertFalse(leader.signal_available)
        self.assertFalse(native.enabled)
        self.assertTrue(all(c[0] in ('connect', 'sync_read_all_states', 'disconnect') for c in native.calls))

    def test_native_record_skips_missing_samples_and_keeps_gravity_running(self):
        from lerobot.scripts.lerobot_record import record_loop
        robot = self.robot(sides=('left',))
        leader = self.leader()
        valid = robot.get_observation()
        dataset = Mock(fps=40, features={}, writer=None)
        actions = [valid, {}, {}, valid]
        events = {'exit_early':False}

        def get_action():
            action = actions.pop(0)
            if not action:
                self.assertTrue(robot._gravity.mode)
                self.assertEqual(robot.buses['left'].gains['left_joint_4'][0], robot.config.kp)
            if not actions:
                events['exit_early'] = True
            return action

        def frame(features, values, prefix):
            return {prefix:dict(values)}

        processors = make_default_processors()
        with patch.object(leader, 'get_action', side_effect=get_action), \
             patch('lerobot.scripts.lerobot_record.build_dataset_frame', side_effect=frame), \
             patch('lerobot.scripts.lerobot_record.episode_ended', return_value=False):
            record_loop(robot, events, 40, *processors, dataset=dataset, teleop=leader,
                        control_time_s=1., single_task='gravity integration')
        self.assertEqual(dataset.add_frame.call_count, 2)
        for call in dataset.add_frame.call_args_list:
            self.assertEqual(set(call.args[0]['action']), set(robot.action_features))
        self.assertTrue(robot._gravity.thread.is_alive())
        self.assertTrue(robot.buses['left'].native.enabled)

    def test_native_teleoperate_accepts_empty_leader_actions(self):
        from lerobot.scripts.lerobot_teleoperate import teleop_loop
        robot = self.robot(sides=('left',))
        leader = self.leader(missing=True)
        teleop_loop(leader, robot, 40, *make_default_processors(), duration=.1)
        self.assertFalse(robot._gravity.mode)
        self.assertTrue(robot.buses['left'].native.enabled)


if __name__ == '__main__':
    unittest.main()
