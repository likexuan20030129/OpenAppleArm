"""Actual LeRobot MIT frames on in-memory CAN, and URDF dynamics checks."""
import contextlib
from dataclasses import asdict
import io
import json
import math
from pathlib import Path
import struct
import tempfile
from threading import Thread
import time
import unittest
from unittest.mock import patch
import uuid

import can
import pinocchio as pin

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.damiao import DamiaoMotorsBus
from lerobot_robot_openapplearm.config_robot import DEFAULT_JOINT_NAMES, DEFAULT_URDF
from lerobot_robot_openapplearm.gravity_compensation import (
    DEFAULT_SETTINGS, GravityModel, check_position_limits, limit_feedforward, load_control_settings,
    load_joints, main, mit_commands, parser, ramp_scale, read_feedback, feedback_positions, report, run_control,
)
from lerobot_robot_openapplearm.motor_bus import BusConfig, JointSpec, MotorBus
from mock_devices import MockDamiaoMotorsBus as Fake


def decode_command(msg, tmax=10., vmax=30.):
    """Decode independently of LeRobot to check the wire field layout/units."""
    d = msg.data
    q = ((d[0] << 8) | d[1])*25./65535-12.5
    dq = ((d[2] << 4) | (d[3] >> 4))*(2*vmax)/4095-vmax
    kp = (((d[3] & 15) << 8) | d[4])*500./4095
    kd = ((d[5] << 4) | (d[6] >> 4))*5./4095
    tau = (((d[6] & 15) << 8) | d[7])*(2*tmax)/4095-tmax
    return kp, kd, q, dq, tau


def feedback_frame(motor_id=1, q=.4, dq=-.6, tau=1.5, tmax=10., vmax=30.):
    p = round((q+12.5)*65535/25.)
    v = round((dq+vmax)*4095/(2*vmax))
    t = round((tau+tmax)*4095/(2*tmax))
    return can.Message(arbitration_id=0x10+motor_id, is_extended_id=False, is_fd=True,
                       data=[motor_id, p>>8, p&255, v>>4, ((v&15)<<4)|(t>>8), t&255, 32, 29])


class NativeMitTests(unittest.TestCase):
    def setUp(self):
        channel = 'mit-test-'+uuid.uuid4().hex
        motors = {n: Motor(id=i, model=model, norm_mode=MotorNormMode.DEGREES,
                            motor_type_str=model, recv_id=0x10+i)
                  for n, i, model in [('j1', 1, 'dm4310'), ('j2', 2, 'dm4340')]}
        self.bus = DamiaoMotorsBus(port=channel, motors=motors, can_interface='virtual')
        self.peer = can.Bus(interface='virtual', channel=channel)
        self.bus.connect(handshake=False)
        self.addCleanup(self.peer.shutdown)
        self.addCleanup(lambda: self.bus.disconnect(disable_torque=False))

    def frame(self):
        frame = self.peer.recv(.1)
        self.assertIsNotNone(frame)
        self.assertTrue(frame.is_fd)
        self.assertFalse(frame.is_extended_id)
        return frame

    def test_public_mit_encodes_all_five_fields_and_id(self):
        self.bus.write_mit(1, 70., 2., math.degrees(.4), math.degrees(-.2), 1.2)
        frame = self.frame()
        self.assertEqual(frame.arbitration_id, 1)
        actual = decode_command(frame)
        for a, expected, delta in zip(actual, (70., 2., .4, -.2, 1.2), (.123, .0013, .0004, .015, .005)):
            self.assertAlmostEqual(a, expected, delta=delta)

    def test_public_read_timeout_waits_for_delayed_reply_without_resending(self):
        requests=[]
        def reply():
            requests.append(self.peer.recv(.2))
            time.sleep(.02)
            self.peer.send(can.Message(arbitration_id=0x11, is_extended_id=False, is_fd=True,
                                      data=[1,128,0,128,0,0,25,25]))
        worker=Thread(target=reply)
        worker.start()
        try:
            value=self.bus.read('Present_Position','j1',timeout=.2)
            self.assertTrue(math.isfinite(value))
        finally:
            worker.join(.5)
        self.assertEqual(len(requests),1)
        self.assertIsNotNone(requests[0])
        self.assertIsNone(self.peer.recv(.001))

    def test_fresh_read_discards_feedback_queued_before_request(self):
        def feedback(radians):
            q=int((radians+12.5)*65535/25.)
            return can.Message(arbitration_id=0x11,is_extended_id=False,is_fd=True,
                               data=[1,q>>8,q&255,128,0,0,25,25])
        self.peer.send(feedback(0.))
        def reply():
            request=self.peer.recv(.2)
            if request is not None:
                self.peer.send(feedback(.5))
        worker=Thread(target=reply)
        worker.start()
        try:
            value=float(self.bus.read('Present_Position','j1',timeout=.2,fresh=True))
            self.assertAlmostEqual(value,math.degrees(.5),delta=.023)
        finally:
            worker.join(.5)

    def test_fresh_batch_retries_only_missing_motors_without_using_cached_positions(self):
        requests = []

        def reply():
            for response in (feedback_frame(2), feedback_frame(1), None, None):
                request = self.peer.recv(.25)
                if request is None:
                    return
                requests.append(request.data[0])
                if response is not None:
                    self.peer.send(response)

        worker = Thread(target=reply)
        worker.start()
        try:
            self.bus.read_state('j2', timeout=.1, fresh=True)
            self.peer.send(feedback_frame(2))
            states = self.bus.sync_read_all_states(fresh=True, num_retry=1, timeout=.02)
        finally:
            worker.join(.5)
        self.assertEqual(requests, [2, 1, 2, 2])
        self.assertEqual(set(states), {'j1'})

    def test_h3510_matches_codec_registers_and_confirms_flash_ack(self):
        channel = 'h3510-test-' + uuid.uuid4().hex
        motor = Motor(id=8, model='dmh3510', norm_mode=MotorNormMode.DEGREES,
                      motor_type_str='dmh3510', recv_id=0x18)
        bus = DamiaoMotorsBus(port=channel, motors={'gripper': motor}, can_interface='virtual', use_can_fd=False)
        peer = can.Bus(interface='virtual', channel=channel)
        bus.connect(handshake=False)
        self.addCleanup(peer.shutdown)
        self.addCleanup(lambda: bus.disconnect(disable_torque=False))
        registers = {0x15: 12.5, 0x16: 280., 0x17: 1.}
        requests = []

        def reply():
            while (request := peer.recv(.25)) is not None:
                requests.append(request)
                address, command, register = struct.unpack('<HBB', request.data[:4])
                response = bytes(request.data)
                if command == 0x33:
                    response = response[:4] + struct.pack('<f', registers[register])
                elif command == 0x55:
                    registers[register] = struct.unpack('<f', request.data[4:])[0]
                peer.send(can.Message(arbitration_id=0x10 + address, is_extended_id=False, data=response))
                if command == 0xAA:
                    return

        worker = Thread(target=reply)
        worker.start()
        try:
            bus.check_dmh3510_mit_limits(write=True)
            bus.store_parameters()
        finally:
            worker.join(.5)
        self.assertAlmostEqual(registers[0x15], math.radians(359), places=5)
        self.assertAlmostEqual(registers[0x17], .454, places=6)
        self.assertEqual(requests[-1].arbitration_id, 0x7FF)
        self.assertEqual(bytes(requests[-1].data), b'\x08\x00\xaa\x01\x00\x00\x00\x00')
        self.assertTrue(all(not request.is_fd for request in requests))

    def test_batch_uses_each_motor_torque_range(self):
        self.bus.sync_write_mit({'j1': (0., 0., 0., 0., -3.), 'j2': (0., .2, 0., 0., 12.)})
        a, b = self.frame(), self.frame()
        self.assertEqual((a.arbitration_id, b.arbitration_id), (1, 2))
        self.assertAlmostEqual(decode_command(a)[-1], -3., delta=.005)
        self.assertAlmostEqual(decode_command(b, tmax=28., vmax=8.)[-1], 12., delta=.014)

    def test_receiver_tmax_mismatch_scales_the_same_torque_command(self):
        self.bus.write_mit('j2', 0., 0., 0., torque=4.)
        frame = self.frame()
        nominal = decode_command(frame, tmax=28., vmax=8.)[-1]
        wrong_receiver = decode_command(frame, tmax=280., vmax=8.)[-1]
        self.assertAlmostEqual(nominal, 4., delta=.014)
        self.assertAlmostEqual(wrong_receiver, nominal*10., delta=1e-12)

    def test_read_state_gets_all_five_fields_with_one_request(self):
        requests = []
        def reply():
            requests.append(self.peer.recv(.2))
            self.peer.send(feedback_frame())
        worker = Thread(target=reply)
        worker.start()
        try:
            state = self.bus.read_state(1, timeout=.2, fresh=True)
        finally:
            worker.join(.5)
        self.assertEqual(len(state), 5)
        self.assertAlmostEqual(state['position'], math.degrees(.4), delta=.012)
        self.assertAlmostEqual(state['velocity'], math.degrees(-.6), delta=.43)
        self.assertAlmostEqual(state['torque'], 1.5, delta=.003)
        self.assertEqual((state['temp_mos'], state['temp_rotor']), (32., 29.))
        self.assertEqual(requests[0].arbitration_id, 0x7ff)
        self.assertIsNone(self.peer.recv(.001))
        with self.assertRaises(ConnectionError):
            self.bus.read_state('j1', timeout=.002, fresh=True)

    def test_mit_returns_new_frame_without_refresh_or_cached_missing_joint(self):
        self.peer.send(feedback_frame(q=-1.))  # queued old state must be discarded
        commands = []
        def reply():
            commands.extend([self.peer.recv(.2), self.peer.recv(.2)])
            self.peer.send(feedback_frame(q=.7))  # j2 deliberately does not reply
        worker = Thread(target=reply)
        worker.start()
        try:
            with patch('lerobot.motors.damiao.damiao.SHORT_TIMEOUT_SEC', .05):
                states = self.bus.sync_write_mit({'j1': (0, .2, 0, 0, 1), 'j2': (0, .2, 0, 0, 1)},
                                                 return_feedback=True)
        finally:
            worker.join(.5)
        self.assertEqual(set(states), {'j1'})
        self.assertAlmostEqual(states['j1']['position'], math.degrees(.7), delta=.012)
        self.assertEqual([m.arbitration_id for m in commands], [1, 2])
        self.assertIsNone(self.peer.recv(.001))  # no extra refresh request
        self.assertEqual(self.bus.sync_write_mit({}, return_feedback=True), {})
        self.assertIsNone(self.bus.sync_write_mit({}))  # legacy return unchanged

    def test_invalid_state_is_not_replaced_with_cached_state(self):
        def reply():
            self.peer.recv(.2)
            self.peer.send(can.Message(arbitration_id=0x11, data=[1, 2], is_extended_id=False))
        worker = Thread(target=reply)
        worker.start()
        try:
            with self.assertRaisesRegex(ValueError, 'Invalid state'):
                self.bus.read_state('j1', timeout=.2)
        finally:
            worker.join(.5)

    def test_single_mit_optional_feedback_and_legacy_return(self):
        def reply():
            self.peer.recv(.2)
            self.peer.send(feedback_frame())
        worker=Thread(target=reply)
        worker.start()
        receive=self.bus._recv_motor_response
        try:
            # Give the test thread scheduling time; actual CAN defaults stay unchanged.
            with patch.object(self.bus, '_recv_motor_response',
                              side_effect=lambda **kw:receive(timeout=.1, **kw)):
                state=self.bus.write_mit('j1',0.,.2,0.,return_feedback=True)
        finally:
            worker.join(.5)
        self.assertAlmostEqual(state['torque'],1.5,delta=.003)
        self.assertIsNone(self.peer.recv(.001))
        self.assertIsNone(self.bus.write_mit('j1',0.,.2,0.,return_feedback=True))
        self.assertEqual(self.frame().arbitration_id,1)
        self.assertIsNone(self.bus.write_mit('j1',0.,.2,0.))

    def test_extended_position_write_resets_feedforward_on_next_legacy_call(self):
        self.bus.write('Goal_Position', 'j1', 20., velocity=30., torque=2.)
        self.assertAlmostEqual(decode_command(self.frame())[-1], 2., delta=.005)
        self.bus.write('Goal_Position', 'j1', 20.)
        command = decode_command(self.frame())
        self.assertAlmostEqual(command[-1], 0., delta=.005)
        self.assertAlmostEqual(command[-2], 0., delta=.015)

    def test_extended_batch_keeps_stored_gains_and_zero_defaults(self):
        self.bus.sync_write('Kp', {'j1': 84., 'j2': 60.})
        self.bus.sync_write('Goal_Position', {'j1': 10., 'j2': 15.},
                            velocities={'j1': 30.}, torques={'j2': -4.})
        a, b = decode_command(self.frame()), decode_command(self.frame(), tmax=28., vmax=8.)
        self.assertAlmostEqual(a[0], 84., delta=.123)
        self.assertAlmostEqual(a[3], math.radians(30.), delta=.015)
        self.assertAlmostEqual(a[4], 0., delta=.005)
        self.assertAlmostEqual(b[0], 60., delta=.123)
        self.assertAlmostEqual(b[4], -4., delta=.014)

    def test_direct_mit_does_not_change_legacy_gains(self):
        self.bus.write_mit('j1', 70., 2., 0., torque=1.)
        self.frame()
        self.bus.write('Goal_Position', 'j1', 0.)
        actual = decode_command(self.frame())
        self.assertAlmostEqual(actual[0], 10., delta=.123)
        self.assertAlmostEqual(actual[1], .5, delta=.0013)

    def test_batch_validates_all_commands_before_any_send(self):
        with self.assertRaises(ValueError):
            self.bus.sync_write_mit({'j1': (0, 0, 0, 0, 1), 'j2': (0, 0, 0, 0, math.nan)})
        self.assertIsNone(self.peer.recv(.001))
        with self.assertRaises(ValueError):
            self.bus.sync_write_mit({'j1': (0, 0, 0, 0, 1), 1: (0, 0, 0, 0, 1)})
        self.assertIsNone(self.peer.recv(.001))

    def test_unmatched_torque_or_gain_write_rejected(self):
        with self.assertRaises(ValueError):
            self.bus.sync_write('Goal_Position', {'j1': 0.}, torques={'j2': 1.})
        with self.assertRaises(ValueError):
            self.bus.write('Kp', 'j1', 10., torque=1.)
        self.assertIsNone(self.peer.recv(.001))


class GravityTests(unittest.TestCase):
    def setUp(self):
        Fake.instances.clear(); Fake.events.clear()
        self.specs = load_joints(('left', 'right'))
        names = {n: DEFAULT_JOINT_NAMES[n] for n in self.specs}
        self.model = GravityModel(DEFAULT_URDF, names)

    def test_gravity_equals_potential_energy_gradient_at_bent_pose(self):
        positions = {n: (.25 if n.endswith('joint_4') else -.3) for n in self.specs}
        gravity = self.model.torques(positions)
        eps = 1e-6
        for name in positions:
            plus, minus = dict(positions), dict(positions)
            plus[name] += eps; minus[name] -= eps
            vp = pin.computePotentialEnergy(self.model.model, self.model.data, self.model.configuration(plus))
            vm = pin.computePotentialEnergy(self.model.model, self.model.data, self.model.configuration(minus))
            self.assertAlmostEqual(gravity[name], (vp-vm)/(2*eps), delta=1e-6, msg=name)

    def test_mimic_fingers_and_gravity_orientation(self):
        names = {n: DEFAULT_JOINT_NAMES[n] for n in self.specs}
        flipped = GravityModel(DEFAULT_URDF, names, gravity=(0, 0, 9.81), gripper_rad=.3)
        q = flipped.configuration({n: .2 for n in self.specs})
        for dst, src, mult, offset in flipped.mimics:
            self.assertAlmostEqual(q[src], .3)
            self.assertAlmostEqual(q[dst], mult*q[src]+offset)
        normal = GravityModel(DEFAULT_URDF, names, gripper_rad=.3)
        positions = dict.fromkeys(self.specs, .2)
        a, b = normal.torques(positions), flipped.torques(positions)
        for name in a:self.assertAlmostEqual(a[name], -b[name])

    def test_calibration_offset_and_torque_direction_mapping(self):
        with tempfile.TemporaryDirectory() as directory:
            rows = {n: asdict(s) for n, s in self.specs.items()}
            rows['left_joint_1'].update(direction=-1, offset_rad=.4)
            path = Path(directory)/'calibration.json'
            path.write_text(json.dumps(dict(schema_version=1, position_unit='rad', joints=rows)))
            specs = load_joints(('left', 'right'), [path])
        commands = mit_commands(specs, dict.fromkeys(specs, 2.), dict.fromkeys(specs, .1), 0., .2, .5)
        self.assertAlmostEqual(commands['left_joint_1'][2], math.degrees(.3))
        self.assertEqual(commands['left_joint_1'][4], -1.)
        self.assertEqual(commands['right_joint_1'][4], 1.)

    def test_control_uses_new_public_api_and_cleans_up_both_arms(self):
        args = parser().parse_args(['--side', 'both', '--duration', '.015', '--rate', '200', '--ramp-seconds', '0'])
        run_control(args, self.specs, self.model, bus_factory=Fake)
        self.assertEqual(len(Fake.instances), 2)
        for bus in Fake.instances:
            self.assertEqual(bus.calls[0], ('connect', False))
            self.assertEqual(bus.calls[-1], ('disconnect', False))
            self.assertEqual(len(bus.motors), 7)
            self.assertFalse(bus.enabled)
            batches = [event[1] for event in bus.calls if event[0] == 'sync_write_mit']
            self.assertTrue(all(cmd[4] == 0. for cmd in batches[0].values()))
            self.assertTrue(any(abs(cmd[4]) > .001 for cmd in batches[-1].values()))

    def test_midloop_error_still_disables_and_disconnects(self):
        def factory(**kwargs):
            bus = Fake(**kwargs)
            def fail_on_control(obj, event):
                if event[0] == 'sync_write_mit' and obj.enabled:
                    raise RuntimeError('Injected control failure')
            bus.on_call = fail_on_control
            return bus
        args = parser().parse_args(['--side', 'both', '--duration', '.01'])
        with self.assertRaisesRegex(RuntimeError, 'control failure'):
            run_control(args, self.specs, self.model, bus_factory=factory)
        for bus in Fake.instances:
            self.assertFalse(bus.enabled)
            self.assertFalse(bus.is_connected)

    def test_nonzero_kp_holds_start_target_while_gravity_uses_measured_pose(self):
        specs = load_joints(('left',))
        model = GravityModel(DEFAULT_URDF, {n: DEFAULT_JOINT_NAMES[n] for n in specs})
        def factory(**kwargs):
            bus = Fake(**kwargs)
            def move_after_enable(obj, event):
                if event[0] == 'enable_torque':
                    obj.positions['left_joint_2'] = -30.
            bus.on_call = move_after_enable
            return bus
        args = parser().parse_args(['--kp', '5', '--duration', '.002', '--ramp-seconds', '0'])
        run_control(args, specs, model, bus_factory=factory)
        batch = [c[1] for c in Fake.instances[0].calls if c[0] == 'sync_write_mit'][1]
        measured = dict.fromkeys(specs, 0.)
        measured['left_joint_2'] = math.radians(-30.)
        expected = model.torques(measured)
        self.assertEqual(batch['left_joint_2'][0], 5.)
        self.assertEqual(batch['left_joint_2'][2], 0.)
        self.assertAlmostEqual(batch['left_joint_2'][4], expected['left_joint_2'])

    def test_default_full_compensation_has_no_left_j4_override(self):
        controls=load_control_settings(DEFAULT_SETTINGS,self.specs,0.,.2)
        self.assertEqual(self.specs['left_joint_4'].direction,1)
        self.assertEqual(controls['left_joint_4'],dict(kp=0.,kd=.2,torque_scale=1.,max_torque_nm=28.))
        self.assertEqual(controls['right_joint_4'],dict(kp=0.,kd=.2,torque_scale=1.,max_torque_nm=28.))
        self.assertEqual(parser().parse_args([]).ramp_seconds,0.)

    def test_full_feedback_preserves_motor_coordinates_and_joint_mapping(self):
        specs = load_joints(('left',))
        specs['left_joint_1'].direction = -1
        specs['left_joint_1'].offset_rad = .3
        bus = Fake('mock', specs)
        bus.connect(handshake=False)
        bus.positions['left_joint_1'] = math.degrees(.5)
        bus.velocities['left_joint_1'] = 20.
        bus.torques['left_joint_1'] = -1.2
        feedback = read_feedback({'left':bus})
        positions = feedback_positions(feedback, specs)
        self.assertAlmostEqual(positions['left_joint_1'], -.2)
        self.assertEqual(feedback['left_joint_1']['velocity'], 20.)
        self.assertEqual(feedback['left_joint_1']['torque'], -1.2)
        reads = [c for c in bus.calls if c[0] == 'read_state']
        self.assertEqual(len(reads), 7)
        self.assertTrue(all(c[2:] == (.35, True) for c in reads))
        commands = mit_commands(specs, dict.fromkeys(specs, 1.), positions, 0, .2, 1.)
        payload = json.loads(report(positions, dict.fromkeys(specs, 1.), commands,
                                    feedback=feedback, sources=dict.fromkeys(specs,'read')))
        row = payload['joints']['left_joint_1']
        self.assertEqual(row['motor_torque_nm'], -1.2)
        self.assertEqual(row['feedback_source'], 'read')
        self.assertEqual(row['temp_mos_c'], 25.)

    def test_table_and_json_distinguish_mit_reply_from_current_read(self):
        specs = load_joints(('left',))
        positions = dict.fromkeys(specs, 0.)
        gravity = self.model.torques(positions)
        commands = mit_commands(specs, gravity, positions, 0, .2, 1.)
        feedback = {n:dict(position=1.,velocity=2.,torque=3.,temp_mos=26.,temp_rotor=24.) for n in specs}
        sources = dict.fromkeys(specs, 'mit')
        sources['left_joint_4'] = 'read'
        table = report(positions,gravity,commands,feedback=feedback,sources=sources,output_format='table')
        self.assertIn('dq_motor',table)
        self.assertIn('tau_fb',table)
        self.assertIn('26/24',table)
        self.assertEqual(len([s for s in table.splitlines() if s.startswith('left_joint_')]),7)
        offline = json.loads(report(positions,gravity,commands))
        self.assertIsNone(offline['joints']['left_joint_4']['motor_torque_nm'])

    def test_command_reply_is_logged_and_missing_reply_uses_current_read(self):
        class PartialReplyBus(Fake):
            def sync_write_mit(self, commands, *, return_feedback=False):
                result = super().sync_write_mit(commands, return_feedback=return_feedback)
                if return_feedback:
                    result['left_joint_1']['torque'] = 2.345
                    del result['left_joint_4']
                return result
        args=parser().parse_args(['--duration','.002','--output-format','json'])
        specs=load_joints(('left',))
        model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
        with self.assertLogs('lerobot_robot_openapplearm.gravity_compensation',level='INFO') as logs:
            run_control(args,specs,model,bus_factory=PartialReplyBus)
        record=json.loads(next(r.getMessage() for r in logs.records if '"phase": "control"' in r.getMessage()))
        self.assertEqual(record['joints']['left_joint_1']['motor_torque_nm'],2.345)
        self.assertEqual(record['joints']['left_joint_1']['feedback_source'],'mit')
        self.assertEqual(record['joints']['left_joint_4']['feedback_source'],'read')

    def test_soft_limit_fades_only_outward_torque_in_joint_coordinates(self):
        name='left_joint_4'
        specs={name:JointSpec(4,20,'dm4340',-1,0.,0.,math.radians(100.))}
        controls={name:dict(max_torque_nm=3.)}
        q={name:math.radians(97.5)}
        outward={name:(0.,1.,0.,0.,-2.)}  # negative motor torque = positive joint torque
        limited,details=limit_feedforward(specs,q,outward,controls,math.radians(5.))
        self.assertAlmostEqual(limited[name][4],-1.)
        self.assertEqual(details[name]['boundary'],'upper')
        inward={name:(0.,1.,0.,0.,2.)}
        limited,_=limit_feedforward(specs,q,inward,controls,math.radians(5.))
        self.assertEqual(limited[name][4],2.)
        q[name]=math.radians(100.)
        limited,_=limit_feedforward(specs,q,outward,controls,math.radians(5.))
        self.assertEqual(limited[name][4],0.)
        q[name]=0.
        limited,_=limit_feedforward(specs,q,inward,controls,math.radians(5.))
        self.assertEqual(limited[name][4],0.)

    def test_feedforward_cap_and_position_target_clamp(self):
        name='left_joint_4'
        specs={name:JointSpec(4,20,'dm4340',1,.2,0.,1.)}
        controls={name:dict(kp=0.,kd=1.,torque_scale=.5,max_torque_nm=3.)}
        commands=mit_commands(specs,{name:20.},{name:2.},0.,.2,1.,controls)
        self.assertAlmostEqual(commands[name][2],math.degrees(1.2))
        limited,details=limit_feedforward(specs,{name:.5},commands,controls,.05)
        self.assertEqual(limited[name][4],3.)
        self.assertTrue(details[name]['torque_capped'])

    def test_soft_limit_accepts_zero_quantization_but_rejects_real_crossing(self):
        name='left_joint_4'
        tolerance=math.radians(.5)
        check_position_limits(self.specs,{name:math.radians(-.011)},tolerance)
        with self.assertRaisesRegex(RuntimeError,'outside soft limits'):
            check_position_limits(self.specs,{name:math.radians(-1.)},tolerance)

    def test_per_joint_kp_override_holds_initial_pose(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'settings.json'
            path.write_text(json.dumps({'left_joint_4':{'kp':5.}}))
            args=parser().parse_args(['--joint-settings',str(path),'--duration','.002'])
            def factory(**kwargs):
                bus=Fake(**kwargs)
                def move(obj,event):
                    if event[0]=='enable_torque':
                        obj.positions['left_joint_4']=10.
                bus.on_call=move
                return bus
            specs=load_joints(('left',))
            model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
            run_control(args,specs,model,bus_factory=factory)
        batch=[c[1] for c in Fake.instances[-1].calls if c[0]=='sync_write_mit'][1]
        self.assertEqual(batch['left_joint_4'][0],5.)
        self.assertEqual(batch['left_joint_4'][2],0.)

    def test_ramp_is_smooth_and_applied_to_mit_feedforward(self):
        self.assertEqual(ramp_scale(0.,2.),0.)
        self.assertEqual(ramp_scale(1.,2.),.5)
        self.assertEqual(ramp_scale(2.,2.),1.)
        self.assertEqual(ramp_scale(0.,0.),1.)
        args=parser().parse_args(['--duration','.002','--ramp-seconds','2'])
        specs=load_joints(('left',))
        model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
        with patch('lerobot_robot_openapplearm.gravity_compensation.ramp_scale',return_value=.25):
            run_control(args,specs,model,bus_factory=Fake)
        bus=Fake.instances[-1]
        batch=[c[1] for c in bus.calls if c[0]=='sync_write_mit'][1]
        gravity=model.torques(dict.fromkeys(specs,0.))
        self.assertAlmostEqual(batch['left_joint_4'][4],gravity['left_joint_4']*.25)
        self.assertEqual(batch['left_joint_4'][1],.2)

    def test_readonly_inspect_never_sends_enable_mit_or_disable(self):
        args=parser().parse_args(['--side','both','--inspect','--output-format','json'])
        output=io.StringIO()
        with contextlib.redirect_stdout(output):
            run_control(args,self.specs,self.model,bus_factory=Fake)
        record=json.loads(output.getvalue())
        self.assertEqual(record['phase'],'inspect (not sent)')
        self.assertEqual(len(record['joints']),14)
        self.assertEqual(record['joints']['left_joint_4']['feedback_source'],'read')
        self.assertEqual(record['joints']['left_joint_4']['temp_rotor_c'],25.)
        for bus in Fake.instances:
            self.assertTrue(all(c[0] in ('connect','read_state','disconnect') for c in bus.calls))
            self.assertFalse(bus.is_connected)

    def test_out_of_range_start_is_rejected_before_enable_or_mit(self):
        def factory(**kwargs):
            bus=Fake(**kwargs)
            bus.positions['left_joint_4']=-2.
            return bus
        args=parser().parse_args([])
        specs=load_joints(('left',))
        model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
        with self.assertRaisesRegex(RuntimeError,'outside soft limits'):
            run_control(args,specs,model,bus_factory=factory)
        bus=Fake.instances[-1]
        self.assertTrue(all(c[0] in ('connect','read_state','disconnect') for c in bus.calls))

    def test_boundary_crossing_midloop_disables_owned_motors(self):
        def factory(**kwargs):
            bus=Fake(**kwargs)
            def cross_limit(obj,event):
                if obj.enabled and event==('read_state','left_joint_4',.35,True):
                    obj.positions['left_joint_4']=200.
            bus.on_call=cross_limit
            return bus
        args=parser().parse_args(['--duration','.01'])
        specs=load_joints(('left',))
        model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
        with self.assertLogs('lerobot_robot_openapplearm.gravity_compensation',level='ERROR') as logs:
            with self.assertRaisesRegex(RuntimeError,'outside soft limits'):
                run_control(args,specs,model,bus_factory=factory)
        self.assertIn('error: last complete feedback',logs.output[-1])
        self.assertIn('200.000',logs.output[-1])
        j4_row=next(line for line in logs.output[-1].splitlines() if line.startswith('left_joint_4'))
        self.assertIn('above',j4_row)
        self.assertFalse(Fake.instances[-1].enabled)
        self.assertFalse(Fake.instances[-1].is_connected)

    def test_fast_position_change_within_limits_does_not_abort(self):
        def factory(**kwargs):
            bus=Fake(**kwargs)
            def move(obj,event):
                if obj.enabled and event==('read_state','left_joint_4',.35,True):
                    obj.positions['left_joint_4']=25.
            bus.on_call=move
            return bus
        args=parser().parse_args(['--duration','.01'])
        specs=load_joints(('left',))
        model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
        run_control(args,specs,model,bus_factory=factory)
        bus=Fake.instances[-1]
        self.assertFalse(bus.enabled)
        batches=[c[1] for c in bus.calls if c[0]=='sync_write_mit']
        self.assertGreater(len(batches),1)
        self.assertTrue(any(cmd['left_joint_4'][4] != 0. for cmd in batches[1:]))

    def test_post_enable_full_gravity_is_sent_before_any_control_read(self):
        args=parser().parse_args(['--duration','.002'])
        specs=load_joints(('left',))
        model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
        run_control(args,specs,model,bus_factory=Fake)
        gravity=model.torques(dict.fromkeys(specs,0.))
        calls=Fake.instances[-1].calls
        for index,event in enumerate(calls):
            if event[0]=='enable_torque':
                following=calls[index+1]
                self.assertEqual(following[0],'write_mit')
                self.assertEqual(following[2],0.)
                self.assertAlmostEqual(following[-1],gravity[following[1]])

    def test_default_left_j4_uses_full_gravity_in_loop(self):
        args=parser().parse_args(['--duration','.002'])
        specs=load_joints(('left',))
        model=GravityModel(DEFAULT_URDF,{n:DEFAULT_JOINT_NAMES[n] for n in specs})
        run_control(args,specs,model,bus_factory=Fake)
        batch=[c[1] for c in Fake.instances[-1].calls if c[0]=='sync_write_mit'][1]
        gravity=model.torques(dict.fromkeys(specs,0.))
        self.assertAlmostEqual(batch['left_joint_4'][4],gravity['left_joint_4'])

    def test_offline_main_does_not_open_can(self):
        output = io.StringIO()
        with patch('lerobot_robot_openapplearm.gravity_compensation.run_control', side_effect=AssertionError('CAN opened')):
            with contextlib.redirect_stdout(output):
                main(['--offline', '--output-format', 'json', '--side', 'both', '--pose-deg', '0', '-30', '0', '45', '0', '0', '0'])
        data = json.loads(output.getvalue())
        self.assertEqual(len(data['joints']), 14)
        self.assertFalse(Fake.instances)

    def test_plugin_mit_and_position_feedforward_keep_si_units(self):
        name = 'left_joint_1'
        with patch('lerobot_robot_openapplearm.motor_bus.DamiaoMotorsBus', Fake):
            bus = MotorBus(BusConfig(backend='mock', channel='mock_left'),
                           {name: JointSpec(1, 17, 'dm8009', -1, .4, -2., 2.)})
        bus.connect(); self.addCleanup(bus.disconnect)
        bus.enable()
        bus.write_positions({name: .1}, velocities={name: .2}, torques={name: 1.5})
        self.assertAlmostEqual(bus.native.positions[name], math.degrees(.3))
        self.assertAlmostEqual(bus.native.velocities[name], -math.degrees(.2))
        self.assertEqual(bus.native.torques[name], -1.5)
        bus.write_mit({name: (10., .3, .2, -.1, 2.)})
        batch = [c[1] for c in bus.native.calls if c[0] == 'sync_write_mit'][-1][name]
        self.assertAlmostEqual(batch[2], math.degrees(.2))
        self.assertAlmostEqual(batch[3], math.degrees(.1))
        self.assertEqual(batch[4], -2.)


if __name__ == '__main__':
    unittest.main()
