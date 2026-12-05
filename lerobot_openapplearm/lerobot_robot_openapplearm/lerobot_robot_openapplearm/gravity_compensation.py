"""Debug gravity compensation using the extended public LeRobot MIT API.

Run with --offline to calculate torques without opening CAN. Physical control
uses joints 1-7; the gripper is not enabled. No zero/mode/parameter writes.
"""
from __future__ import annotations

import argparse
import json
import logging
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.damiao import DamiaoMotorsBus
from lerobot.motors.damiao.tables import MOTOR_LIMIT_PARAMS, MotorType

from .config_robot import DEFAULT_JOINT_NAMES, DEFAULT_URDF, default_joints

LOG = logging.getLogger(__name__)
DEFAULT_SETTINGS = Path(__file__).with_name('gravity_settings.json')


class GravityModel:
    """Fixed-base URDF dynamics, with explicit scalar joint and mimic mapping."""

    def __init__(self, urdf, names, gravity=(0., 0., -9.81), gripper_rad=0.):
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.model.gravity.linear = np.asarray(gravity, dtype=float)
        self.data = self.model.createData()
        self.q0 = pin.neutral(self.model)
        self.indices = {}
        for name, urdf_name in names.items():
            joint = self._joint(urdf_name)
            self.indices[name] = (joint.idx_q, joint.idx_v)
        self.mimics = []
        # Pinocchio's default URDF import exposes mimic joints independently.
        # Populate them explicitly so finger mass/COM follow the URDF constraint.
        for element in ET.parse(urdf).getroot().findall('joint'):
            if element.get('name', '').endswith('finger_joint1'):
                self.q0[self._joint(element.get('name')).idx_q] = gripper_rad
            mimic = element.find('mimic')
            if mimic is not None:
                self.mimics.append((self._joint(element.get('name')).idx_q,
                                    self._joint(mimic.get('joint')).idx_q,
                                    float(mimic.get('multiplier', 1)), float(mimic.get('offset', 0))))

    def _joint(self, name):
        if not self.model.existJointName(name):
            raise ValueError(f'URDF joint not found: {name}')
        joint = self.model.joints[self.model.getJointId(name)]
        if joint.nq != 1 or joint.nv != 1:
            raise ValueError(f'Expected a scalar URDF joint: {name}')
        return joint

    def configuration(self, positions):
        q = self.q0.copy()
        for name, value in positions.items():
            q[self.indices[name][0]] = value
        for dst, src, multiplier, offset in self.mimics:
            q[dst] = multiplier*q[src] + offset
        return q

    def torques(self, positions):
        g = pin.computeGeneralizedGravity(self.model, self.data, self.configuration(positions))
        return {name: float(g[idx_v]) for name, (_, idx_v) in self.indices.items()}


def load_joints(sides, calibration_paths=()):
    specs = {n: s for n, s in default_joints().items()
             if n.split('_')[0] in sides and not n.endswith('gripper')}
    rows = {}
    for path in calibration_paths:
        content = json.loads(Path(path).read_text())
        if content.get('position_unit') != 'rad' or content.get('schema_version') != 1:
            raise ValueError('Use OpenAppleArm schema_version=1 calibration in radians')
        rows.update(content['joints'])
    if calibration_paths and not specs.keys() <= rows.keys():
        raise ValueError('Calibration files must cover all selected arm joints')
    for name, spec in specs.items():
        for field in ('id', 'recv_id', 'model', 'direction', 'offset_rad', 'min_rad', 'max_rad'):
            if name in rows:
                setattr(spec, field, rows[name][field])
        spec.validate(name)
    return specs


def load_control_settings(path, specs, kp, kd):
    """Editable per-joint gains, torque scaling, coordinate and limit overrides."""
    rows = json.loads(Path(path).read_text()) if path else {}
    allowed = {'kp', 'kd', 'torque_scale', 'max_torque_nm', 'direction', 'offset_deg', 'min_deg', 'max_deg'}
    for name, row in rows.items():
        if name not in DEFAULT_JOINT_NAMES or name.endswith('gripper') or set(row)-allowed:
            raise ValueError(f'Unknown joint or control setting: {name}')
        if not all(math.isfinite(v) for v in row.values()):
            raise ValueError(f'{name}: settings must be finite')
    controls = {}
    for name, spec in specs.items():
        row = rows.get(name, {})
        if 'direction' in row:
            spec.direction = row['direction']
        for source, dest in (('offset_deg', 'offset_rad'), ('min_deg', 'min_rad'), ('max_deg', 'max_rad')):
            if source in row:
                setattr(spec, dest, math.radians(row[source]))
        spec.validate(name)
        tmax = MOTOR_LIMIT_PARAMS[MotorType[spec.model.upper()]][2]
        control = dict(kp=row.get('kp', kp), kd=row.get('kd', kd),
                       torque_scale=row.get('torque_scale', 1.), max_torque_nm=row.get('max_torque_nm', tmax))
        if (not 0 <= control['kp'] <= 500 or not 0 <= control['kd'] <= 5
                or not 0 <= control['torque_scale'] <= 1 or not 0 < control['max_torque_nm'] <= tmax):
            raise ValueError(f'{name}: invalid gain, torque scale (0..1), or torque limit (0..{tmax})')
        controls[name] = control
    return controls


def read_feedback(buses, timeout=.35):
    # One request per joint returns all five fields from the same frame.
    feedback = {}
    for bus in buses.values():
        for name in bus.motors:
            state = bus.read_state(name, timeout=timeout, fresh=True)
            if not all(math.isfinite(float(state[k])) for k in
                       ('position', 'velocity', 'torque', 'temp_mos', 'temp_rotor')):
                raise ValueError(f'{name}: non-finite motor feedback')
            feedback[name] = state
    return feedback


def feedback_positions(feedback, specs):
    return {n: specs[n].direction*(math.radians(s['position'])-specs[n].offset_rad)
            for n, s in feedback.items()}


def mit_commands(specs, gravity, targets, kp, kd, scale, controls=None):
    """URDF radians/N.m -> native MIT motor degrees/N.m; no hidden sign flip."""
    commands = {}
    for name, spec in specs.items():
        control = (controls or {}).get(name, {})
        target = min(max(targets[name], spec.min_rad), spec.max_rad)
        raw_deg = math.degrees(spec.offset_rad + spec.direction*target)
        commands[name] = (control.get('kp', kp), control.get('kd', kd), raw_deg, 0.,
                          spec.direction*scale*control.get('torque_scale', 1.)*gravity[name])
    return commands


def check_position_limits(specs, positions, tolerance):
    for name, q in positions.items():
        spec = specs[name]
        if not math.isfinite(q) or q < spec.min_rad-tolerance or q > spec.max_rad+tolerance:
            raise RuntimeError(f'{name}: q={math.degrees(q):.3f} deg outside soft limits '
                               f'[{math.degrees(spec.min_rad):.3f}, {math.degrees(spec.max_rad):.3f}] deg')


def limit_feedforward(specs, positions, commands, controls, margin):
    """Fade outward feedforward near a limit, in joint coordinates, then cap it.

    This is a command-side soft limit, not a mechanical stop or a bound on
    actual motor torque. Damping remains active. No inward spring is injected.
    """
    result, details = {}, {}
    for name, command in commands.items():
        spec, q = specs[name], positions[name]
        tau = spec.direction*command[4]
        boundary = 'none'
        width = min(margin, (spec.max_rad-spec.min_rad)/2)
        if tau < 0 and q < spec.min_rad+width:
            tau *= max(0., min(1., (q-spec.min_rad)/width))
            boundary = 'lower'
        elif tau > 0 and q > spec.max_rad-width:
            tau *= max(0., min(1., (spec.max_rad-q)/width))
            boundary = 'upper'
        cap = controls[name]['max_torque_nm']
        clipped = min(max(tau, -cap), cap)
        result[name] = (*command[:4], spec.direction*clipped)
        details[name] = dict(boundary=boundary, torque_capped=clipped != tau)
    return result, details


def ramp_scale(elapsed, seconds):
    x = min(max(elapsed/seconds, 0.), 1.) if seconds else 1.
    return x*x*(3.-2.*x)


def report(positions, gravity, commands, elapsed=0., work_ms=0., *, details=None, ramp=1.,
           feedback=None, sources=None, output_format='json', phase='control'):
    joints = {}
    for name, q in positions.items():
        state = (feedback or {}).get(name, {})
        fields = {dst: round(float(state[src]), 4) if src in state else None
                  for src, dst in (('position', 'motor_position_deg'), ('velocity', 'motor_velocity_deg_s'),
                                   ('torque', 'motor_torque_nm'), ('temp_mos', 'temp_mos_c'),
                                   ('temp_rotor', 'temp_rotor_c'))}
        joints[name] = dict(q_deg=round(math.degrees(q), 3), tau_g_nm=round(gravity[name], 4),
                           motor_target_deg=round(commands[name][2], 3),
                           tau_ff_motor_nm=round(commands[name][4], 4), kp=commands[name][0],
                           kd=commands[name][1], feedback_source=(sources or {}).get(name, 'offline'),
                           **fields, **(details or {}).get(name, {}))
    data = dict(phase=phase, elapsed_s=round(elapsed, 3), work_ms=round(work_ms, 2),
                ramp=round(ramp, 4), joints=joints)
    if output_format == 'json':
        return json.dumps(data, ensure_ascii=False)
    rows = [f"{phase} | t={elapsed:.3f}s  work={work_ms:.2f}ms  ramp={ramp:.3f}",
            f"{'joint':<14} {'q_urdf':>8} {'q_motor':>8} {'dq_motor':>9} {'tau_fb':>8} "
            f"{'g_joint':>8} {'ff_motor':>8} {'MOS/rot':>7} {'src':>7} {'limit':>5} {'cap':>3}",
            f"{'':14} {'deg':>8} {'deg':>8} {'deg/s':>9} {'Nm':>8} {'Nm':>8} {'Nm':>8} {'C':>7}"]
    def number(value, width, precision=3):
        return f'{value:>{width}.{precision}f}' if value is not None else f'{"--":>{width}}'
    for name, row in joints.items():
        temps = (f"{row['temp_mos_c']:.0f}/{row['temp_rotor_c']:.0f}"
                 if row['temp_mos_c'] is not None else '--')
        rows.append(f"{name:<14} {row['q_deg']:8.3f} {number(row['motor_position_deg'], 8)} "
                    f"{number(row['motor_velocity_deg_s'], 9)} {number(row['motor_torque_nm'], 8)} "
                    f"{row['tau_g_nm']:8.3f} {row['tau_ff_motor_nm']:8.3f} {temps:>7} "
                    f"{row['feedback_source']:>7} {row.get('boundary', 'none'):>5} "
                    f"{'yes' if row.get('torque_capped') else '-':>3}")
    return '\n'.join(rows)


def log_report(args, *values, level=logging.INFO, **kwargs):
    text = report(*values, output_format=args.output_format, **kwargs)
    LOG.log(level, '%s%s', '\n' if args.output_format == 'table' else '', text)


def run_control(args, specs, model, bus_factory=DamiaoMotorsBus):
    sides = ('left', 'right') if args.side == 'both' else (args.side,)
    controls = load_control_settings(args.joint_settings, specs, args.kp, args.kd)
    margin = math.radians(args.limit_margin_deg)
    buses = {}
    connected, enabled = [], []
    positions, feedback, commands, details = {}, {}, {}, {}
    start = time.monotonic()
    try:
        for side in sides:
            motors = {n: Motor(id=s.id, model=s.model, norm_mode=MotorNormMode.DEGREES,
                               motor_type_str=s.model, recv_id=s.recv_id)
                      for n, s in specs.items() if n.startswith(side+'_')}
            bus = bus_factory(port=getattr(args, side+'_interface'), motors=motors,
                              can_interface='socketcan', use_can_fd=True,
                              bitrate=1_000_000, data_bitrate=5_000_000)
            buses[side] = bus
            bus.connect(handshake=False)
            connected.append(bus)
        feedback = read_feedback(buses, args.read_timeout)
        initial = positions = feedback_positions(feedback, specs)
        sources = dict.fromkeys(specs, 'read')
        gravity = model.torques(initial)
        preview = mit_commands(specs, gravity, initial, args.kp, args.kd, args.scale, controls)
        preview, details = limit_feedforward(specs, initial, preview, controls, margin)
        commands = preview
        if args.inspect:
            print(report(initial, gravity, preview, details=details, feedback=feedback,
                         sources=sources, output_format=args.output_format, phase='inspect (not sent)'))
            return
        log_report(args, initial, gravity, preview, details=details, feedback=feedback,
                   sources=sources, phase='preview (not sent)')
        check_position_limits(specs, initial, math.radians(args.limit_tolerance_deg))
        neutral = mit_commands(specs, dict.fromkeys(specs, 0.), initial, 0., 0., 0.)
        for side, bus in buses.items():
            bus.sync_write_mit({n: neutral[n] for n in bus.motors})
            enabled.append(bus)  # also clean up a partially failed enable call
            for name in bus.motors:
                bus.enable_torque(name)
                # Normal startup applies g(q) immediately after FC. An explicit
                # nonzero --ramp-seconds opts into a zero-feedforward start.
                startup_tau = preview[name][4] if args.ramp_seconds == 0 else 0.
                bus.write_mit(name, 0., controls[name]['kd'], neutral[name][2], 0., startup_tau)
        start = next_tick = time.monotonic()
        next_log, cycles = 0., 0
        while args.duration == 0 or time.monotonic()-start < args.duration:
            tick = time.monotonic()
            feedback = read_feedback(buses, args.read_timeout)
            positions = feedback_positions(feedback, specs)
            sources = dict.fromkeys(specs, 'read')
            now = time.monotonic()
            check_position_limits(specs, positions, math.radians(args.limit_tolerance_deg))
            gravity = model.torques(positions)
            targets = {name: initial[name] if controls[name]['kp'] else positions[name] for name in specs}
            alpha = ramp_scale(now-start, args.ramp_seconds)
            commands = mit_commands(specs, gravity, targets, args.kp, args.kd, args.scale*alpha, controls)
            commands, details = limit_feedforward(specs, positions, commands, controls, margin)
            for side, bus in buses.items():
                replies = bus.sync_write_mit({n: commands[n] for n in bus.motors}, return_feedback=True)
                feedback.update(replies)
                sources.update(dict.fromkeys(replies, 'mit'))
            elapsed = time.monotonic()-start
            if elapsed >= next_log:
                log_report(args, positions, gravity, commands, elapsed, (time.monotonic()-tick)*1000,
                           details=details, ramp=alpha, feedback=feedback, sources=sources)
                next_log = elapsed + args.log_period
            cycles += 1
            next_tick += 1./args.rate
            delay = next_tick-time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()  # no catch-up bursts after an overrun
        LOG.info('Finished %d cycles in %.3f s', cycles, time.monotonic()-start)
    except Exception:
        if positions and commands:
            # Keep the last complete snapshot even when a limit trips between
            # periodic prints. FF columns are the previous plan, not an ACK.
            error_details = {n: dict(details.get(n, {}), boundary=(
                'above' if q > specs[n].max_rad else 'below' if q < specs[n].min_rad
                else details.get(n, {}).get('boundary', 'none'))) for n, q in positions.items()}
            log_report(args, positions, model.torques(positions), commands, time.monotonic()-start,
                       feedback=feedback, sources=sources, details=error_details,
                       phase='error: last complete feedback / last plan',
                       level=logging.ERROR)
        raise
    finally:
        failures = []
        for bus in reversed(connected):
            try:
                if bus in enabled:
                    bus.disable_torque(list(bus.motors))
            except Exception as exc:
                LOG.exception('Disable failed on %s', bus.port)
                failures.append(exc)
            finally:
                try:
                    bus.disconnect(disable_torque=False)
                except Exception as exc:
                    LOG.exception('Disconnect failed on %s', bus.port)
                    failures.append(exc)
        if failures:
            raise RuntimeError(f'CAN cleanup failed: {failures}')


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--side', choices=('left', 'right', 'both'), default='left')
    p.add_argument('--left-interface', default='can0')
    p.add_argument('--right-interface', default='can1')
    p.add_argument('--urdf', type=Path, default=DEFAULT_URDF)
    p.add_argument('--joint-map', type=Path, help='JSON {application_joint: URDF_joint} overrides')
    p.add_argument('--calibration', type=Path, nargs='+', default=[], help='Existing calibration JSON(s); never sets zero')
    p.add_argument('--joint-settings', type=Path, default=DEFAULT_SETTINGS,
                   help='Per-joint gains/scales/caps and optional direction/offset/soft-limit overrides')
    p.add_argument('--gravity', type=float, nargs=3, default=(0., 0., -9.81), metavar=('GX', 'GY', 'GZ'))
    p.add_argument('--gripper-rad', type=float, default=0., help='Fixed URDF finger angle used by the model')
    p.add_argument('--kp', type=float, default=0., help='Nonzero: hold initial pose, N.m/rad')
    p.add_argument('--kd', type=float, default=.2, help='Damping, N.m.s/rad')
    p.add_argument('--scale', type=float, default=1., help='Global gravity multiplier 0..1, multiplied by per-joint torque_scale')
    p.add_argument('--rate', type=float, default=100., help='Requested loop Hz; actual work_ms is logged')
    p.add_argument('--duration', type=float, default=0., help='Seconds; 0 runs until Ctrl+C')
    p.add_argument('--log-period', type=float, default=.5)
    p.add_argument('--ramp-seconds', type=float, default=0., help='Optional feedforward startup ramp; default 0 applies full gravity immediately')
    p.add_argument('--limit-margin-deg', type=float, default=5., help='Fade outward feedforward inside this boundary zone')
    p.add_argument('--limit-tolerance-deg', type=float, default=.5, help='Beyond limit + tolerance: disable and exit')
    p.add_argument('--read-timeout', type=float, default=.35, help='One fresh full-state request timeout, seconds')
    p.add_argument('--output-format', choices=('table', 'json'), default='table', help='Readable table or structured JSON logs')
    p.add_argument('--debug', action='store_true', help='Also enable LeRobot/python-can debug logs')
    p.add_argument('--offline', action='store_true', help='Compute one pose; do not construct/open a CAN bus')
    p.add_argument('--inspect', action='store_true', help='Read actual pose and print torques/limits; never enable or write MIT')
    p.add_argument('--pose-deg', type=float, nargs=7, default=[0.]*7, help='Offline URDF J1-J7 angles, reused for both sides')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    numeric = (args.kp, args.kd, args.scale, args.rate, args.duration, args.log_period,
               args.gripper_rad, args.ramp_seconds, args.limit_margin_deg, args.limit_tolerance_deg,
               args.read_timeout, *args.gravity, *args.pose_deg)
    if (not all(math.isfinite(v) for v in numeric) or not 0 <= args.kp <= 500
            or not 0 <= args.kd <= 5 or not 0 <= args.scale <= 1 or args.rate <= 0
            or args.log_period <= 0 or args.duration < 0 or args.ramp_seconds < 0
            or args.limit_margin_deg <= 0 or args.limit_tolerance_deg < 0
            or args.read_timeout <= 0):
        p.error('Use finite values: Kp 0..500, Kd 0..5, scale 0..1; positive rate/log period/read timeout/margin; '
                'nonnegative duration/ramp/tolerance')
    if args.side == 'both' and args.left_interface == args.right_interface:
        p.error('Two arms need distinct CAN interfaces')
    logging.basicConfig(level=logging.DEBUG if args.debug else logging.INFO,
                        format='%(asctime)s %(levelname)s %(message)s', force=True)
    sides = ('left', 'right') if args.side == 'both' else (args.side,)
    specs = load_joints(sides, args.calibration)
    controls = load_control_settings(args.joint_settings, specs, args.kp, args.kd)
    names = {n: DEFAULT_JOINT_NAMES[n] for n in specs}
    if args.joint_map:
        names.update(json.loads(args.joint_map.read_text()))
        names = {n: names[n] for n in specs}
    model = GravityModel(args.urdf, names, args.gravity, args.gripper_rad)
    LOG.info('Joint settings:\n%s\n%s',
             f"{'joint':<14} {'model':<8} {'dir':>3} {'offset':>8} {'min':>8} {'max':>8} {'Kp':>6} {'Kd':>6} {'scale':>6} {'FF cap':>7}",
             '\n'.join(f"{n:<14} {s.model:<8} {s.direction:>3g} {math.degrees(s.offset_rad):8.2f} "
                       f"{math.degrees(s.min_rad):8.2f} {math.degrees(s.max_rad):8.2f} "
                       f"{controls[n]['kp']:6g} {controls[n]['kd']:6g} {controls[n]['torque_scale']:6g} "
                       f"{controls[n]['max_torque_nm']:7g}" for n, s in specs.items()))
    LOG.info('q_urdf: measured feedback mapped to URDF coordinates, not a model-predicted target; '
             'g_joint: model gravity torque. q_motor/dq_motor/tau_fb/ff_motor: motor coordinates. '
             'q_urdf is the pre-command refresh pose; other feedback fields come from src. '
             'src=mit: MIT reply; src=read: current refresh reply (no MIT reply in this cycle). '
             'tau_fb is decoded motor telemetry, not an independent load measurement.')
    LOG.info('URDF=%s; gravity=%s; Kp=%g Kd=%g scale=%g; fixed gripper=%g rad',
             args.urdf, args.gravity, args.kp, args.kd, args.scale, args.gripper_rad)
    if not args.calibration:
        LOG.info('No SI calibration loaded; nominal zero mapping is used before joint-settings overrides. See final mapping above.')
    if args.offline:
        positions = {n: math.radians(args.pose_deg[int(n.rsplit('_', 1)[1])-1]) for n in specs}
        gravity = model.torques(positions)
        commands = mit_commands(specs, gravity, positions, args.kp, args.kd, args.scale, controls)
        commands, details = limit_feedforward(specs, positions, commands, controls, math.radians(args.limit_margin_deg))
        print(report(positions, gravity, commands, details=details, output_format=args.output_format, phase='offline'))
        return
    if not hasattr(DamiaoMotorsBus, 'read_state'):
        raise RuntimeError('Apply the LeRobot MIT extension: python scripts/apply_lerobot_mit_patch.py')
    LOG.info('%s on %s', 'Read-only inspection' if args.inspect else 'Starting physical MIT gravity compensation; Ctrl+C disables selected joints', args.side)
    try:
        run_control(args, specs, model)
    except KeyboardInterrupt:
        LOG.info('Stopped by Ctrl+C; cleanup attempted for all selected joints')


if __name__ == '__main__':
    main()
