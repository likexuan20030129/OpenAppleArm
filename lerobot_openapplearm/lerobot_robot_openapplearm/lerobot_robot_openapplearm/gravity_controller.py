"""Persistent gravity compensation on the Robot's existing motor buses."""
from __future__ import annotations

import logging
import math
from threading import Event, Lock, Thread, current_thread
import time

from .config_robot import DEFAULT_JOINT_NAMES
from .gravity_compensation import GravityModel, check_position_limits, limit_feedforward, load_control_settings

LOG = logging.getLogger(__name__)


class _ControlStopped(RuntimeError):
    """Cancellation requested by disconnect, rather than a feedback fault."""


class GravityController:
    """Serialize CAN with Robot calls and keep the last valid position action."""

    def __init__(self, buses, specs, config, lock, on_error):
        self.buses, self.specs, self.config = buses, specs, config
        self.lock, self.on_error = lock, on_error
        # Snapshot copies never wait for a CAN transaction. Lock order is CAN
        # then snapshot; snapshot readers never acquire the CAN lock.
        self._snapshot_lock = Lock()
        self.arm_specs = {n:s for n,s in specs.items() if not n.endswith('gripper')}
        self.model = GravityModel(config.gravity_urdf, {n:DEFAULT_JOINT_NAMES[n] for n in self.arm_specs})
        self.controls = load_control_settings(None, self.arm_specs, 0., config.gravity_kd)
        self.stop_event = Event()
        self.thread = None
        self.positions, self.targets, self.applied = {}, {}, {}
        self.velocities, self.extra_torques = {}, {}
        self.feedback_at = 0.
        self.has_action = False
        self.mode = None

    def set_mode(self, active):
        if active == self.mode:
            return
        for bus in self.buses.values():
            gains = {}
            for n in bus.joints:
                tracking = active or n.endswith('gripper')
                gains[n] = (self.config.kp_overrides.get(n, self.config.kp) if tracking else 0.,
                            self.config.kd_overrides.get(n, self.config.kd) if tracking else self.config.gravity_kd)
            bus.set_gains(gains)
        self.mode = active
        LOG.info('Follower mode: %s', 'position + gravity' if active else 'gravity only (arm Kp=0)')

    def feedforward(self, positions, extra=None):
        q = {n:positions[n] for n in self.arm_specs}
        check_position_limits(self.arm_specs, q, self.config.measured_limit_tolerance_rad)
        gravity = self.model.torques(q)
        extra = extra or {}
        commands = {n:(0., 0., 0., 0., s.direction*(gravity[n]+extra.get(n, 0.)))
                    for n,s in self.arm_specs.items()}
        commands, _ = limit_feedforward(self.arm_specs, q, commands, self.controls, math.radians(5.))
        return {n:self.specs[n].direction*commands[n][4] if n in commands else extra.get(n, 0.)
                for n in self.specs}

    def _apply(self):
        if self.stop_event.is_set():
            raise _ControlStopped('Gravity controller is stopped')
        active = self.has_action
        self.set_mode(active)
        targets = {n:self.targets[n] if active or n.endswith('gripper') else
                   min(max(self.positions[n], s.min_rad), s.max_rad) for n,s in self.specs.items()}
        torque = self.feedforward(self.positions, self.extra_torques if active else None)
        applied = {}
        for bus in self.buses.values():
            applied.update(bus.write_positions(
                {n:targets[n] for n in bus.joints},
                velocities={n:self.velocities.get(n, 0.) if active else 0. for n in bus.joints},
                torques={n:torque[n] for n in bus.joints}))
        self.applied = applied
        return dict(applied)

    def step(self):
        with self.lock:
            if self.stop_event.is_set():
                return dict(self.applied)
            positions = {}
            for bus in self.buses.values():
                positions.update({n:s.position for n,s in bus.read_states().items()})
            for n,q in positions.items():
                s = self.specs[n]
                tolerance = self.config.measured_limit_tolerance_rad
                if not s.min_rad-tolerance <= q <= s.max_rad+tolerance:
                    raise RuntimeError(f'{n}: measured position crossed joint limits')
            with self._snapshot_lock:
                self.positions, self.feedback_at = positions, time.monotonic()
            return self._apply()

    def snapshot(self):
        with self._snapshot_lock:
            timeout = max(b.config.state_timeout_s for b in self.buses.values())
            if time.monotonic()-self.feedback_at > timeout:
                raise TimeoutError('Gravity controller feedback is stale')
            return dict(self.positions)

    def submit(self, targets, velocities, torques):
        with self.lock:
            self.snapshot()
            self.targets = dict(targets)
            self.velocities, self.extra_torques = dict(velocities), dict(torques)
            self.has_action = True
            return self._apply()

    def start(self, initial):
        self.targets = dict(initial)
        self.step()
        self.thread = Thread(target=self._run, name='openapplearm-gravity', daemon=True)
        self.thread.start()

    def _run(self):
        period = 1./self.config.gravity_rate_hz
        while not self.stop_event.is_set():
            tick = time.monotonic()
            try:
                self.step()
            except _ControlStopped:
                # stop() can run while a feedback read is in flight. The read
                # finishes before _apply notices cancellation; this is normal.
                return
            except Exception as exc:
                self.stop_event.set()
                LOG.exception('Gravity control stopped')
                try:
                    self.on_error(exc)
                except Exception:
                    LOG.exception('Gravity controller cleanup failed')
                return
            remaining = period-(time.monotonic()-tick)
            # wait(0) can let an overrunning worker immediately reacquire the
            # CAN lock ahead of send_action, starving the foreground loop.
            self.stop_event.wait(remaining if remaining > 0 else min(period, .001))

    def stop(self):
        self.stop_event.set()
        if self.thread is not None and self.thread is not current_thread():
            timeout = sum(len(b.joints)*b.config.state_timeout_s for b in self.buses.values())+1.
            self.thread.join(timeout)
            if self.thread.is_alive():
                raise RuntimeError('Gravity controller did not stop; CAN buses remain open')
