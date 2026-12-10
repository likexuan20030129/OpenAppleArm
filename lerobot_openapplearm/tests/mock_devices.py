"""Test-only doubles of the public LeRobot motor API and synthetic cameras.

No protocol simulator or hardware fallback is installed by production code.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import runpy
import sys
import time

import numpy as np
from lerobot.cameras import Camera, CameraConfig


class MockDamiaoMotorsBus:
    """Public-API test double; positions and velocities are in degrees."""
    instances = []
    events = []

    def __init__(self, port, motors, **kwargs):
        self.port, self.motors, self.options = port, motors, kwargs
        self.is_connected = False
        self.positions = {name: 0. for name in motors}
        self.velocities = {name: 0. for name in motors}
        self.torques = {name: 0. for name in motors}
        self.temperatures = {name: 25. for name in motors}
        self.enabled = set()
        self.gains = {name: {'Kp': 10., 'Kd': .5} for name in motors}
        self.calls = []
        self.missing = set()
        self.frozen = set()
        self.fail_enable = self.fail_disable = False
        self.on_call = None
        self.animate_leader = all(m.model == 'dmh3510' for m in motors.values())
        self.started = time.monotonic()
        self.instances.append(self)

    def log(self, *event):
        self.calls.append(event)
        self.events.append((self.port, *event))
        if self.on_call:
            self.on_call(self, event)

    def names(self, motors):
        return list(self.motors) if motors is None else ([motors] if isinstance(motors,str) else list(motors))

    def connect(self, handshake=True):
        self.log('connect', handshake)
        self.is_connected = True
        if handshake:self.enable_torque()

    def disconnect(self, disable_torque=True):
        self.log('disconnect', disable_torque)
        if disable_torque:self.disable_torque()
        self.is_connected = False

    def _prepare_read(self, motor):
        if not self.is_connected:raise RuntimeError('Disconnected mock')
        if motor in self.missing:raise ConnectionError(f'{motor}: no response')
        if self.animate_leader and motor not in self.frozen:
            # A small trajectory inside nominal URDF limits, for CLI smoke tests.
            elapsed = time.monotonic()-self.started
            negative = motor.endswith(('_joint_2', '_joint_3', '_joint_4', '_joint_5')) or motor == 'left_gripper'
            self.positions[motor] = (-1 if negative else 1)*math.degrees(.025*(1-math.cos(.6*elapsed)))

    def read(self, data_name, motor, *, timeout=None, fresh=False):
        self.log('read', data_name, motor)
        self._prepare_read(motor)
        return {'Present_Position': self.positions[motor],
                'Present_Velocity': self.velocities[motor], 'Present_Torque': self.torques[motor],
                'Temperature_MOS': self.temperatures[motor],
                'Temperature_Rotor': self.temperatures[motor]}[data_name]

    def state(self, motor):
        return dict(position=self.positions[motor], velocity=self.velocities[motor],
                    torque=self.torques[motor], temp_mos=self.temperatures[motor],
                    temp_rotor=self.temperatures[motor])

    def read_state(self, motor, *, timeout=None, fresh=False):
        self.log('read_state', motor, timeout, fresh)
        self._prepare_read(motor)
        return self.state(motor)

    def sync_read_all_states(self, motors=None, *, num_retry=0, fresh=False, timeout=None):
        names = self.names(motors)
        self.log('sync_read_all_states', tuple(names), fresh)
        states = {}
        for name in names:
            if name in self.missing:
                continue
            self._prepare_read(name)
            states[name] = self.state(name)
        return states

    def check_dmh3510_mit_limits(self, motors=None, *, write=False, require_mit=False):
        self.log('check_dmh3510_mit_limits', tuple(self.names(motors)), write, require_mit)

    def store_parameters(self, motors=None):
        self.log('store_parameters', tuple(self.names(motors)))

    def write(self, data_name, motor, value, *, velocity=0., torque=0.):
        self.log('write', data_name, motor, value)
        if not self.is_connected:raise RuntimeError('Disconnected mock')
        if data_name in ('Kp', 'Kd'):self.gains[motor][data_name] = value
        elif data_name == 'Goal_Position':
            self.velocities[motor],self.torques[motor]=velocity,torque
            if motor in self.enabled and motor not in self.frozen:self.positions[motor] = value
        else:raise ValueError(f'Unsupported public write: {data_name}')

    def sync_write(self, data_name, values, *, velocities=None, torques=None):
        self.log('sync_write', data_name, dict(values))
        for name,value in values.items():
            self.write(data_name,name,value,velocity=(velocities or {}).get(name,0.),torque=(torques or {}).get(name,0.))

    def write_mit(self, motor, kp, kd, position_degrees, velocity_deg_per_sec=0., torque=0., *, return_feedback=False):
        self.log('write_mit',motor,kp,kd,position_degrees,velocity_deg_per_sec,torque)
        self.velocities[motor],self.torques[motor]=velocity_deg_per_sec,torque
        if kp and motor in self.enabled and motor not in self.frozen:
            self.positions[motor]=position_degrees
        return self.state(motor) if return_feedback and motor not in self.missing else None

    def sync_write_mit(self, commands, *, return_feedback=False):
        self.log('sync_write_mit',dict(commands))
        for name,values in commands.items():self.write_mit(name,*values)
        return {n:self.state(n) for n in commands if n not in self.missing} if return_feedback else None

    def enable_torque(self, motors=None, num_retry=0):
        names = self.names(motors)
        self.log('enable_torque', tuple(names))
        self.enabled.update(names)
        if self.fail_enable:raise RuntimeError('Injected enable failure')

    def disable_torque(self, motors=None, num_retry=0):
        names = self.names(motors)
        self.log('disable_torque', tuple(names))
        if self.fail_disable:raise RuntimeError('Injected disable failure')
        self.enabled.difference_update(names)

    def set_zero_position(self, motors=None):
        names = self.names(motors)
        self.log('set_zero_position', tuple(names))
        for name in names:self.positions[name] = 0.


@dataclass(kw_only=True)
class MockCameraConfig(CameraConfig):
    """Synthetic paced video source, only used when explicitly selected."""
    fps: int = 30
    width: int = 160
    height: int = 120
    seed: int = 0
    use_depth: bool = False
    freeze_after_s: float | None = None


class MockCamera(Camera):
    def __init__(self, config: MockCameraConfig):
        super().__init__(config)
        self.config = config
        if min(self.fps, self.width, self.height) <= 0:
            raise ValueError("Mock camera dimensions and fps must be positive")
        self.use_rgb = True
        self.use_depth = config.use_depth
        self._connected = False
        self._frame_index = -1
        self._consumed = -1
        self._frame = None
        self.last_frame_time = 0.0

    @property
    def is_connected(self):
        return self._connected

    @staticmethod
    def find_cameras():
        return []

    def connect(self, warmup=True):
        if self._connected:
            raise RuntimeError("Mock camera is already connected")
        self._start = time.monotonic()
        self._connected = True
        self._update()

    def _update(self):
        if not self._connected:
            raise RuntimeError("Mock camera is disconnected")
        elapsed = time.monotonic() - self._start
        if self.config.freeze_after_s is not None:
            elapsed = min(elapsed, self.config.freeze_after_s)
        index = int(elapsed * self.fps)
        if index == self._frame_index:
            return
        self._frame_index = index
        self.last_frame_time = self._start + index / self.fps
        y, x = np.indices((self.height, self.width))
        self._frame = np.stack((
            (x + index * 7 + self.config.seed * 41) % 256,
            (y * 2 + index * 3) % 256,
            (x + y + index * 11) % 256,
        ), axis=-1).astype(np.uint8)
        self._frame[:8, :, :] = index % 256

    def read_latest(self, max_age_ms=500):
        self._update()
        if (time.monotonic() - self.last_frame_time) * 1000 > max_age_ms:
            raise TimeoutError("Mock camera frame is stale")
        return self._frame.copy()

    def async_read(self, timeout_ms=200):
        deadline = time.monotonic() + timeout_ms / 1000
        while True:
            frame = self.read_latest()
            if self._frame_index != self._consumed:
                self._consumed = self._frame_index
                return frame
            if time.monotonic() >= deadline:
                raise TimeoutError("No new mock video frame")
            time.sleep(min(0.002, 1 / self.fps))

    def read(self):
        return self.async_read(2000)

    def read_latest_depth(self, max_age_ms=500):
        if not self.use_depth:
            raise RuntimeError("Depth is disabled")
        self.read_latest(max_age_ms)
        y, x = np.indices((self.height, self.width))
        return (500 + x + y + self._frame_index).astype(np.uint16)[..., None]

    def disconnect(self):
        self._connected = False


def register_mock_devices(*, start_follower_open=False):
    """Patch only the explicitly requested test backend, never SocketCAN."""
    from lerobot_robot_openapplearm import motor_bus
    if not getattr(motor_bus.DamiaoMotorsBus, 'test_factory', False):
        real_constructor = motor_bus.DamiaoMotorsBus
        def factory(**kwargs):
            if kwargs.get('can_interface') == 'openapplearm_mock':
                bus = MockDamiaoMotorsBus(**kwargs)
                if start_follower_open and not bus.animate_leader:
                    from lerobot_robot_openapplearm.config_robot import default_joints
                    specs = default_joints()
                    if 'left_gripper' in bus.positions:
                        bus.positions['left_gripper'] = math.degrees(specs['left_gripper'].max_rad)
                    if 'right_gripper' in bus.positions:
                        bus.positions['right_gripper'] = math.degrees(specs['right_gripper'].min_rad)
                return bus
            return real_constructor(**kwargs)
        factory.test_factory = True
        motor_bus.DamiaoMotorsBus = factory
    if 'openapplearm_mock' not in CameraConfig.get_known_choices():
        CameraConfig.register_subclass('openapplearm_mock', MockCameraConfig)


if __name__ == '__main__':
    import mock_devices
    if len(sys.argv) < 2 or not sys.argv[1].startswith('lerobot.scripts.'):
        raise SystemExit('Usage: python tests/mock_devices.py lerobot.scripts.<entrypoint> [arguments]')
    module = sys.argv.pop(1)
    mock_devices.register_mock_devices(start_follower_open=module.endswith(('lerobot_teleoperate', 'lerobot_record')))
    sys.argv[0] = module
    runpy.run_module(module, run_name='__main__')
