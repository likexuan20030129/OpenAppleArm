"""Application units and permissions around the documented LeRobot motor API.

No transport wrapper, subclass of DamiaoMotorsBus, CAN frames, register access,
private codec/cache access or firmware configuration lives here.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import re
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.damiao import DamiaoMotorsBus
from lerobot.motors.damiao.tables import MOTOR_LIMIT_PARAMS, MotorType


@dataclass
class BusConfig:
    backend: str = 'socketcan'
    channel: str = 'can0'
    bitrate: int = 1_000_000
    data_bitrate: int = 5_000_000
    fd: bool = True
    allow_motion: bool = False
    state_timeout_s: float = .35

    def __post_init__(self):
        if self.backend not in ('socketcan', 'mock'):
            raise ValueError('Use socketcan, or explicitly registered test-only mock')
        if not isinstance(self.channel,str) or not re.fullmatch(r'[\w.:-]{1,15}',self.channel,flags=re.ASCII):
            raise ValueError('channel must be a Linux CAN interface name')
        if not math.isfinite(self.state_timeout_s) or self.state_timeout_s <= 0:
            raise ValueError('state_timeout_s must be positive')
        if type(self.fd) is not bool or type(self.allow_motion) is not bool:
            raise ValueError('fd and allow_motion must be bool')
        if any(type(v) is not int or v <= 0 for v in (self.bitrate,self.data_bitrate)):
            raise ValueError('CAN bitrates must be positive integers')


@dataclass
class JointSpec:
    id: int
    recv_id: int
    model: str
    direction: int = 1
    offset_rad: float = 0.
    min_rad: float = -3.14
    max_rad: float = 3.14

    def validate(self,name):
        if (type(self.id) is not int or not 1 <= self.id <= 15 or
                type(self.recv_id) is not int or not 1 <= self.recv_id <= 0x7FE or
                self.direction not in (-1,1)):
            raise ValueError(f'{name}: invalid ID, feedback ID or direction')
        if not all(math.isfinite(v) for v in (self.offset_rad,self.min_rad,self.max_rad)) or self.min_rad >= self.max_rad:
            raise ValueError(f'{name}: invalid joint limits')
        if name.endswith('joint_4') and self.min_rad < 0:
            raise ValueError('J4 must retain its nonnegative mechanical boundary')
        if self.model.upper() not in MotorType.__members__:
            raise ValueError(f'{name}: unsupported LeRobot motor model {self.model}')


@dataclass(frozen=True)
class JointState:
    position: float
    velocity: float
    torque: float
    timestamp: float  # host completion time of these public API reads
    temperature: float = 25.


def motor_to_joint(spec,q,dq,tau):
    return spec.direction*(q-spec.offset_rad),spec.direction*dq,spec.direction*tau


class MotorBus:
    """Keep application radians outside LeRobot's documented degree-based API."""

    def __init__(self,config,joints,role='follower'):
        if role not in ('follower','leader') or not joints:
            raise ValueError('Select follower/leader and at least one joint')
        for name,spec in joints.items():spec.validate(name)
        if len({s.id for s in joints.values()}) != len(joints) or len({s.recv_id for s in joints.values()}) != len(joints):
            raise ValueError('Motor IDs and feedback IDs must be unique on one bus')
        self.config,self.joints,self.role=config,joints,role
        motors={n:Motor(id=s.id,model=s.model,norm_mode=MotorNormMode.DEGREES,
                        motor_type_str=s.model,recv_id=s.recv_id) for n,s in joints.items()}
        self.native=DamiaoMotorsBus(port=config.channel,motors=motors,
            can_interface='socketcan' if config.backend=='socketcan' else 'openapplearm_mock',
            use_can_fd=config.fd,bitrate=config.bitrate,data_bitrate=config.data_bitrate)
        self.enabled_by_us=set()  # command ownership, NOT measured motor state
        self.gains={n:(5.,.2) for n in joints}
        self._last_leader_keepalive = -math.inf

    @property
    def is_connected(self):return self.native.is_connected

    @property
    def needs_disable(self):return bool(self.enabled_by_us)

    def protocol_limits(self,name):return MOTOR_LIMIT_PARAMS[MotorType[self.joints[name].model.upper()]]

    def position_lsb(self,name):return 2*self.protocol_limits(name)[0]/65535

    def connect(self):
        if self.is_connected:raise RuntimeError('Already connected')
        self.native.connect(handshake=False)  # public option: default handshake enables motors
        try:
            if self.role == 'leader' and self.config.backend == 'socketcan':
                h3510 = [name for name, joint in self.joints.items() if joint.model.lower() == 'dmh3510']
                if self.config.allow_motion and len(h3510) != len(self.joints):
                    raise ValueError('Active leader feedback requires DMH3510 motors')
                if h3510:
                    self.native.check_dmh3510_mit_limits(h3510, require_mit=self.config.allow_motion)
            return self.read_positions()
        except BaseException:
            self.native.disconnect(disable_torque=False)
            raise

    def _names(self,names):
        names=list(self.joints) if names is None else ([names] if isinstance(names,str) else list(names))
        if not names or len(set(names))!=len(names) or any(n not in self.joints for n in names):
            raise ValueError('Select known, distinct motor names')
        return names

    def _motion_allowed(self):
        if not self.is_connected:raise RuntimeError('Disconnected')
        if self.config.backend!='mock' and not self.config.allow_motion:
            raise PermissionError('Physical commands require allow_motion=True')

    def read_positions(self,names=None):
        if self.role == 'leader':
            return {name: state.position for name, state in self.read_states(names).items()}
        # read() raises when there is no response; batch API can return cached values.
        result={}
        for n in self._names(names):
            value=float(self.native.read('Present_Position',n,timeout=self.config.state_timeout_s))
            if not math.isfinite(value):raise ValueError(f'{n}: non-finite position')
            result[n]=self.joints[n].direction*(math.radians(value)-self.joints[n].offset_rad)
        return result

    def read_states(self,names=None):
        names = self._names(names)
        if self.role == 'leader':
            states = self.native.sync_read_all_states(
                names, num_retry=1, fresh=True, timeout=self.config.state_timeout_s / 2,
            )
            missing = set(names) - states.keys()
            if missing:
                raise ConnectionError(f'{self.config.channel}: no fresh feedback from {sorted(missing)}')
            now = time.monotonic()
            return {name: self._joint_state(name, states[name], now) for name in names}

        result={}
        for n in names:
            started=time.monotonic()
            state=self.native.read_state(n,timeout=self.config.state_timeout_s,fresh=True)
            now=time.monotonic()
            if now-started>self.config.state_timeout_s:raise TimeoutError(f'{n}: telemetry reads exceeded deadline')
            result[n] = self._joint_state(n, state, now)
        return result

    def _joint_state(self, name, state, timestamp):
        q, dq, tau = (float(state[key]) for key in ('position', 'velocity', 'torque'))
        temp = max(float(state['temp_mos']), float(state['temp_rotor']))
        if not all(math.isfinite(value) for value in (q, dq, tau, temp)) or temp >= 70:
            raise RuntimeError(f'{name}: invalid feedback or temperature >=70 C')
        values = motor_to_joint(self.joints[name], math.radians(q), math.radians(dq), tau)
        return JointState(*values, timestamp, temp)

    def keep_leader_feedback_alive(self, states):
        """In explicitly authorized active leader mode, keep zero-gain MIT feedback running."""
        if self.role != 'leader':
            raise ValueError('Zero-gain feedback is specific to the leader')
        self._motion_allowed()
        now = time.monotonic()
        starting = not self.enabled_by_us
        if not starting and now - self._last_leader_keepalive < 0.1:
            return
        commands = {
            name: (0., 0., math.degrees(joint.offset_rad + joint.direction * states[name].position), 0., 0.)
            for name, joint in self.joints.items()
        }
        self.native.sync_write_mit(commands)
        if starting:
            self.enabled_by_us.update(self.joints)
            self.native.enable_torque()
        self._last_leader_keepalive = now

    def set_gains(self,values):
        self._motion_allowed()
        for n,(kp,kd) in values.items():
            if n not in self.joints or not all(math.isfinite(v) for v in (kp,kd)) or not 0<=kp<=500 or not 0<=kd<=5:
                raise ValueError('Invalid Kp/Kd')
        self.native.sync_write('Kp',{n:float(v[0]) for n,v in values.items()})
        self.native.sync_write('Kd',{n:float(v[1]) for n,v in values.items()})
        self.gains.update(values)

    def _goal(self,n,q):
        spec=self.joints[n]
        if not math.isfinite(q) or not spec.min_rad<=q<=spec.max_rad:
            raise ValueError(f'{n}: target outside joint limits')
        raw=spec.offset_rad+spec.direction*q
        pmax=self.protocol_limits(n)[0]
        if not -pmax<=raw<=pmax:raise ValueError(f'{n}: target outside model range')
        # Keep boundary targets one position step inside mechanical limits.
        # LeRobot alone performs quantization and packet encoding.
        lo,hi=sorted(spec.offset_rad+spec.direction*v for v in (spec.min_rad,spec.max_rad))
        lo,hi=max(lo,-pmax),min(hi,pmax)
        step=self.position_lsb(n)
        if hi-lo<=2*step:raise ValueError('Joint range too small for boundary margin')
        return math.degrees(min(max(raw,lo+step),hi-step))

    def write_positions(self,positions,*,velocities=None,torques=None):
        """Position MIT control, optionally with rad/s and N.m feedforward."""
        self._motion_allowed()
        if not set(positions).issubset(self.enabled_by_us):raise PermissionError('Enable only the selected joints before writing goals')
        goals={n:self._goal(n,float(q)) for n,q in positions.items()}
        velocities,torques=velocities or {},torques or {}
        if (velocities.keys()|torques.keys())-positions.keys():
            raise ValueError('Every velocity/torque must have a matching position')
        if velocities or torques:
            self.native.sync_write('Goal_Position',goals,
                velocities={n:math.degrees(self.joints[n].direction*float(v)) for n,v in velocities.items()},
                torques={n:self.joints[n].direction*float(v) for n,v in torques.items()})
        else:
            self.native.sync_write('Goal_Position',goals)
        applied=dict(positions)
        for n,goal in goals.items():
            spec=self.joints[n]
            q=spec.direction*(math.radians(goal)-spec.offset_rad)
            if not math.isclose(q,float(positions[n]),rel_tol=0.,abs_tol=1e-12):
                applied[n]=q
        return applied

    def write_mit(self,commands):
        """Send {joint: (kp, kd, position_rad, velocity_rad_s, torque_Nm)}."""
        self._motion_allowed()
        if not set(commands).issubset(self.enabled_by_us):
            raise PermissionError('Enable only the selected joints before writing MIT commands')
        native={}
        for name,(kp,kd,q,dq,tau) in commands.items():
            if not all(math.isfinite(v) for v in (kp,kd,q,dq,tau)) or not 0<=kp<=500 or not 0<=kd<=5:
                raise ValueError('Invalid MIT command')
            spec=self.joints[name]
            native[name]=(kp,kd,self._goal(name,q),math.degrees(spec.direction*dq),spec.direction*tau)
        self.native.sync_write_mit(native)

    def enable(self,names=None,*,torques=None):
        self._motion_allowed()
        names=self._names(names)
        if torques is not None and (set(torques)-set(names) or not all(math.isfinite(t) for t in torques.values())):
            raise ValueError('Startup torques must be finite and belong to selected motors')
        if self.enabled_by_us:raise RuntimeError('Disable the previous selected motors first')
        positions=self.read_positions(names)
        for n,q in positions.items():
            spec=self.joints[n];tolerance=self.position_lsb(n)
            if not spec.min_rad-tolerance<=q<=spec.max_rad+tolerance:
                raise ValueError(f'{n}: measured pose outside joint limits')
        # Neutral position preload uses only the public API, with no raw MIT packet.
        self.native.sync_write('Kp',{n:0. for n in names})
        self.native.sync_write('Kd',{n:0. for n in names})
        self.native.sync_write('Goal_Position',{n:self._goal(n,min(max(q,self.joints[n].min_rad),self.joints[n].max_rad)) for n,q in positions.items()})
        self.read_positions(names)
        self.enabled_by_us.update(names)  # cleanup even if enable raises partway
        try:
            if torques is None:
                self.native.enable_torque(names)
            else:
                for n in names:
                    self.native.enable_torque(n)
                    q=min(max(positions[n],self.joints[n].min_rad),self.joints[n].max_rad)
                    self.native.write_mit(n,*self.gains[n],self._goal(n,q),0.,self.joints[n].direction*torques.get(n,0.))
            self.native.sync_write('Kp',{n:self.gains[n][0] for n in names})
            self.native.sync_write('Kd',{n:self.gains[n][1] for n in names})
            if torques is None:
                self.write_positions({n:min(max(q,self.joints[n].min_rad),self.joints[n].max_rad) for n,q in positions.items()})
        except BaseException:
            self.disable(names)
            raise

    def disable(self,names=None):
        names=self._names(names)
        if not self.is_connected:return
        if not set(names).intersection(self.enabled_by_us):self._motion_allowed()
        self.native.disable_torque(names)
        self.enabled_by_us.difference_update(names)
        # Public API exposes position/velocity/torque, not enabled-state bits.
        # Receiving this position is communication evidence, not disable-state proof.
        self.read_positions(names)

    def set_zero(self,name):
        self._motion_allowed()
        if self.needs_disable:raise RuntimeError('Disable all selected motors before calibration')
        self.native.set_zero_position(name)
        time.sleep(.1)  # Let the zero command settle before the first readback.
        raw=math.radians(float(self.native.read('Present_Position',name,timeout=self.config.state_timeout_s)))
        if not math.isfinite(raw) or abs(raw)>.02:raise RuntimeError('Zero readback failed')
        self.joints[name].offset_rad=0.

    def disconnect(self):
        if not self.is_connected:return
        error=None
        try:
            if self.enabled_by_us:self.disable(list(self.enabled_by_us))
        except Exception as exc:error=exc
        finally:self.native.disconnect(disable_torque=False)
        if error:raise RuntimeError(f'Disable/cleanup failed: {error}') from error
