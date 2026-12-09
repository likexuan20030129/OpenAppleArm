"""LeRobot position actions with continuous gravity compensation."""
from __future__ import annotations

import copy
import json
import logging
import math
from pathlib import Path
from threading import RLock
import time


from lerobot.cameras import DepthCamera, make_cameras_from_configs
from lerobot.robots.robot import Robot

from .config_robot import JOINT_NAMES, OpenAppleArmRobotConfig, validate_layout
from .motor_bus import MotorBus
from .gravity_controller import GravityController

logger = logging.getLogger(__name__)


class CalibrationMixin:
    """Official OpenArm zero records or the existing measured SI calibration.

    Native files only confirm a saved zero record; configured directions,
    offsets and SI limits stay in effect. The optional SI schema records them.
    No zero or parameter write takes place during ordinary connect().
    """
    _calibration_rows: dict

    def _load_calibration(self, fpath=None):
        if self.config.calibration_format == "lerobot":
            self._load_lerobot_calibration()
            return
        path = Path(fpath or self.calibration_fpath)
        if path.with_suffix(".pending").exists():
            self._calibration_rows = {}
            return
        data = json.loads(path.read_text(encoding="utf-8"))
        if data.get("schema_version") != 1 or data.get("position_unit") != "rad":
            raise ValueError(f"Unsupported OpenAppleArm calibration schema: {path}")
        rows = data.get("joints", {})
        if set(rows) != set(self._joint_specs):
            raise ValueError("Calibration must cover every selected joint exactly")
        for name, spec in self._joint_specs.items():
            row = rows[name]
            if (row["id"], row["recv_id"], row["model"]) != (spec.id, spec.recv_id, spec.model):
                raise ValueError(f"Calibration motor identity mismatch: {name}")
            for field in ("direction", "offset_rad", "min_rad", "max_rad"):
                setattr(spec, field, row[field])
        validate_layout(self.config.buses, self._joint_specs)
        self._calibration_rows = rows
        self.calibration = rows

    @property
    def calibration_paths(self):
        if self.config.calibration_format == "lerobot":
            return {side: self.calibration_dir / f"{self.id}_{side}.json" for side in self.config.buses}
        return {"si": self.calibration_fpath}

    def _load_lerobot_calibration(self):
        rows = {}
        for side, path in self.calibration_paths.items():
            if not path.is_file():
                logger.info("Missing official %s calibration: %s", side, path)
                continue
            data = json.loads(path.read_text(encoding="utf-8"))
            selected = {n.removeprefix(side + "_"): n for n in self._joint_specs if n.startswith(side + "_")}
            if set(data) != set(selected):
                raise ValueError(f"Official OpenArm calibration must cover the eight motors: {path}")
            for motor, name in selected.items():
                row = data[motor]
                if row.get("id") != self._joint_specs[name].id:
                    raise ValueError(f"Official calibration motor ID mismatch: {name} in {path}")
                if row.get("drive_mode") != 0 or row.get("homing_offset") != 0:
                    raise ValueError(f"Unsupported nondefault native direction/offset: {name} in {path}")
                rows[name] = row
            logger.info("Loaded official zero record: %s; using configured SI directions, offsets and limits", path)
        self._calibration_rows = rows
        self.calibration = rows

    def _missing_calibration_message(self):
        if self.config.calibration_format == "lerobot":
            paths = ", ".join(str(path) for path in self.calibration_paths.values())
            return f"Missing official OpenArm calibration; run native lerobot-calibrate. Expected files: {paths}"
        return "Run lerobot-calibrate explicitly before physical control"

    def _save_calibration(self, fpath=None):
        if self.config.calibration_format == "lerobot":
            raise RuntimeError("Official OpenArm files are read-only here; use native lerobot-calibrate")
        path = Path(fpath or self.calibration_fpath)
        path.parent.mkdir(parents=True, exist_ok=True)
        rows = {name: {
            "id": spec.id, "recv_id": spec.recv_id, "model": spec.model,
            "direction": spec.direction, "offset_rad": spec.offset_rad,
            "min_rad": spec.min_rad, "max_rad": spec.max_rad,
        } for name, spec in self._joint_specs.items()}
        data = {"schema_version": 1, "position_unit": "rad", "torque_unit": "N.m", "joints": rows}
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        temporary.replace(path)
        path.with_suffix(".pending").unlink(missing_ok=True)
        self._calibration_rows = rows
        self.calibration = rows

    @property
    def is_calibrated(self):
        if self.config.calibration_format == "lerobot":
            return set(self._calibration_rows) == set(self._joint_specs)
        return all(c.backend == "mock" for c in self.config.buses.values()) or (
            set(self._calibration_rows) == set(self._joint_specs)
            and not self.calibration_fpath.with_suffix(".pending").exists()
        )

    def calibrate(self):
        if self.config.calibration_format == "lerobot":
            raise RuntimeError("Use lerobot-calibrate with openarm_follower/openarm_leader or their bi_ types; "
                               "set calibration_format=si for this plugin's measured SI calibration")
        if not self.is_connected:
            raise RuntimeError("Connect with calibrate=False before calibrating")
        for bus in self.buses.values():
            bus.disable()
        if all(c.backend == "mock" for c in self.config.buses.values()):
            self._save_calibration()
            return
        if not all(c.allow_motion for c in self.config.buses.values()):
            raise PermissionError("Hardware zero calibration requires explicit allow_motion=True")
        self.calibration_fpath.parent.mkdir(parents=True, exist_ok=True)
        self.calibration_fpath.with_suffix(".pending").write_text(
            "Hardware zero calibration is incomplete; rerun lerobot-calibrate.\n", encoding="utf-8"
        )
        self._calibration_rows = {}
        for name in self._joint_specs:
            spec = self._joint_specs[name]
            bus = self.buses[name.split("_")[0]]
            if input(f"{name}: support arm, place at URDF zero; type ZERO to set hardware zero: ").strip() != "ZERO":
                raise RuntimeError("Calibration cancelled before zero command")
            spec.direction, spec.offset_rad = 1, 0.0
            bus.set_zero(name)
            probe_sign = -1 if spec.max_rad <= 0 else 1
            probe_direction = "positive" if probe_sign > 0 else "negative"
            input(f"{name}: move a small distance in the agreed {probe_direction} URDF direction, then ENTER: ")
            positive = bus.read_positions([name])[name]
            if abs(positive) < 0.01:
                raise ValueError("Direction measurement is too small")
            direction = 1 if positive * probe_sign > 0 else -1
            input(f"{name}: move manually to the first allowed endpoint, then ENTER: ")
            first = direction * bus.read_positions([name])[name]
            input(f"{name}: move manually to the other allowed endpoint, then ENTER: ")
            second = direction * bus.read_positions([name])[name]
            low, high = sorted((first, second))
            if probe_sign < 0:
                high = min(0.0, high)  # Keep a negative-only joint inside its zero stop.
            if name.endswith("joint_4"):
                if low < -0.02:
                    raise ValueError("Joint 4 calibration crosses its zero mechanical stop")
                low = max(0.0, low)
            if high - low < 0.02:
                raise ValueError("Measured joint range is too small")
            spec.direction, spec.min_rad, spec.max_rad = direction, low, high
        validate_layout(self.config.buses, self._joint_specs)
        self._save_calibration()


class OpenAppleArmRobot(CalibrationMixin, Robot):
    """Position control and gravity compensation through LeRobot's motor API."""
    config_class = OpenAppleArmRobotConfig
    name = "openapplearm"
    supports_position_hold = True

    def __init__(self, config):
        self.config = config
        self._joint_specs = copy.deepcopy(config.joints)
        self._calibration_rows = {}
        super().__init__(config)
        if config.calibration_format == "lerobot" and not self.calibration_fpath.is_file():
            self._load_lerobot_calibration()
        self.buses = {side: MotorBus(cfg, {n:s for n,s in self._joint_specs.items() if n.startswith(side+'_')})
                      for side,cfg in config.buses.items()}
        self.cameras = make_cameras_from_configs(config.cameras)
        self._connected = self._can_drive = False
        self._target = {}
        self._fault = None
        self._control_lock = RLock()
        self._gravity = None

    @property
    def supports_gravity_compensation(self):return self.config.gravity_compensation

    @property
    def joint_names(self):return tuple(n for n in JOINT_NAMES if n in self._joint_specs)

    @property
    def action_features(self):return {f'{n}.pos':float for n in self.joint_names}

    @property
    def observation_features(self):
        result = dict(self.action_features)
        for name,cam in self.cameras.items():
            if getattr(cam,'use_rgb',True):result[name]=(cam.height,cam.width,3)
            if getattr(cam,'use_depth',False):result[f'{name}_depth']=(cam.height,cam.width,1)
        return result

    @property
    def is_connected(self):
        return self._connected and all(b.is_connected for b in self.buses.values()) and all(c.is_connected for c in self.cameras.values())

    def configure(self):
        """Only in-memory Kp/Kd settings, via LeRobot.sync_write()."""
        if self._can_drive:
            if self._gravity is not None:
                self._gravity.set_mode(False)
                return
            for bus in self.buses.values():
                bus.set_gains({n:(self.config.kp_overrides.get(n,self.config.kp),
                                 self.config.kd_overrides.get(n,self.config.kd)) for n in bus.joints})

    def connect(self,calibrate=True):
        if self._connected:raise RuntimeError('Robot already connected')
        self._fault=None
        try:
            self._target={}
            for bus in self.buses.values():self._target.update(bus.connect())
            self._connected=True
            if calibrate and not self.is_calibrated:
                raise RuntimeError(self._missing_calibration_message())
            for n,q in self._target.items():
                spec=self._joint_specs[n]
                tolerance=self.buses[n.split('_')[0]].position_lsb(n)
                # lerobot-calibrate connects with calibrate=False before the
                # encoder zero is established. Old zero-based limits cannot
                # gate that passive connection; motion connections still check.
                if calibrate and not spec.min_rad-tolerance<=q<=spec.max_rad+tolerance:
                    raise ValueError(f'{n}: measured pose outside calibrated limits')
                self._target[n]=min(max(q,spec.min_rad),spec.max_rad)
            for cam in self.cameras.values():cam.connect()
            self._can_drive=calibrate and all(b.config.backend=='mock' or b.config.allow_motion for b in self.buses.values())
            if self._can_drive and self.config.gravity_compensation:
                self._gravity=GravityController(self.buses,self._joint_specs,self.config,self._control_lock,self._stop)
            self.configure()
            if self._can_drive:
                torque=self._gravity.feedforward(self._target) if self._gravity else None
                for bus in self.buses.values():
                    bus.enable(torques={n:torque[n] for n in bus.joints} if torque is not None else None)
                if self._gravity is not None:
                    self._gravity.start(self._target)
        except BaseException:
            self.disconnect()
            raise

    def _read_positions(self):
        result={}
        for bus in self.buses.values():result.update(bus.read_positions())
        return result

    def get_observation(self):
        if not self.is_connected:raise RuntimeError('Robot is disconnected')
        if self._fault is not None:raise RuntimeError(f'Controller stopped: {self._fault}')
        try:
            positions=self._gravity.snapshot() if self._gravity is not None else self._read_positions()
            for n,q in positions.items():
                spec=self._joint_specs[n];tol=self.config.measured_limit_tolerance_rad
                if not spec.min_rad-tol<=q<=spec.max_rad+tol:
                    raise RuntimeError(f'{n}: measured position crossed joint limits')
            result={f'{n}.pos':q for n,q in positions.items()}
            for name,cam in self.cameras.items():
                if getattr(cam,'use_rgb',True):result[name]=cam.read_latest(self.config.camera_max_age_ms)
                if isinstance(cam,DepthCamera) and cam.use_depth:
                    result[f'{name}_depth']=cam.read_latest_depth(self.config.camera_max_age_ms)
            return result
        except BaseException as exc:
            self._stop(exc)
            raise

    def _stop(self,error):
        self._fault=error
        if self._gravity is not None:self._gravity.stop_event.set()
        failures=[]
        with self._control_lock:
            for bus in self.buses.values():
                if bus.needs_disable:
                    try:bus.disable()
                    except Exception as exc:failures.append(str(exc))
        if failures:raise RuntimeError(f'{error}; disable commands failed: {failures}') from error

    def send_action(self,action,*,velocities=None,torques=None):
        """Position actions, optionally with joint rad/s and N.m feedforward."""
        with self._control_lock:
            return self._send_action(action,velocities=velocities,torques=torques)

    def _send_action(self,action,*,velocities=None,torques=None):
        if not self.is_connected:raise RuntimeError('Robot is disconnected')
        if not self._can_drive:raise PermissionError('Physical control requires calibration and allow_motion')
        if self._fault is not None:raise RuntimeError(f'Controller stopped: {self._fault}')
        if not action and self._gravity is not None:
            try:
                self._target=self._gravity.clear_action()
            except BaseException as exc:
                self._stop(exc)
                raise
            return {f'{n}.pos':self._target[n] for n in self.joint_names}
        if set(action)!=set(self.action_features):raise ValueError('Provide exactly every selected .pos action')
        velocities,torques=velocities or {},torques or {}
        if (velocities.keys()|torques.keys())-set(self.joint_names):
            raise ValueError('Unknown joint in velocity/torque commands')
        if not all(math.isfinite(v) for v in (*velocities.values(),*torques.values())):
            raise ValueError('Velocity/torque must be finite')
        target={n:float(action[f'{n}.pos']) for n in self.joint_names}
        baseline=self._gravity.positions if self._gravity is not None and not self._gravity.action_active else self._target
        for n,q in target.items():
            spec=self._joint_specs[n]
            if not math.isfinite(q) or not spec.min_rad<=q<=spec.max_rad:
                raise ValueError(f'{n}: target outside joint limits')
            if abs(q-baseline[n])>self.config.max_target_step_rad:
                raise ValueError(f'{n}: target jump exceeds max_target_step_rad')
        try:
            if self._gravity is not None:
                applied=self._gravity.submit(target,velocities,torques)
            else:
                applied={}
                for bus in self.buses.values():
                    kwargs={}
                    if velocities or torques:
                        kwargs=dict(velocities={n:v for n,v in velocities.items() if n in bus.joints},
                                    torques={n:v for n,v in torques.items() if n in bus.joints})
                    applied.update(bus.write_positions({n:target[n] for n in bus.joints},**kwargs))
        except BaseException as exc:
            self._stop(exc)
            raise
        self._target=applied
        return {f'{n}.pos':applied[n] for n in self.joint_names}

    def hold(self):
        if self._gravity is not None:
            if self._fault is not None:raise RuntimeError(f'Controller stopped: {self._fault}')
            with self._control_lock:
                return {f'{n}.pos':self._gravity.applied[n] for n in self.joint_names}
        return self.send_action({f'{n}.pos':q for n,q in self._target.items()})

    def disconnect(self):
        self._can_drive=False
        if self._gravity is not None:
            self._gravity.stop()
            self._gravity=None
        errors=[]
        for bus in self.buses.values():
            try:bus.disconnect()
            except Exception as exc:errors.append(str(exc))
        for cam in self.cameras.values():
            try:
                if cam.is_connected:cam.disconnect()
            except Exception as exc:errors.append(str(exc))
        self._connected=self._can_drive=False
        if errors:raise RuntimeError(f'Device cleanup failed: {errors}')
