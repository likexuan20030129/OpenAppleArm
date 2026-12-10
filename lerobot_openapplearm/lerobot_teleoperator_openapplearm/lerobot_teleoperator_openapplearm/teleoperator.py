"""DM-H3510 leader mapped to the follower's position coordinates."""
import copy
import logging
import time

from can import CanError

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot_robot_openapplearm.config_robot import JOINT_NAMES
from lerobot_robot_openapplearm.motor_bus import MotorBus
from lerobot_robot_openapplearm.robot import CalibrationMixin

from .config_teleoperator import OpenAppleArmTeleoperatorConfig

LOG = logging.getLogger(__name__)
COMMUNICATION_ERRORS = (ConnectionError, TimeoutError, OSError, CanError)


class OpenAppleArmTeleoperator(CalibrationMixin, Teleoperator):
    config_class = OpenAppleArmTeleoperatorConfig
    name = "openapplearm_leader"

    def __init__(self, config: OpenAppleArmTeleoperatorConfig):
        self.config = config
        self._joint_specs = copy.deepcopy(config.joints)
        self._calibration_rows = {}
        super().__init__(config)
        if config.calibration_format == "lerobot" and not self.calibration_fpath.is_file():
            self._load_lerobot_calibration()
        self.buses = {side: MotorBus(cfg, {n: s for n, s in self._joint_specs.items()
                                         if n.startswith(side + "_")}, role="leader")
                      for side, cfg in config.buses.items()}
        self._active_feedback_buses = tuple(
            bus for bus in self.buses.values() if bus.config.backend == "socketcan" and bus.config.allow_motion
        )
        self._connected = False
        self.last_states = {}
        self.signal_available = False
        self._retry_at = 0.
        self._missing_reported = False
        self._check_calibration = True

    @property
    def joint_names(self):
        return tuple(n for n in JOINT_NAMES if n in self._joint_specs)

    @property
    def action_features(self):
        return {f"{n}.pos": float for n in self.joint_names}

    @property
    def feedback_features(self):
        return {}

    @property
    def is_connected(self):
        # The session remains open while a missing leader is retried read-only.
        if self.config.allow_missing_signals:
            return self._connected
        return self._connected and all(b.is_connected for b in self.buses.values())

    def configure(self):
        """Leader feedback uses the configured passive or zero-gain mode."""

    def connect(self, calibrate=True):
        if self._connected:
            raise RuntimeError("Leader already connected")
        self._connected = True
        self._check_calibration = calibrate
        self._retry_at = 0.
        try:
            if calibrate:
                if not self.is_calibrated and not self.config.allow_missing_signals:
                    raise RuntimeError(self._missing_calibration_message())
                self.get_action()
            else:
                # Calibration connects before the encoder zero is established.
                for bus in self.buses.values():
                    bus.connect()
            self.configure()
        except BaseException:
            self.disconnect()
            raise

    def get_action(self):
        if not self._connected:
            raise RuntimeError("Leader is disconnected")
        if time.monotonic() < self._retry_at:
            return {}
        try:
            return self._read_action()
        except BaseException as exc:
            if self._active_feedback_buses:
                self.disconnect()
                raise
            if not isinstance(exc, COMMUNICATION_ERRORS) or not self.config.allow_missing_signals:
                raise
            self.signal_available = False
            self.last_states = {}
            self._retry_at = time.monotonic()+self.config.retry_interval_s
            for bus in self.buses.values():
                bus.disconnect()  # leader buses never enable torque
            if not self._missing_reported:
                LOG.warning('Leader unavailable; no position action, follower gravity continues: %s', exc)
                self._missing_reported = True
            return {}

    def _read_action(self):
        if self._check_calibration and not self.is_calibrated:
            if self.config.calibration_format == 'lerobot':
                self._load_lerobot_calibration()
            if not self.is_calibrated:
                raise ConnectionError(self._missing_calibration_message())
        states = {}
        for bus in self.buses.values():
            if not bus.is_connected:
                bus.connect()
            states.update(bus.read_states())
        self.last_states = states
        # The motor bus already applies the calibrated direction and zero.
        action = {}
        for n in self.joint_names:
            q, spec = states[n].position, self._joint_specs[n]
            if n.endswith("_gripper"):
                # Follower open is the positive endpoint on the left and the
                # negative endpoint on the right. The leader starts at zero.
                opened = spec.max_rad if n.startswith("left_") else spec.min_rad
                action[f"{n}.pos"] = min(max(opened + q, spec.min_rad), spec.max_rad)
                continue
            tolerance = self.buses[n.split("_")[0]].position_lsb(n)
            within_limits = spec.min_rad - tolerance <= q <= spec.max_rad + tolerance
            if not within_limits and not self.config.clamp_position_targets:
                raise ValueError(f"{n}: leader angle exceeds calibrated limits")
            action[f"{n}.pos"] = min(max(q, spec.min_rad), spec.max_rad)
        if self._check_calibration:
            for bus in self._active_feedback_buses:
                bus.keep_leader_feedback_alive(states)
        if self._missing_reported:
            LOG.info('Leader signal restored')
        self.signal_available = True
        self._missing_reported = False
        return action

    def send_feedback(self, feedback):
        if feedback:
            raise NotImplementedError("Leader force feedback is intentionally not implemented")

    def disconnect(self):
        errors = []
        for bus in self.buses.values():
            try:
                bus.disconnect()
            except Exception as exc:
                errors.append(exc)
        self._connected = False
        self.signal_available = False
        self.last_states = {}
        if errors:
            raise RuntimeError(f"Leader cleanup failed: {errors}")
