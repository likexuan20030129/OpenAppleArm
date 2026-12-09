"""One-to-one DM-H3510 leader, without gravity or force feedback."""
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
        """Read-only connection; the public API does not expose enabled-state bits."""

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
        except COMMUNICATION_ERRORS as exc:
            if not self.config.allow_missing_signals:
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
        # Units/sign/zero are already converted to calibrated robot coordinates.
        # There is no gain or range normalization: the angle mapping is 1:1.
        action = {}
        for n in self.joint_names:
            q, spec = states[n].position, self._joint_specs[n]
            tolerance = self.buses[n.split("_")[0]].position_lsb(n)
            if not spec.min_rad-tolerance <= q <= spec.max_rad+tolerance:
                raise ValueError(f"{n}: leader angle exceeds calibrated limits")
            # Normalize only a one-LSB boundary error. Preserve measured states.
            action[f"{n}.pos"] = min(max(q, spec.min_rad), spec.max_rad)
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
        if errors:
            raise RuntimeError(f"Leader cleanup failed: {errors}")
