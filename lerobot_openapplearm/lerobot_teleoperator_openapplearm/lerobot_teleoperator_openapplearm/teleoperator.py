"""One-to-one DM-H3510 leader, without gravity or force feedback."""
import copy

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot_robot_openapplearm.config_robot import JOINT_NAMES
from lerobot_robot_openapplearm.motor_bus import MotorBus
from lerobot_robot_openapplearm.robot import CalibrationMixin

from .config_teleoperator import OpenAppleArmTeleoperatorConfig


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
        return self._connected and all(b.is_connected for b in self.buses.values())

    def configure(self):
        """Read-only connection; the public API does not expose enabled-state bits."""

    def connect(self, calibrate=True):
        if self._connected:
            raise RuntimeError("Leader already connected")
        try:
            for bus in self.buses.values():
                bus.connect()
            self._connected = True
            if calibrate and not self.is_calibrated:
                raise RuntimeError(self._missing_calibration_message())
            self.configure()
        except BaseException:
            self.disconnect()
            raise

    def get_action(self):
        if not self.is_connected:
            raise RuntimeError("Leader is disconnected")
        states = {}
        for bus in self.buses.values():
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
        if errors:
            raise RuntimeError(f"Leader cleanup failed: {errors}")
