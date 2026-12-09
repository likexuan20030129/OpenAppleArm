"""Constant software leader, registered only when this test module is imported."""
from dataclasses import dataclass, field
import math

from lerobot.teleoperators import Teleoperator, TeleoperatorConfig


@TeleoperatorConfig.register_subclass("openapplearm_test_constant")
@dataclass(kw_only=True)
class ConstantLeaderConfig(TeleoperatorConfig):
    targets: dict[str, float] = field(default_factory=dict)


class ConstantLeader(Teleoperator):
    config_class = ConstantLeaderConfig
    name = "openapplearm_test_constant"

    def __init__(self, config):
        # No hardware or calibration files are needed for a software action source.
        self.id = config.id
        self.targets = dict(config.targets)
        if not self.targets or any(not k.endswith(".pos") for k in self.targets):
            raise ValueError("Provide the follower's position action keys")
        if not all(math.isfinite(v) for v in self.targets.values()):
            raise ValueError("Fake leader targets must be finite radians")
        self._connected = False

    @property
    def action_features(self):
        return dict.fromkeys(self.targets, float)

    @property
    def feedback_features(self):
        return {}

    @property
    def is_connected(self):
        return self._connected

    @property
    def is_calibrated(self):
        return True

    def connect(self, calibrate=True):
        if self.is_connected:
            raise RuntimeError("Fake leader already connected")
        self._connected = True

    def configure(self):
        pass

    def calibrate(self):
        pass

    def get_action(self):
        if not self.is_connected:
            raise RuntimeError("Fake leader is disconnected")
        return dict(self.targets)

    def send_feedback(self, feedback):
        if not self.is_connected:
            raise RuntimeError("Fake leader is disconnected")
        if feedback:
            raise NotImplementedError("Fake leader has no force feedback")

    def disconnect(self):
        self._connected = False
