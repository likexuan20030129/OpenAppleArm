"""DM-H3510 leaders; same calibrated joint names and SI units as the follower."""
from dataclasses import dataclass, field
import math

from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot_robot_openapplearm.config_robot import configure_calibration, default_buses, default_joints, validate_layout
from lerobot_robot_openapplearm.motor_bus import BusConfig, JointSpec


@TeleoperatorConfig.register_subclass("openapplearm_leader")
@dataclass(kw_only=True)
class OpenAppleArmTeleoperatorConfig(TeleoperatorConfig):
    id: str | None = "my_openarm_leader"
    calibration_format: str = "lerobot"
    buses: dict[str, BusConfig] = field(default_factory=default_buses)
    joints: dict[str, JointSpec] = field(default_factory=lambda: default_joints(leader=True))
    calibration_units: str = "rad"
    allow_missing_signals: bool = True
    retry_interval_s: float = 1.0

    def __post_init__(self):
        configure_calibration(self, "teleoperators/openarm_leader")
        self.joints = {n: s for n, s in self.joints.items() if n.split("_")[0] in self.buses}
        validate_layout(self.buses, self.joints)
        if type(self.allow_missing_signals) is not bool or not math.isfinite(self.retry_interval_s) or self.retry_interval_s <= 0:
            raise ValueError('Use bool allow_missing_signals and a positive retry_interval_s')
        if self.calibration_units != "rad":
            raise ValueError("OpenAppleArm uses rad for joint positions")
