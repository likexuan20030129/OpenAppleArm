"""DM-H3510 leaders; same calibrated joint names and SI units as the follower."""
from dataclasses import dataclass, field

from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot_robot_openapplearm.config_robot import default_buses, default_joints, validate_layout
from lerobot_robot_openapplearm.motor_bus import BusConfig, JointSpec


@TeleoperatorConfig.register_subclass("openapplearm_leader")
@dataclass(kw_only=True)
class OpenAppleArmTeleoperatorConfig(TeleoperatorConfig):
    buses: dict[str, BusConfig] = field(default_factory=default_buses)
    joints: dict[str, JointSpec] = field(default_factory=lambda: default_joints(leader=True))
    calibration_units: str = "rad"

    def __post_init__(self):
        self.joints = {n: s for n, s in self.joints.items() if n.split("_")[0] in self.buses}
        validate_layout(self.buses, self.joints)
        if self.calibration_units != "rad":
            raise ValueError("OpenAppleArm uses rad for joint positions")
