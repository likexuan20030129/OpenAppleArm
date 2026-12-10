"""LeRobot configuration. All public joint values use radians and N.m."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import math
import xml.etree.ElementTree as ET

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig
from lerobot.utils.constants import HF_LEROBOT_CALIBRATION

DEFAULT_URDF = Path(__file__).with_name('openapplearm_v2.urdf')
DEFAULT_JOINT_NAMES = {
    **{f'{side}_joint_{i}':f'openarm_{side}_joint{i}' for side in ('left','right') for i in range(1,8)},
    **{f'{side}_gripper':f'openarm_{side}_finger_joint1' for side in ('left','right')},
}
from .motor_bus import BusConfig, JointSpec


JOINT_NAMES = tuple(
    name
    for side in ("left", "right")
    for name in (*[f"{side}_joint_{i}" for i in range(1, 8)], f"{side}_gripper")
)


def default_joints(leader: bool = False) -> dict[str, JointSpec]:
    """Nominal V2 limits; hardware calibration must tighten them for this build."""
    xml = ET.parse(DEFAULT_URDF).getroot()
    limits = {j.get("name"): j.find("limit") for j in xml.findall("joint")}
    result = {}
    # These are protocol family names, not an assertion of the physical revision.
    models = ["dm8009", "dm8009", "dm4340", "dm4340", "dm4310", "dm4310", "dm4310", "dm4310"]
    for side in ("left", "right"):
        reversed_leader_joints = (2, 3, 4, 5) if side == "left" else (2, 4)
        names = [f"{side}_joint_{i}" for i in range(1, 8)] + [f"{side}_gripper"]
        for i, name in enumerate(names):
            limit = limits[DEFAULT_JOINT_NAMES[name]]
            result[name] = JointSpec(
                id=i + 1, recv_id=0x11 + i,
                model="dmh3510" if leader else models[i],
                direction=-1 if leader and i + 1 in reversed_leader_joints else 1,
                min_rad=float(limit.get("lower")), max_rad=float(limit.get("upper")),
            )
    return result


def default_buses() -> dict[str, BusConfig]:
    return {side: BusConfig(channel=f"can{i}") for i, side in enumerate(("left", "right"))}


def configure_calibration(config, native_directory):
    if config.calibration_format not in ("lerobot", "si"):
        raise ValueError("calibration_format must be lerobot or si")
    if config.calibration_format == "lerobot":
        if not config.id:
            raise ValueError("Official OpenArm calibration requires a device id")
        if config.calibration_dir is None:
            config.calibration_dir = HF_LEROBOT_CALIBRATION / native_directory


def validate_layout(buses: dict[str, BusConfig], joints: dict[str, JointSpec]) -> None:
    if not buses or not set(buses).issubset({"left", "right"}):
        raise ValueError("buses must select left, right, or both sides")
    if len({b.channel for b in buses.values()}) != len(buses):
        raise ValueError("Each arm must use a separate CAN interface")
    expected = {n for n in JOINT_NAMES if n.split("_")[0] in buses}
    if set(joints) != expected:
        raise ValueError(f"Expected exactly these joints: {sorted(expected)}")
    for name, spec in joints.items():
        spec.validate(name)


@RobotConfig.register_subclass("openapplearm")
@dataclass(kw_only=True)
class OpenAppleArmRobotConfig(RobotConfig):
    id: str | None = "my_openarm_follower"
    calibration_format: str = "lerobot"
    buses: dict[str, BusConfig] = field(default_factory=default_buses)
    joints: dict[str, JointSpec] = field(default_factory=default_joints)
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
    kp: float = 5.0
    kd: float = 0.2
    kp_overrides: dict[str, float] = field(default_factory=dict)
    kd_overrides: dict[str, float] = field(default_factory=dict)
    max_target_step_rad: float = 0.25
    measured_limit_tolerance_rad: float = math.radians(0.5)
    camera_max_age_ms: int = 250
    calibration_units: str = "rad"
    gravity_compensation: bool = True
    gravity_urdf: Path = DEFAULT_URDF
    gravity_rate_hz: float = 100.
    gravity_kd: float = 0.2

    def __post_init__(self):
        super().__post_init__()
        configure_calibration(self, "robots/openarm_follower")
        # Selecting one bus also selects its eight joints.
        self.joints = {n: s for n, s in self.joints.items() if n.split("_")[0] in self.buses}
        validate_layout(self.buses, self.joints)
        if type(self.gravity_compensation) is not bool:
            raise ValueError('gravity_compensation must be bool')
        if not math.isfinite(self.gravity_rate_hz) or self.gravity_rate_hz <= 0:
            raise ValueError('gravity rate must be positive')
        if not math.isfinite(self.gravity_kd) or not 0 <= self.gravity_kd <= 5:
            raise ValueError('gravity_kd must be in 0..5')
        if any(not math.isfinite(v) or v <= 0 for v in (
            self.max_target_step_rad, self.camera_max_age_ms,
            self.measured_limit_tolerance_rad
        )):
            raise ValueError("Target step, camera age and measured-limit tolerance must be positive")
        for value in (self.kp, self.kd, *self.kp_overrides.values(), *self.kd_overrides.values()):
            if not math.isfinite(value) or value < 0:
                raise ValueError("Gains must be finite and nonnegative")
        if any(v > 500 for v in (self.kp, *self.kp_overrides.values())):
            raise ValueError("MIT Kp must not exceed 500 N.m/rad")
        if any(v > 5 for v in (self.kd, *self.kd_overrides.values())):
            raise ValueError("MIT Kd must not exceed 5 N.m.s/rad")
        if self.calibration_units != "rad":
            raise ValueError("OpenAppleArm calibration and LeRobot features use rad, not degrees")
