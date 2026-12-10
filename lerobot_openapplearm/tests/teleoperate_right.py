#!/usr/bin/env python3
"""Run continuous right-arm teleoperation with a gradual start."""

from contextlib import ExitStack
from math import copysign, radians
from time import monotonic

from lerobot.processor import make_default_processors
from lerobot.scripts.lerobot_teleoperate import (
    check_control_rate,
    init_logging,
    make_robot_from_config,
    make_teleoperator_from_config,
    teleop_loop,
)
from lerobot_robot_openapplearm import OpenAppleArmRobotConfig
from lerobot_robot_openapplearm.motor_bus import BusConfig
from lerobot_teleoperator_openapplearm import OpenAppleArmTeleoperatorConfig


FPS = 30
STARTUP_SPEED_RAD_S = radians(6.0)


class PositionTargetRamp:
    """Follow mapped targets with bounded increments during startup and live operation."""

    def __init__(self, robot_config):
        self.joints = {f"{name}.pos": spec for name, spec in robot_config.joints.items()}
        self.step_limit = robot_config.max_target_step_rad / 2
        self.previous = None
        self.updated_at = None
        self.aligned = False

    def apply(self, action, observation):
        if set(action) != set(self.joints):
            raise ValueError("Expected a complete right-arm action")
        for name, joint in self.joints.items():
            if not joint.min_rad <= action[name] <= joint.max_rad:
                raise ValueError(f"{name}: leader target outside follower limits")

        now = monotonic()
        if self.previous is None:
            self.previous = {
                name: min(max(observation[name], joint.min_rad), joint.max_rad)
                for name, joint in self.joints.items()
            }
            self.updated_at = now
            return self.previous.copy()

        max_step = self.step_limit
        if not self.aligned:
            elapsed = min(now - self.updated_at, 1 / FPS)
            max_step = min(max_step, STARTUP_SPEED_RAD_S * elapsed)
        target = {}
        for name, goal in action.items():
            previous = self.previous[name]
            delta = goal - previous
            target[name] = goal if abs(delta) <= max_step else previous + copysign(max_step, delta)

        self.previous = target
        self.updated_at = now
        if not self.aligned and target == action:
            self.aligned = True
            print("启动目标已接上，可以移动右主臂。按 Ctrl+C 结束。", flush=True)
        return target.copy()


def main():
    init_logging()
    robot_config = OpenAppleArmRobotConfig(
        buses={"right": BusConfig(channel="can3", fd=True, allow_motion=True)},
    )
    leader_config = OpenAppleArmTeleoperatorConfig(
        buses={"right": BusConfig(channel="can1", fd=False)},
        allow_missing_signals=False,
        clamp_position_targets=True,
    )
    leader = make_teleoperator_from_config(leader_config)
    robot = make_robot_from_config(robot_config)
    check_control_rate(robot, FPS, "--fps")
    if not leader.is_calibrated or not robot.is_calibrated:
        raise RuntimeError("右主臂和右从臂都需要已有的 LeRobot 标定记录")

    teleop_processor, robot_processor, observation_processor = make_default_processors()
    ramp = PositionTargetRamp(robot_config)

    def process_action(inputs):
        return ramp.apply(robot_processor(inputs), inputs[1])

    try:
        with ExitStack() as devices:
            leader.connect()
            devices.callback(leader.disconnect)
            robot.connect()
            devices.callback(robot.disconnect)
            print("右从臂正在缓慢跟到右主臂的目标，请先保持主臂姿态。", flush=True)
            teleop_loop(leader, robot, FPS, teleop_processor, process_action, observation_processor, duration=None)
    except KeyboardInterrupt:
        print("\n右臂遥操已结束。", flush=True)


if __name__ == "__main__":
    main()
