"""Installable LeRobot robot plugin. Importing does not open hardware."""
from .config_robot import OpenAppleArmRobotConfig
from .robot import OpenAppleArmRobot

__all__ = ["OpenAppleArmRobotConfig", "OpenAppleArmRobot"]
