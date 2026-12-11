"""The robot's settings, from ros/robot_description/config/robot.yaml."""
import pathlib

import yaml

ROBOT_YAML = (pathlib.Path(__file__).resolve().parent.parent
              / "ros/robot_description/config/robot.yaml")


def robot_settings():
    return yaml.safe_load(ROBOT_YAML.read_text())["/**"]["ros__parameters"]
