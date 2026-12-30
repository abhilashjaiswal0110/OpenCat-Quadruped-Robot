"""Preview the example's API calls without connecting to a robot."""

import runpy
import sys
import types
from pathlib import Path
from unittest.mock import patch


def show_call(name):
    def call(*args):
        print(f"SIMULATED {name}{args}")

    return call


def main():
    fake_robot = types.ModuleType("PetoiRobot")
    for name in ("autoConnect", "sendSkillStr", "rotateJoints", "play", "closePort"):
        setattr(fake_robot, name, show_call(name))
    fake_robot.absValList = lambda *values: list(values)

    print("Preview only: no robot connection or physical simulation.")
    example = Path(__file__).with_name("petoiRobotExample.py")
    with patch.dict(sys.modules, {"PetoiRobot": fake_robot}):
        runpy.run_path(str(example), run_name="__main__")


if __name__ == "__main__":
    main()
