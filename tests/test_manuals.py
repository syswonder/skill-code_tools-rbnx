# SPDX-License-Identifier: MulanPSL-2.0

import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from code_tools import robot


class ManualTests(unittest.TestCase):
    def test_first_example_runs_without_a_previous_skill(self):
        skills = Path(__file__).resolve().parents[1] / "skills"
        view = np.zeros((24, 32, 3), np.uint8), np.zeros((24, 32)), np.eye(3), np.eye(4)
        with (patch.object(robot, "_call", side_effect=AssertionError("unexpected robot call")),
              patch.object(robot, "get_rgbd", return_value=view),
              patch.object(robot, "get_robot_state", return_value={})):
            for leaf in ("sensing", "perception", "grasping", "geometry"):
                skill_id = f"code_tools/{leaf}"
                with self.subTest(skill=skill_id):
                    manual = (skills / f"{skill_id}.md").read_text()
                    example = manual.split("```python\n", 1)[1].split("```", 1)[0]
                    exec(compile(example, skill_id, "exec"), {"display": lambda image: None})
