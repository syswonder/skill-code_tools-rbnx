# SPDX-License-Identifier: MulanPSL-2.0

import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from code_tools import robot


class ManualTests(unittest.TestCase):
    def test_first_example_of_each_section_runs_on_its_own(self):
        manual = (Path(__file__).resolve().parents[1] / "CAPABILITY.md").read_text()
        sections = manual.split("\n## ")[1:]
        self.assertEqual(len(sections), 4)
        view = np.zeros((24, 32, 3), np.uint8), np.zeros((24, 32)), np.eye(3), np.eye(4)
        with (patch.object(robot, "_call", side_effect=AssertionError("unexpected robot call")),
              patch.object(robot, "get_rgbd", return_value=view),
              patch.object(robot, "get_robot_state", return_value={})):
            for section in sections:
                title = section.splitlines()[0]
                with self.subTest(section=title):
                    example = section.split("```python\n", 1)[1].split("```", 1)[0]
                    exec(compile(example, title, "exec"), {"display": lambda image: None})
