import json
import signal
import sys
import unittest
from types import SimpleNamespace as Msg
from unittest.mock import MagicMock, patch

import numpy as np
from PIL import Image

from code_tools import robot


def header(frame, stamp=5):
    return Msg(frame_id=frame, stamp=stamp)


def pose(x=0.0):
    return Msg(position=Msg(x=x, y=0, z=0), orientation=Msg(x=0, y=0, z=0, w=1))


def rgb(frame="cam"):
    return Msg(header=header(frame), height=2, width=1, encoding="rgb8", step=4,
               data=bytes([1, 2, 3, 0, 4, 5, 6, 0]))


class RobotTests(unittest.TestCase):
    def setUp(self):
        self.atlas = MagicMock()
        self.atlas.find_unique_capability.return_value = Msg(provider_id="device")
        self.channel = self.atlas.connect_channel.return_value
        self.call = self.channel.__enter__.return_value.call
        api = Msg(ATLAS=self.atlas, Transport=Msg(GRPC="grpc"))
        self.enterContext(patch.dict(sys.modules, robonix_api=api))

    def test_image_uses_unique_grpc_provider_and_skips_other_frames(self):
        self.call.return_value = iter([rgb("other"), rgb()])
        image = robot.get_image(camera="cam")
        self.assertIsInstance(image, Image.Image)
        self.assertEqual(image.getpixel((0, 1)), (4, 5, 6))
        args = dict(contract_id="robonix/primitive/camera/rgb", transport="grpc")
        self.atlas.find_unique_capability.assert_called_once_with(**args)
        self.atlas.connect_channel.assert_called_once_with(
            consumer_id="code_tools", provider_id="device", **args)
        self.channel.__exit__.assert_called_once_with(None, None, None)

    def test_rgbd_retries_mismatched_ticks_and_reads_calibration(self):
        depth = Msg(header=header("cam"), height=2, width=1, encoding="32FC1", step=4,
                    data=np.array([0.5, 1.5], dtype=">f4").tobytes(), is_bigendian=True)
        info = Msg(header=header("cam"), height=2, width=1, k=np.eye(3).ravel())
        p = pose(0.2)
        tf = Msg(header=header("base_link"), child_frame_id="cam",
                 transform=Msg(translation=p.position, rotation=p.orientation))
        old = rgb()
        old.header.stamp = 4
        self.call.side_effect = [
            Msg(image=old), Msg(image=depth), [info], [tf],
            Msg(image=rgb()), Msg(image=depth), [info], [tf],
        ]
        pixels, metres, k, transform = robot.get_rgbd()
        np.testing.assert_array_equal(pixels[:, 0], [[1, 2, 3], [4, 5, 6]])
        np.testing.assert_allclose(metres[:, 0], [0.5, 1.5])
        np.testing.assert_allclose(k, np.eye(3))
        np.testing.assert_allclose(transform[:, 3], [0.2, 0, 0, 1])
        self.assertEqual(self.channel.__exit__.call_count, 8)

    def test_sigint_unwinds_managed_channel(self):
        def interrupt(request, *, timeout):
            signal.raise_signal(signal.SIGINT)

        self.call.side_effect = interrupt
        with self.assertRaises(KeyboardInterrupt):
            robot.open_gripper()
        self.assertIs(self.channel.__exit__.call_args.args[0], KeyboardInterrupt)
        self.call.assert_called_once()

    def test_measured_state_and_rejected_command(self):
        self.call.side_effect = [
            [pose(0.5)], [Msg(opening_width_valid=True, opening_width_m=0.02)],
            Msg(ok=False, message="rejected"), [Msg(opening_width_valid=False)],
        ]
        state = robot.get_robot_state()["robot_state"]
        np.testing.assert_allclose(state["position"], [0.5, 0, 0])
        np.testing.assert_allclose(state["orientation"], [0, 0, 0])
        self.assertIsNone(state["gripper_fraction_closed"])
        self.assertAlmostEqual(state["gripper_width_m"], 0.02)
        with self.assertRaisesRegex(RuntimeError, "rejected"):
            robot.close_gripper()
        with self.assertRaisesRegex(RuntimeError, "width"):
            robot.get_gripper_width()

    def test_top_grasp_approaches_then_closes(self):
        self.call.side_effect = [
            Msg(ok=True), [Msg(opening_width_valid=True, opening_width_m=0.09)],
            Msg(), Msg(), Msg(ok=True), [Msg(opening_width_valid=True, opening_width_m=0.04)],
        ]
        self.assertEqual(robot.execute_grasp(robot.propose_grasps([0.5, 0, 1])), 0.04)
        contracts = [c.kwargs["contract_id"].split("/")[-1]
                     for c in self.atlas.connect_channel.call_args_list]
        self.assertEqual(contracts, ["open", "state", "pos_command", "pos_command", "grip", "state"])
        before, target = [c.args[0][0] for c in self.call.call_args_list[2:4]]
        self.assertAlmostEqual(before["position"]["z"], 1.08)
        self.assertEqual(target["position"], {"x": 0.5, "y": 0, "z": 1})
        self.assertAlmostEqual(target["orientation"]["x"], 1.0)
        self.assertAlmostEqual(target["orientation"]["w"], 0.0)

    def test_invalid_grasp_prevents_all_commands(self):
        with self.assertRaises(ValueError):
            robot.execute_grasp([([0, 0, 1], [0, np.nan, 0])])
        self.atlas.connect_channel.assert_not_called()

    def test_base_change_uses_feedback(self):
        def odom(x):
            return Msg(header=header("odom"), child_frame_id="base_link", pose=Msg(pose=pose(x)))

        self.call.side_effect = [
            [odom(0.5)], Msg(status=Msg(data=json.dumps({"ok": True}))), [odom(0.41)],
        ]
        change = robot.move_base(forward_m=-0.1)
        np.testing.assert_allclose(change[:3, 3], [0.09, 0, 0])
        with self.assertRaises(ValueError):
            robot.move_base(forward_m=0.1, rotate_deg=45)

    def test_retreat_uses_measured_translation_for_all_targets(self):
        boxes = np.array([[[.4, -.03, .6], [.46, .03, .7]], [[.52, .05, .6], [.68, .21, .7]]])
        change = np.eye(4)
        change[0, 3] = .071
        with patch.object(robot, "move_base", return_value=change) as move:
            with self.assertRaises(ValueError):
                robot.position_base(boxes, .5, .7, .05)
            move.assert_not_called()
            placed = robot.position_base(boxes, .5, .7, .12)
            self.assertAlmostEqual(move.call_args.kwargs["forward_m"], -.07)
            np.testing.assert_allclose(placed, boxes + [.071, 0, 0])
            np.testing.assert_allclose(robot.position_base(placed, .5, .7, .12), placed)
            move.assert_called_once()
