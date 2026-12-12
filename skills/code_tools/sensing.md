---
description: Capture RGB-D, read TCP and jaw state, and command the arm, gripper or base. Import code_tools in run_python.
---

# Sensing and actuation

Run this in a `run_python` step. Read the device manual with `read_capability_doc` for camera IDs, reach and clearances before moving. Use one matching gRPC primitive per contract. Calls run synchronously. After cancellation check device state before another action.

```python
from code_tools import robot
from PIL import Image

view = robot.get_rgbd()
print(view[0].shape, robot.get_robot_state())
display(Image.fromarray(view[0]))
```

Use a provider that reports and accepts TCP poses in base_link metres. Rotations are roll, pitch and yaw in radians.

- robot.get_image(camera=None) returns a PIL RGB image. None uses the default snapshot. A string selects an optical frame for either camera function.
- robot.get_rgbd(camera=None) returns one view tuple (the same camera selection as get_image) of RGB uint8 H×W×3, axial depth H×W in metres, 3×3 pixel intrinsics and 4×4 optical-to-base transform, at matching timestamps. All four stamps must match exactly within four attempts. Static calibration stamped at startup may fail this check. Optical axes point right, down and forward.
- robot.get_robot_state() returns a dict under "robot_state" with position, orientation, gripper_width_m and gripper_fraction_closed (always None for this adapter).
- robot.get_gripper_width(), robot.open_gripper() and robot.close_gripper() return the next measured jaw width in metres. Check for arrival after a command. Width alone does not prove a grasp.
- robot.move_to_pose(position, orientation) returns True when the target was sent successfully. Check the measured pose for arrival.
- robot.move_base(forward_m=0, rotate_deg=0) takes one nonzero signed forward distance in metres or counterclockwise angle in degrees. Returns a 4×4 odometry transform from old to new base coordinates. Check free space first. Update all targets or acquire a fresh view after moving.

Reuse `view` only while the camera and base remain fixed. Use `write_file` then `run_python` with `{"path":"measure.py"}` for longer scripts in the same session. An isolated `run_command` process must import its own dependencies.

See also [`code_tools/perception`](perception.md) for locating objects in a view.
