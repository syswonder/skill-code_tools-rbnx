---
description: Read cameras and robot state, locate objects in 3D, move the arm, gripper or base, grasp from above and compute poses. Import code_tools in run_python.
---

# code_tools

Python tools for `run_python` steps. Each section starts with an example that runs on its own.

## Sensing and actuation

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

## Perception

Use this `run_python` step to locate upright vessels without loading a model. Each box centre estimates the object's xyz in base_link metres. Compare the numbered image with the sizes before assigning names.

```python
import code_tools as ct
from code_tools import robot, image_editor
from PIL import Image

view = robot.get_rgbd()
bounds = ct.round_objects(view)
for i, box in enumerate(bounds):
    image_editor.draw_point(box.mean(0), str(i))
    size = box[1] - box[0]
    print(i, "xyz", box.mean(0), "size", size, "height/diameter", size[2]/size[0])
display(image_editor.feedback(view))
```

Use the same view for points and projections. Image pixels (u,v) count right and down from the top left. Positions are xyz in base_link metres. Orientations are xyz roll, pitch and yaw in radians.

Call `ct.start_model()` to verify and load SlimSAM once per interpreter. It downloads missing or invalid weights, reports progress during transfers and prints `SlimSAM ready` on success. It returns None and raises on failure. `ct.segment` loads the model on first use.

For a slow load, set a longer `wait_seconds` or use `get_plan_status` after a progress event. Python steps in this session queue behind the load. Use `run_command` for independent work.

- ct.segment(image, point) takes PIL RGB or RGB8 and one (u,v) pixel from the displayed image, origin top left. Returns an H×W NumPy mask with dtype bool. Point on the visible object wall.
- ct.cloud(view, mask=None) returns N×3 valid depth points in base_link metres, optionally under an H×W boolean mask. ct.lift(view, point) returns one xyz at an integer pixel or raises on invalid depth.
- ct.locate_objects(view, labels) or robot.locate_objects(view, labels) takes a dict mapping names to pixel pairs. Each result has mask, points and center (median visible xyz). Inspect masks. The visible median can be biased.
- ct.round_objects(view) fits upright circular rims from depth within one metre in front of the base. Returns a list of 2×3 arrays [low, high] in base_link metres. Assumes a dominant level table, separated vessels and a visible rim. Use these bounds to refine centres of hollow containers. A pixel inside a rim can give the depth of the bottom.
- ct.ImageEditor() creates an empty annotation queue. The imported image_editor is a shared instance. image_editor.draw_point(position, label="") and image_editor.draw_pose(position, orientation) queue a label or RGB axes at a base-frame pose and return None. Call image_editor.feedback(view) for each view to clear the queue and return an annotated PIL image.

Use the image to identify each object. Compare height/diameter before choosing among similar vessels. A squat mug is usually about as tall as wide, a drinking glass taller and narrower, and a bowl much wider than tall. Check handles if visible. Colour alone is unreliable. Compare the measured diameter with the gripper span. If the arm blocks a centre pixel, use the fitted rim bounds directly. Repeated point prompts at that pixel will segment the arm. A valid rim fit already provides a 3D measurement. For a point selected in that image, try print(ct.lift(view, (u,v))) and display(Image.fromarray(ct.segment(view[0], (u,v)))).

With a confirmed wall pixel (u,v), use the existing view in the next step.

```python
item = ct.locate_objects(view, {"target": (u,v)})["target"]
print(item["center"])
display(Image.fromarray(item["mask"]))
```

## Grasp and motion

Run this example in `run_python` to inspect a top-down grasp for a sample cylinder. It computes a candidate locally and sends no commands. Positions use base_link metres and TCP orientations use roll, pitch and yaw in radians.

```python
import numpy as np
from code_tools import robot

lo = np.array([.45, -.03, .70])
hi = np.array([.51,  .03, .82])
print(robot.propose_grasps((lo + hi) / 2))
```

For a real pick and placement, use an aligned RGB-D camera with a view of two separated upright vessels on a level table. This step fits their visible rims and labels the measured boxes.

```python
from code_tools import image_editor, robot, round_objects

view = robot.get_rgbd()
bounds = round_objects(view)
for i, box in enumerate(bounds):
    image_editor.draw_point(box.mean(0), str(i))
    print(i, "centre", box.mean(0), "size", box[1] - box[0])
display(image_editor.feedback(view))
```

Set `src` and `dst` to the distinct indices of the object and receiver after checking the image. Stop if either is missing or ambiguous. Recompute the indices whenever you retake the view.

- robot.move_to_pose(position, orientation) sends one TCP target. True means the call succeeded. Check `robot.get_robot_state()["robot_state"]` for measured `position`, `orientation` and `gripper_width_m` before continuing.

On mobile manipulators, check both target centres against the device manual **before approaching**. A near target can force the shoulder into its joint stop and tip the object during descent. Position the base before computing a grasp.

- robot.position_base(bounds, near_m, max_x_m, clear_m) takes N×2×3 measured [low, high] boxes in base_link metres, minimum horizontal radius, maximum forward x and confirmed free distance behind, all in metres. It skips retreats under 1 mm and rejects a planned retreat beyond clearance or forward reach. After moving it transforms both boxes using odometry. It tolerates up to 5 mm of translation error. Recheck both centres against the reach limits in the returned frame.
- robot.propose_grasps(position, orientation=(np.pi,0,0)) returns one (xyz, rpy) candidate in a list. Default TCP +Z points down. Check jaw span and approach clearance.
- robot.execute_grasp(grasps, clearance=0.08) requests opening, a pose offset by minus clearance along TCP +Z, the first candidate pose and closure. It returns the next measured width in metres. It does not verify arrival or lift. Use this sequence only if the device guarantees each movement completes before the next command. Otherwise issue separate commands and check measured state between them.

Set `near_m` and `max_x_m` from the device manual with `read_capability_doc`. Set `clear_m` to the confirmed free distance behind the base. If clearance is unknown, do not retreat.

```python
source, receiver = robot.position_base([bounds[src], bounds[dst]], near_m, max_x_m, clear_m)
print(source, receiver)
lo, hi = source
```

Example for a small upright cylinder with bounds lo, hi and suitable parallel fingers. Select grasp depth for the actual pads, keep them off the table and check reach for both targets before picking.

```python
pick = (lo + hi) / 2
pick[2] = max(pick[2], hi[2] - .036, lo[2] + .050)
grasps = robot.propose_grasps(pick)
print(grasps)
```

After confirming the grasp and the device guarantees above, use `print(robot.execute_grasp(grasps, .09))`. Check width, raise vertically with robot.move_to_pose(pick + [0,0,.10], grasps[0][1]) and verify the object moved. For placement, keep the payload above the rim during horizontal motion. A diagonal move directly to the release point can hit the rim. For a shallow receiver on the same table with a thin floor, use measured receiver bounds and allow a small gap above the floor. Example for a 12 mm total floor thickness and gap, with 100 mm of clear space above the release point.

```python
release = receiver.mean(0)
release[2] = receiver[0,2] + (pick[2] - lo[2]) + .012
above = release + [0,0,.10]
rpy = grasps[0][1]
print(robot.move_to_pose(above, rpy))
```

Verify alignment, then in separate steps descend with robot.move_to_pose(release, rpy), open with robot.open_gripper(), and retract vertically to above. Inspect a fresh image and jaw width before reporting success.

## Geometry

In `run_python`, use `from code_tools import robot`. These functions run without a robot. Supply two xyz positions in metres in the same Cartesian frame, or nonzero direction vectors in a common frame. Rotations use xyz roll, pitch and yaw in radians, applied to column vectors. Matrices are 3×3 and dimensionless.

- robot.measure_vector(position1, position2) returns the second xyz minus the first in metres. robot.measure_distance(position1, position2) returns the norm in metres.
- robot.euler_to_rotation_matrix(euler) and robot.rotation_matrix_to_euler(rotation_matrix) convert xyz RPY radians and 3×3 rotation matrices.
- robot.measure_relative_rotation(vector1, vector2) returns RPY aligning two nonzero directions. robot.rotate_by(current_orientation, rotation) returns RPY after left-multiplying the current rotation by the increment.

```python
import numpy as np
from code_tools import robot

print(robot.measure_distance([0,0,0], [.03,.04,0]))
print(robot.rotate_by([np.pi,0,0], [0,0,.1]))
```
