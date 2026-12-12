---
description: Check reach, position the base and execute a top-down grasp. Import code_tools in run_python.
---

# Grasp and motion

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
