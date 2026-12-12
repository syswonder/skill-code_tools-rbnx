---
description: Check reach, position the base and execute a top-down grasp. Import code_tools in run_python.
---

# Grasp and motion

In `run_python`, run the labelled-view example in [Perception](code_tools.perception.md). Keep its `robot` import and `bounds` array. Choose `src` and `dst` from that image. If you retake the view, label it again and choose new indices. Positions use base_link metres and TCP orientations use roll, pitch and yaw in radians.

- robot.move_to_pose(position, orientation) sends one TCP target. True means the call succeeded. Check the measured pose with [Sensing](code_tools.sensing.md) before continuing.

On mobile manipulators, check both target centres against the device manual **before approaching**. A near target can force the shoulder into its joint stop and tip the object during descent. Position the base before computing a grasp.

- robot.position_base(bounds, near_m, max_x_m, clear_m) takes N×2×3 measured [low, high] boxes in base_link metres, minimum horizontal radius, maximum forward x and confirmed free distance behind, all in metres. It skips retreats under 1 mm and rejects a planned retreat beyond clearance or forward reach. After moving it transforms both boxes using odometry. It tolerates up to 5 mm of translation error. Recheck both centres against the reach limits in the returned frame.
- robot.propose_grasps(position, orientation=(np.pi,0,0)) returns one (xyz, rpy) candidate in a list. Default TCP +Z points down. Check jaw span and approach clearance.
- robot.execute_grasp(grasps, clearance=0.08) requests opening, a pose offset by minus clearance along TCP +Z, the first candidate pose and closure. It returns the next measured width in metres. It does not verify arrival or lift. Use this sequence only if the device guarantees each movement completes before the next command. Otherwise issue separate commands and check measured state between them.

Read `near_m` and `max_x_m` from the device manual with `read_capability_doc`. Confirm `clear_m` on the current ground behind the base. If clearance is unknown, do not retreat.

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

Verify alignment, then in separate steps descend with robot.move_to_pose(release, rpy), open, and retract vertically to above. Inspect a fresh image and jaw width before reporting success.
