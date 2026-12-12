---
description: Locate objects in 3D from RGB-D using rim fitting or SlimSAM point segmentation. Import code_tools in run_python.
---

# Perception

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

`robot.get_rgbd()` returns a tuple of RGB uint8 H×W×3, aligned axial depth H×W in metres, 3×3 pixel intrinsics and a 4×4 optical-to-base_link transform. Use the same view for points and projections. Image pixels (u,v) count right and down from the top left. Positions are xyz in base_link metres. Orientations are xyz roll, pitch and yaw in radians.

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

See also [`code_tools/sensing`](sensing.md) for camera selection.
