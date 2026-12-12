"""Run by path in a code step, then inspect the returned image before moving."""
import code_tools as ct
from code_tools import image_editor, robot

view = robot.get_rgbd()
bounds = ct.round_objects(view)
for index, box in enumerate(bounds):
    print(index, box)
    image_editor.draw_point(box.mean(0), str(index))
image = image_editor.feedback(view)
if "display" in globals():
    display(image)
else:
    image.save("observation.png")
