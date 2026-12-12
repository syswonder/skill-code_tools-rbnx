---
description: Compute distances, vectors, relative rotations and pose conversions locally. Import code_tools in run_python.
---

# Geometry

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
