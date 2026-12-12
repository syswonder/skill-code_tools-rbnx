# SPDX-License-Identifier: MulanPSL-2.0
"""Local geometry operations. Rotations are roll, pitch, yaw in radians."""
import numpy as np
from scipy.spatial.transform import Rotation


def measure_vector(position1, position2):
    return np.subtract(position2, position1, dtype=float)


def measure_distance(position1, position2):
    return float(np.linalg.norm(measure_vector(position1, position2)))


def euler_to_rotation_matrix(euler):
    return Rotation.from_euler("xyz", euler).as_matrix()


def rotation_matrix_to_euler(rotation_matrix):
    return Rotation.from_matrix(rotation_matrix).as_euler("xyz")


def measure_relative_rotation(vector1, vector2):
    rotation, _ = Rotation.align_vectors(np.asarray(vector2, float), np.asarray(vector1, float))
    return rotation.as_euler("xyz")


def rotate_by(current_orientation, rotation):
    return rotation_matrix_to_euler(
        euler_to_rotation_matrix(rotation) @ euler_to_rotation_matrix(current_orientation)
    )
