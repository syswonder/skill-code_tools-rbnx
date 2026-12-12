# SPDX-License-Identifier: MulanPSL-2.0
"""Work on one synchronized RGB-D observation at a time."""
import numpy as np
from PIL import Image, ImageDraw

from .model import segment


def cloud(view, mask=None):
    """Back-project valid axial depths to base_link, in metres."""
    _, depth, k, transform = view
    valid = np.isfinite(depth) & (depth > 0)
    if mask is not None:
        if mask.shape != depth.shape:
            raise ValueError("Mask must match depth resolution")
        valid &= mask
    v, u = np.nonzero(valid)
    rays = np.column_stack((u, v, np.ones_like(u))) @ np.linalg.inv(k).T
    return (rays * depth[v, u, None]) @ transform[:3, :3].T + transform[:3, 3]


def lift(view, point):
    """Return the surface at one pixel. Hollow objects may show the support."""
    u, v = point
    mask = np.zeros_like(view[1], dtype=bool)
    if not (0 <= v < mask.shape[0] and 0 <= u < mask.shape[1]):
        raise ValueError("Pixel outside image")
    mask[v, u] = True
    points = cloud(view, mask)
    if not len(points):
        raise ValueError("No valid depth at pixel")
    return points[0]


def locate_objects(view, labels):
    """Map names and VLM-selected pixel prompts to masks and visible points."""
    objects = {}
    for name, point in labels.items():
        mask = segment(view[0], point)
        points = cloud(view, mask)
        if not len(points):
            raise ValueError(f"No visible points for {name}")
        objects[name] = {"mask": mask, "points": points, "center": np.median(points, axis=0)}
    return objects


def round_objects(view):
    """Fit circular rims above the largest horizontal support in a tabletop view."""
    from scipy.spatial import cKDTree
    from scipy.sparse.csgraph import connected_components

    points = cloud(view)
    points = points[(points[:, 2] > .1) & (points[:, 0] > 0)
                    & (np.linalg.norm(points[:, :2], axis=1) < 1)]
    if not len(points):
        return []
    heights, counts = np.unique(points[:, 2].round(3), return_counts=True)
    table = heights[counts.argmax()]
    points = points[(points[:, 2] > table + .003) & (points[:, 2] < table + .3)]
    # Limit density before constructing the neighbourhood graph.
    _, keep = np.unique(np.round(points / .002), axis=0, return_index=True)
    points = points[keep]
    tree = cKDTree(points)
    graph = tree.sparse_distance_matrix(tree, .008, output_type="coo_matrix")
    _, groups = connected_components(graph)
    bounds = []
    for group in np.flatnonzero(np.bincount(groups) >= 30):
        part = points[groups == group]
        top = part[:, 2].max()
        rim = part[part[:, 2] >= top - .001, :2]
        if len(rim) < 8 or part[:, 2].min() > table + .015:
            continue
        # A bounding box of a partially occluded wall biases the grasp centre.
        x, y, _ = np.linalg.lstsq(np.c_[2 * rim, np.ones(len(rim))],
                                  (rim ** 2).sum(axis=1), rcond=None)[0]
        distances = np.linalg.norm(rim - [x, y], axis=1)
        inner, radius = np.percentile(distances, [5, 95])
        if inner >= .75 * radius and np.linalg.norm(np.ptp(rim, axis=0)) >= 1.5 * radius:
            bounds.append(np.array([[x-radius, y-radius, table], [x+radius, y+radius, top]]))
    return bounds


class ImageEditor:
    """Queue base-frame annotations for one calibrated camera observation."""

    def __init__(self):
        self._marks = []

    def draw_point(self, position, label=""):
        self._marks.append((position, label, None))

    def draw_pose(self, position, orientation):
        from .geometry import euler_to_rotation_matrix
        self._marks.append((position, "", euler_to_rotation_matrix(orientation)))

    def feedback(self, view):
        rgb, _, k, transform = view
        image = Image.fromarray(rgb).copy()
        draw = ImageDraw.Draw(image)

        def pixel(point):
            camera = transform[:3, :3].T @ (point - transform[:3, 3])
            if camera[2] <= 0:
                raise ValueError("Point behind camera")
            return tuple((k @ camera)[:2] / camera[2])

        marks, self._marks = self._marks, []
        for point, label, axes in marks:
            xy = pixel(point)
            draw.circle(xy, 4, fill="yellow")
            draw.text(xy, label, fill="white", stroke_width=1, stroke_fill="black")
            if axes is not None:
                for axis, color in zip(axes.T, ("red", "lime", "blue")):
                    draw.line([xy, pixel(point + .05 * axis)], fill=color, width=2)
        return image
