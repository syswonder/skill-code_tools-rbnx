"""Sensing and motion over Robonix primitives. TCP poses use base_link."""

import json

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation


def _call(path, request=None, *, camera=None):
    # Geometry and offline perception can run without an Atlas deployment.
    from robonix_api import ATLAS, Transport

    contract = "robonix/primitive/" + path
    cap = ATLAS.find_unique_capability(contract_id=contract, transport=Transport.GRPC)
    # Keep the call and stream iteration on the interpreter thread. SIGINT then
    # unwinds this context and closes the active RPC before the next code step.
    with ATLAS.connect_channel(
        consumer_id="code_tools", provider_id=cap.provider_id,
        contract_id=contract, transport=Transport.GRPC,
    ) as channel:
        if request is None:
            for sample in channel.call({}, timeout=40):
                if camera is None or getattr(sample, "child_frame_id", sample.header.frame_id) == camera:
                    return sample
            raise RuntimeError(f"No sample from {contract} for {camera!r}")
        reply = channel.call(request, timeout=40)
        if hasattr(reply, "ok") and not reply.ok:
            raise RuntimeError(f"{contract}: {reply.message}")
        return reply


def _vec(message, fields="xyz"):
    return np.array([getattr(message, field) for field in fields], dtype=float)


def _frame(translation, rotation):
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(_vec(rotation, "xyzw")).as_matrix()
    transform[:3, 3] = _vec(translation)
    return transform


def _snapshot(camera, depth=False):
    if camera is None:
        return _call("camera/depth_snapshot" if depth else "camera/snapshot", {}).image
    return _call("camera/depth" if depth else "camera/rgb", camera=camera)


def _pixels(image, encoding):
    if image.encoding != encoding:
        raise ValueError(f"Expected {encoding}, got {image.encoding}")
    rgb = encoding == "rgb8"
    shape = (image.height, image.width)
    stride = image.step
    if stride < image.width * (3 if rgb else 4) or len(image.data) != image.height * stride:
        raise ValueError("Invalid image stride or length")
    if rgb:
        return np.ndarray((*shape, 3), "u1", image.data, strides=(stride, 3, 1))
    return np.ndarray(shape, ">f4" if image.is_bigendian else "<f4", image.data, strides=(stride, 4))


def get_image(camera=None):
    """Return a PIL RGB snapshot, or select an RGB stream by optical frame ID."""
    return Image.fromarray(_pixels(_snapshot(camera), "rgb8"))


def get_rgbd(camera=None):
    """Return aligned RGB8, axial depth (m), pixel K and 4×4 optical→base_link."""
    for _ in range(4):
        rgb = _snapshot(camera)
        depth = _snapshot(camera, depth=True)
        frame = rgb.header.frame_id
        info = _call("camera/intrinsics", camera=frame)
        tf = _call("camera/extrinsics", camera=frame)
        if not all(x.header.stamp == rgb.header.stamp for x in (depth, info, tf)):
            continue
        if (depth.header.frame_id != frame or tf.header.frame_id != "base_link"
                or any((x.height, x.width) != (info.height, info.width) for x in (rgb, depth))):
            raise ValueError("Inconsistent RGB-D frames or calibration dimensions")
        return (
            _pixels(rgb, "rgb8"), _pixels(depth, "32FC1"), np.array(info.k).reshape(3, 3),
            _frame(tf.transform.translation, tf.transform.rotation),
        )
    raise RuntimeError("RGB-D frames and calibration have different timestamps")


def get_gripper_width():
    """Return measured jaw opening in metres. Width alone cannot confirm contact."""
    state = _call("gripper/state")
    if not state.opening_width_valid or not 0 <= state.opening_width_m < np.inf:
        raise RuntimeError("No valid gripper width")
    return state.opening_width_m


def get_robot_state():
    """Read TCP xyz (m), roll/pitch/yaw (rad) and jaw opening (m) sequentially."""
    pose = _call("arm/end_pose")
    orientation = Rotation.from_quat(_vec(pose.orientation, "xyzw")).as_euler("xyz")
    return {"robot_state": {
        "position": _vec(pose.position),
        "orientation": orientation,
        "gripper_fraction_closed": None,
        "gripper_width_m": get_gripper_width(),
    }}


def _vector(value):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError("Expected three finite coordinates")
    return vector


def move_to_pose(position, orientation):
    """Send base_link TCP xyz (m) and roll/pitch/yaw (rad). Return True on RPC success."""
    xyz = _vector(position)
    xyzw = Rotation.from_euler("xyz", _vector(orientation)).as_quat()
    _call("arm/pos_command", [{
        "position": dict(zip("xyz", xyz.tolist())),
        "orientation": dict(zip("xyzw", xyzw.tolist())),
    }])
    return True


def open_gripper():
    """Request opening at default speed and return the next measured width (m)."""
    _call("gripper/open", {})
    return get_gripper_width()


def close_gripper():
    """Request a grip at default effort and return the next measured width (m)."""
    _call("gripper/grip", {})
    return get_gripper_width()


def move_base(forward_m=0.0, rotate_deg=0.0):
    """Drive a signed distance or turn CCW. Return measured 4×4 old→new base coordinates."""
    forward_m, rotate_deg = float(forward_m), float(rotate_deg)
    if not np.isfinite([forward_m, rotate_deg]).all() or bool(forward_m) == bool(rotate_deg):
        raise ValueError("Specify exactly one finite nonzero distance or angle")

    def odometry():
        sample = _call("chassis/odom")
        if sample.child_frame_id != "base_link":
            raise ValueError("Expected base_link odometry")
        pose = sample.pose.pose
        return sample.header.frame_id, _frame(pose.position, pose.orientation)

    frame, before = odometry()
    result = _call("chassis/move", {"command": {"forward_m": forward_m, "rotate_deg": rotate_deg}})
    status = json.loads(result.status.data)
    if not status["ok"]:
        raise RuntimeError(status["error"])
    new_frame, after = odometry()
    if frame != new_frame:
        raise RuntimeError("Odometry frame changed during motion")
    return np.linalg.inv(after) @ before


def position_base(bounds, near_m, max_x_m, clear_m):
    """Back up on clear level ground and return target boxes in the measured frame."""
    boxes = np.asarray(bounds, dtype=float)
    near, far, clear = _vector([near_m, max_x_m, clear_m])
    if (boxes.ndim != 3 or boxes.shape[1:] != (2, 3) or not len(boxes)
            or not np.isfinite(boxes).all() or (boxes[:, 0] > boxes[:, 1]).any()
            or not 0 < near <= far or clear < 0):
        raise ValueError("Expected ordered target boxes and valid reach and clearance")
    x, y, _ = boxes.mean(axis=1).T
    if np.any(x <= 0):
        raise ValueError("Targets must be in front of the base")
    retreat = max(0., float((np.sqrt(np.maximum(0., near**2 - y**2)) - x).max()))
    if retreat > clear or x.max() + retreat > far:
        raise ValueError(
            f"Need {retreat:.3f} m retreat, clear {clear:.3f} m, "
            f"furthest x {x.max() + retreat:.3f} m, limit {far:.3f} m. "
            "Check the device limits with read_capability_doc before moving."
        )
    if retreat < .001:
        return boxes.copy()
    change = move_base(forward_m=-retreat)
    if np.linalg.norm(change[:3, 3] - [retreat, 0, 0]) > .005:
        raise RuntimeError("Unexpected base displacement. Observe again before moving.")
    rotation = change[:3, :3].T
    centers = boxes.mean(axis=1) @ rotation + change[:3, 3]
    half = (boxes[:, 1] - boxes[:, 0]) @ np.abs(rotation) / 2
    return np.stack((centers - half, centers + half), axis=1)


def propose_grasps(position, orientation=(np.pi, 0.0, 0.0)):
    """Propose one TCP pose at measured base_link xyz (m), defaulting to top-down RPY."""
    return [(_vector(position), _vector(orientation))]


def execute_grasp(grasps, clearance=0.08):
    """Open, approach the first pose along TCP +Z, then grip. Return jaw width (m)."""
    if not len(grasps) or not 0 < clearance < np.inf:
        raise ValueError("Provide a grasp and positive finite clearance in metres")
    position, orientation = map(_vector, grasps[0])
    offset = Rotation.from_euler("xyz", orientation).apply([0, 0, clearance])
    open_gripper()
    move_to_pose(position - offset, orientation)
    move_to_pose(position, orientation)
    return close_gripper()


# Keep the released robot.* calling convention for local geometry and perception.
from .geometry import (
    euler_to_rotation_matrix, measure_distance, measure_relative_rotation, measure_vector,
    rotate_by, rotation_matrix_to_euler,
)
from .perception import locate_objects
