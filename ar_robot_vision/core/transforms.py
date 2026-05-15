from __future__ import annotations

import math
from typing import Iterable

import numpy as np


# Coordinate convention used in this package:
# T_a_b means "transform from frame b into frame a".
# Example: T_camera_marker maps a point written in marker coordinates into
# camera coordinates.


def make_transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    """Create a 4x4 transform T_a_b from rotation and translation."""
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = np.asarray(rotation, dtype=float).reshape(3, 3)
    transform[:3, 3] = np.asarray(translation, dtype=float).reshape(3)
    return transform


def invert_transform(transform: np.ndarray) -> np.ndarray:
    """Invert a rigid 4x4 transform."""
    transform = np.asarray(transform, dtype=float).reshape(4, 4)
    rotation = transform[:3, :3]
    translation = transform[:3, 3]
    inverse = np.eye(4, dtype=float)
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -rotation.T @ translation
    return inverse


def rvec_tvec_to_transform(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    """Convert OpenCV solvePnP rvec/tvec to T_camera_marker."""
    import cv2

    rotation, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3, 1))
    return make_transform(rotation, np.asarray(tvec, dtype=float).reshape(3))


def transform_to_rvec_tvec(transform: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Convert a 4x4 transform to OpenCV rvec/tvec."""
    import cv2

    transform = np.asarray(transform, dtype=float).reshape(4, 4)
    rvec, _ = cv2.Rodrigues(transform[:3, :3])
    tvec = transform[:3, 3].reshape(3, 1)
    return rvec, tvec


def matrix_to_jsonable(transform: np.ndarray) -> list[list[float]]:
    """Convert numpy matrix to plain lists so it can be saved as JSON."""
    return np.asarray(transform, dtype=float).reshape(4, 4).tolist()


def matrix_from_jsonable(value: Iterable[Iterable[float]]) -> np.ndarray:
    """Convert JSON-loaded nested lists back to a 4x4 numpy matrix."""
    return np.asarray(value, dtype=float).reshape(4, 4)


def rotation_matrix_to_quaternion(rotation: np.ndarray) -> np.ndarray:
    """Convert rotation matrix to quaternion [w, x, y, z]."""
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
    trace = float(np.trace(rotation))

    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rotation[2, 1] - rotation[1, 2]) / s
        y = (rotation[0, 2] - rotation[2, 0]) / s
        z = (rotation[1, 0] - rotation[0, 1]) / s
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        w = (rotation[2, 1] - rotation[1, 2]) / s
        x = 0.25 * s
        y = (rotation[0, 1] + rotation[1, 0]) / s
        z = (rotation[0, 2] + rotation[2, 0]) / s
    elif rotation[1, 1] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        w = (rotation[0, 2] - rotation[2, 0]) / s
        x = (rotation[0, 1] + rotation[1, 0]) / s
        y = 0.25 * s
        z = (rotation[1, 2] + rotation[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        w = (rotation[1, 0] - rotation[0, 1]) / s
        x = (rotation[0, 2] + rotation[2, 0]) / s
        y = (rotation[1, 2] + rotation[2, 1]) / s
        z = 0.25 * s

    quat = np.array([w, x, y, z], dtype=float)
    return quat / np.linalg.norm(quat)


def quaternion_to_rotation_matrix(quat: np.ndarray) -> np.ndarray:
    """Convert quaternion [w, x, y, z] to rotation matrix."""
    quat = np.asarray(quat, dtype=float).reshape(4)
    quat = quat / np.linalg.norm(quat)
    w, x, y, z = quat

    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def average_rotations(rotations: list[np.ndarray]) -> np.ndarray:
    """Average rotations using normalized quaternion averaging."""
    if not rotations:
        raise ValueError("No rotations to average")

    quaternions = [rotation_matrix_to_quaternion(rotation) for rotation in rotations]
    reference = quaternions[0]
    aligned = []
    for quat in quaternions:
        # q and -q represent the same rotation. Flip signs before averaging so
        # two equivalent rotations do not cancel each other out.
        if float(np.dot(reference, quat)) < 0.0:
            quat = -quat
        aligned.append(quat)

    mean_quat = np.mean(np.vstack(aligned), axis=0)
    mean_quat = mean_quat / np.linalg.norm(mean_quat)
    return quaternion_to_rotation_matrix(mean_quat)


def average_transforms(transforms: list[np.ndarray]) -> np.ndarray:
    """Average translation and rotation of multiple rigid transforms."""
    if not transforms:
        raise ValueError("No transforms to average")

    matrices = [np.asarray(transform, dtype=float).reshape(4, 4) for transform in transforms]
    translations = np.vstack([matrix[:3, 3] for matrix in matrices])
    rotations = [matrix[:3, :3] for matrix in matrices]
    return make_transform(average_rotations(rotations), np.mean(translations, axis=0))


def euler_zyx_rx_ry_rz_to_rotation_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    """ABB-style Euler ZYX: R = Rz(rz) @ Ry(ry) @ Rx(rx)."""
    rx = math.radians(rx_deg)
    ry = math.radians(ry_deg)
    rz = math.radians(rz_deg)

    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)

    rotation_x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=float)
    rotation_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=float)
    rotation_z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=float)
    return rotation_z @ rotation_y @ rotation_x


def rotation_matrix_to_euler_zyx_rx_ry_rz(rotation: np.ndarray) -> tuple[float, float, float]:
    """Return rx, ry, rz degrees for R = Rz(rz) @ Ry(ry) @ Rx(rx)."""
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)

    # sy close to zero means pitch is near +/-90 deg. Euler angles become
    # singular there, so we use a fallback formula.
    sy = math.sqrt(rotation[0, 0] * rotation[0, 0] + rotation[1, 0] * rotation[1, 0])
    singular = sy < 1e-9

    if not singular:
        rx = math.atan2(rotation[2, 1], rotation[2, 2])
        ry = math.atan2(-rotation[2, 0], sy)
        rz = math.atan2(rotation[1, 0], rotation[0, 0])
    else:
        rx = math.atan2(-rotation[1, 2], rotation[1, 1])
        ry = math.atan2(-rotation[2, 0], sy)
        rz = 0.0

    return math.degrees(rx), math.degrees(ry), math.degrees(rz)


def transform_from_pose_mm_rpy_deg(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    rx_deg: float,
    ry_deg: float,
    rz_deg: float,
) -> np.ndarray:
    """Build a transform from millimeter translation and Euler ZYX rx/ry/rz degrees."""
    rotation = euler_zyx_rx_ry_rz_to_rotation_matrix(rx_deg, ry_deg, rz_deg)
    translation_m = np.array([x_mm, y_mm, z_mm], dtype=float) / 1000.0
    return make_transform(rotation, translation_m)


def transform_to_delta_mm_rpy_deg(transform: np.ndarray) -> tuple[float, float, float, float, float, float]:
    """Convert a relative transform to dx/dy/dz mm and rx/ry/rz deg."""
    transform = np.asarray(transform, dtype=float).reshape(4, 4)
    dx, dy, dz = transform[:3, 3] * 1000.0
    rx, ry, rz = rotation_matrix_to_euler_zyx_rx_ry_rz(transform[:3, :3])
    return float(dx), float(dy), float(dz), float(rx), float(ry), float(rz)
