from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.config import MarkerConfig, PreprocessConfig
from ..core.transforms import rvec_tvec_to_transform
from ..core.types import MarkerObservation
from .preprocessing import preprocess_for_marker_detection


@dataclass
class MarkerDetector:
    """Detect markers and estimate each marker's 3D pose.

    This class is used after camera calibration because `solvePnP` needs:
    - camera_matrix
    - dist_coeffs
    - real marker size in meters

    For the earlier "does my camera see IDs?" test, use the CLI command
    `detect-markers`, which only needs 2D corner detection.
    """

    marker: MarkerConfig
    preprocess: PreprocessConfig
    camera_matrix: np.ndarray
    dist_coeffs: np.ndarray

    def detect(self, frame_bgr: np.ndarray) -> list[MarkerObservation]:
        """Return one MarkerObservation per detected marker.

        Each observation contains T_camera_marker:
        a 4x4 matrix that converts marker-coordinate points into camera
        coordinates. This is the core input used by the PoseSolver.
        """
        import cv2

        if self.marker.family.lower() not in {"aruco", "apriltag"}:
            raise ValueError(
                "runtime detection currently uses cv2.aruco dictionaries. "
                "Use marker.family=aruco and choose an AprilTag dictionary for AprilTag trials."
            )

        gray = preprocess_for_marker_detection(frame_bgr, self.preprocess)
        dictionary = _get_aruco_dictionary(cv2, self.marker.dictionary)
        parameters = _create_detector_parameters(cv2)

        # OpenCV changed the aruco API around 4.7. Support both styles so the
        # project is less fragile across PCs.
        if hasattr(cv2.aruco, "ArucoDetector"):
            detector = cv2.aruco.ArucoDetector(dictionary, parameters)
            corners, ids, _rejected = detector.detectMarkers(gray)
        else:
            corners, ids, _rejected = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)

        if ids is None:
            return []

        marker_points = marker_object_points(self.marker.marker_size_m)
        observations: list[MarkerObservation] = []
        for corner, marker_id in zip(corners, ids.flatten()):
            # solvePnP matches the marker's known 3D square corners to the
            # detected 2D image corners and estimates rvec/tvec.
            ok, rvec, tvec = cv2.solvePnP(
                marker_points,
                np.asarray(corner, dtype=np.float32),
                self.camera_matrix,
                self.dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if not ok:
                continue

            # Reprojection error is a simple quality check: project the solved
            # 3D marker corners back into the image and compare to detected
            # corners. Lower is better.
            error = reprojection_error_px(
                cv2,
                marker_points,
                np.asarray(corner, dtype=np.float32),
                rvec,
                tvec,
                self.camera_matrix,
                self.dist_coeffs,
            )
            observations.append(
                MarkerObservation(
                    marker_id=int(marker_id),
                    T_camera_marker=rvec_tvec_to_transform(rvec, tvec),
                    reprojection_error=error,
                )
            )

        return observations


def marker_object_points(marker_size_m: float) -> np.ndarray:
    """Return marker corner coordinates in the marker's own coordinate system.

    The marker origin is at the center. Z is 0 because the marker is a flat
    square. The corner order matches OpenCV aruco corner order.
    """
    size = float(marker_size_m)
    return np.array(
        [
            [-size / 2.0, size / 2.0, 0.0],
            [size / 2.0, size / 2.0, 0.0],
            [size / 2.0, -size / 2.0, 0.0],
            [-size / 2.0, -size / 2.0, 0.0],
        ],
        dtype=np.float32,
    )


def reprojection_error_px(
    cv2_module: object,
    object_points: np.ndarray,
    image_corners: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> float:
    """Compute average pixel error between detected corners and solved pose."""
    projected, _ = cv2_module.projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs)
    projected = projected.reshape(-1, 2)
    actual = image_corners.reshape(-1, 2)
    return float(np.mean(np.linalg.norm(projected - actual, axis=1)))


def _get_aruco_dictionary(cv2_module: object, dictionary_name: str) -> object:
    """Look up an OpenCV aruco dictionary by config string."""
    if not hasattr(cv2_module.aruco, dictionary_name):
        available = sorted(name for name in dir(cv2_module.aruco) if name.startswith("DICT_"))
        raise ValueError(f"unknown marker dictionary {dictionary_name!r}. Available examples: {available[:10]}")
    return cv2_module.aruco.getPredefinedDictionary(getattr(cv2_module.aruco, dictionary_name))


def _create_detector_parameters(cv2_module: object) -> object:
    """Create detector parameters across old/new OpenCV APIs."""
    if hasattr(cv2_module.aruco, "DetectorParameters"):
        return cv2_module.aruco.DetectorParameters()
    return cv2_module.aruco.DetectorParameters_create()
