from __future__ import annotations

from pathlib import Path

import numpy as np

from ..core.config import MarkerConfig, PreprocessConfig
from .detector import _create_detector_parameters, _get_aruco_dictionary
from .preprocessing import preprocess_for_marker_detection


def generate_marker_image(marker: MarkerConfig, marker_id: int, pixels: int) -> np.ndarray:
    """Create a printable marker image for quick camera tests.

    This does not need camera calibration. It is only for making sure the
    selected marker dictionary and ID are detectable by OpenCV.
    """
    import cv2

    dictionary = _get_aruco_dictionary(cv2, marker.dictionary)

    # Put the marker on a white canvas instead of letting it touch the image
    # border. Real photos usually have a white/background margin, and OpenCV
    # detection is more reliable with that quiet area around the black marker.
    output = np.full((pixels, pixels), 255, dtype=np.uint8)
    marker_pixels = max(20, int(pixels * 0.80))
    marker_image = np.zeros((marker_pixels, marker_pixels), dtype=np.uint8)

    if hasattr(cv2.aruco, "generateImageMarker"):
        cv2.aruco.generateImageMarker(dictionary, int(marker_id), marker_pixels, marker_image, 1)
    else:
        cv2.aruco.drawMarker(dictionary, int(marker_id), marker_pixels, marker_image, 1)

    top = (pixels - marker_pixels) // 2
    left = (pixels - marker_pixels) // 2
    output[top : top + marker_pixels, left : left + marker_pixels] = marker_image

    return output


def save_marker_image(marker: MarkerConfig, marker_id: int, pixels: int, out_path: str | Path) -> None:
    """Save a marker PNG that can be printed or shown on another screen."""
    import cv2

    image = generate_marker_image(marker, marker_id, pixels)
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(out), image):
        raise RuntimeError(f"failed to save marker image: {out}")


def detect_marker_corners(
    frame_bgr: np.ndarray,
    marker: MarkerConfig,
    preprocess: PreprocessConfig,
) -> tuple[list[np.ndarray], list[int]]:
    """Detect marker IDs and 2D corners without estimating 3D pose.

    Use this before camera calibration. It answers the simplest question:
    "Can this camera image see the marker ID at all?"
    """
    import cv2

    gray = preprocess_for_marker_detection(frame_bgr, preprocess)
    dictionary = _get_aruco_dictionary(cv2, marker.dictionary)
    parameters = _create_detector_parameters(cv2)

    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, parameters)
        corners, ids, _rejected = detector.detectMarkers(gray)
    else:
        corners, ids, _rejected = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)

    if ids is None:
        return [], []

    return [np.asarray(corner, dtype=np.float32) for corner in corners], [int(value) for value in ids.flatten()]


def summarize_detected_markers(corners: list[np.ndarray], ids: list[int]) -> list[dict[str, object]]:
    """Return beginner-readable marker detection information."""
    summaries = []
    for corner, marker_id in zip(corners, ids):
        points = corner.reshape(-1, 2)
        center = points.mean(axis=0)
        width = float(np.linalg.norm(points[1] - points[0]))
        height = float(np.linalg.norm(points[2] - points[1]))
        summaries.append(
            {
                "id": marker_id,
                "center_px": [round(float(center[0]), 1), round(float(center[1]), 1)],
                "approx_width_px": round(width, 1),
                "approx_height_px": round(height, 1),
            }
        )
    return summaries


def draw_detected_markers(frame_bgr: np.ndarray, corners: list[np.ndarray], ids: list[int]) -> np.ndarray:
    """Draw detected marker outlines and IDs onto a copy of the input image."""
    import cv2

    output = frame_bgr.copy()
    if ids:
        cv2.aruco.drawDetectedMarkers(output, corners, np.asarray(ids, dtype=np.int32).reshape(-1, 1))

    for summary in summarize_detected_markers(corners, ids):
        x, y = summary["center_px"]
        cv2.circle(output, (int(x), int(y)), 5, (0, 0, 255), -1)
        cv2.putText(
            output,
            f"ID {summary['id']}",
            (int(x) + 8, int(y) - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )

    return output
