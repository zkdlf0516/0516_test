from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..core.config import CharucoConfig, PreprocessConfig
from ..core.transforms import rvec_tvec_to_transform
from .detector import _get_aruco_dictionary
from .preprocessing import preprocess_for_marker_detection


@dataclass
class CharucoDetection:
    """Detected ChArUco corners from one image."""

    corners: np.ndarray
    ids: np.ndarray
    marker_count: int
    corner_count: int


@dataclass
class CharucoPose:
    """Estimated pose of a ChArUco board in camera coordinates."""

    T_camera_board: np.ndarray
    reprojection_error: float | None
    corner_count: int
    marker_count: int


def create_charuco_board(config: CharucoConfig) -> object:
    """Create an OpenCV ChArUco board from config values."""
    import cv2

    dictionary = _get_aruco_dictionary(cv2, config.dictionary)
    return cv2.aruco.CharucoBoard(
        (int(config.squares_x), int(config.squares_y)),
        float(config.square_length_m),
        float(config.marker_length_m),
        dictionary,
    )


def save_charuco_board_image(config: CharucoConfig, out_path: str | Path, pixels_x: int, pixels_y: int) -> None:
    """Save a printable ChArUco board PNG.

    Print this board flat and measure the printed square length. The config's
    square_length_m/marker_length_m must match the printed physical dimensions.
    """
    import cv2

    image = generate_charuco_board_image(config, pixels_x, pixels_y)
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(out), image):
        raise RuntimeError(f"failed to save ChArUco board image: {out}")


def generate_charuco_board_image(config: CharucoConfig, pixels_x: int, pixels_y: int) -> np.ndarray:
    """Return a grayscale ChArUco board image."""
    board = create_charuco_board(config)
    return board.generateImage((int(pixels_x), int(pixels_y)))


def detect_charuco_board(
    image_bgr: np.ndarray,
    charuco_config: CharucoConfig,
    preprocess_config: PreprocessConfig,
) -> CharucoDetection | None:
    """Detect ChArUco corners in one BGR image.

    This works before camera calibration. For calibration we only need 2D
    ChArUco corners and their IDs.
    """
    import cv2

    board = create_charuco_board(charuco_config)
    gray = preprocess_for_marker_detection(image_bgr, preprocess_config)

    if hasattr(cv2.aruco, "CharucoDetector"):
        detector = cv2.aruco.CharucoDetector(board)
        charuco_corners, charuco_ids, marker_corners, marker_ids = detector.detectBoard(gray)
    else:
        dictionary = _get_aruco_dictionary(cv2, charuco_config.dictionary)
        marker_corners, marker_ids, _rejected = cv2.aruco.detectMarkers(gray, dictionary)
        if marker_ids is None or len(marker_ids) == 0:
            return None
        _count, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
            marker_corners,
            marker_ids,
            gray,
            board,
        )

    if charuco_ids is None or charuco_corners is None or len(charuco_ids) == 0:
        return None

    marker_count = 0 if marker_ids is None else len(marker_ids)
    return CharucoDetection(
        corners=np.asarray(charuco_corners, dtype=np.float32),
        ids=np.asarray(charuco_ids, dtype=np.int32),
        marker_count=int(marker_count),
        corner_count=int(len(charuco_ids)),
    )


def draw_detected_charuco_board(image_bgr: np.ndarray, detection: CharucoDetection | None) -> np.ndarray:
    """Draw detected ChArUco corners onto an image copy."""
    import cv2

    output = image_bgr.copy()
    if detection is None:
        return output

    cv2.aruco.drawDetectedCornersCharuco(output, detection.corners, detection.ids, (0, 0, 255))
    for point, corner_id in zip(detection.corners.reshape(-1, 2), detection.ids.flatten()):
        x, y = int(point[0]), int(point[1])
        cv2.circle(output, (x, y), 4, (0, 255, 255), -1)
        cv2.putText(
            output,
            str(int(corner_id)),
            (x + 5, y - 5),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
    return output


def estimate_charuco_board_pose(
    image_bgr: np.ndarray,
    charuco_config: CharucoConfig,
    preprocess_config: PreprocessConfig,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> CharucoPose | None:
    """Estimate T_camera_board for one ChArUco board image."""
    import cv2

    detection = detect_charuco_board(image_bgr, charuco_config, preprocess_config)
    if detection is None:
        return None

    board = create_charuco_board(charuco_config)
    rvec = np.zeros((3, 1), dtype=float)
    tvec = np.zeros((3, 1), dtype=float)
    ok, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
        detection.corners,
        detection.ids,
        board,
        camera_matrix,
        dist_coeffs,
        rvec,
        tvec,
    )
    if not ok:
        return None

    error = charuco_reprojection_error_px(
        board,
        detection.corners,
        detection.ids,
        rvec,
        tvec,
        camera_matrix,
        dist_coeffs,
    )
    return CharucoPose(
        T_camera_board=rvec_tvec_to_transform(rvec, tvec),
        reprojection_error=error,
        corner_count=detection.corner_count,
        marker_count=detection.marker_count,
    )


def charuco_reprojection_error_px(
    board: object,
    charuco_corners: np.ndarray,
    charuco_ids: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> float:
    """Average reprojection error for detected ChArUco corners."""
    import cv2

    object_points = board.getChessboardCorners()[charuco_ids.flatten()]
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs)
    projected = projected.reshape(-1, 2)
    actual = charuco_corners.reshape(-1, 2)
    return float(np.mean(np.linalg.norm(projected - actual, axis=1)))
