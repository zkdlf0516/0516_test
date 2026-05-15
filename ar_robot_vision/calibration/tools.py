from __future__ import annotations

import csv
from pathlib import Path
from typing import Iterable

import numpy as np

from ..core.config import CharucoConfig, MarkerConfig, PreprocessConfig
from ..core.transforms import make_transform, transform_from_pose_mm_rpy_deg
from ..core.types import CameraCalibration, HandEyeCalibration
from ..vision.charuco import create_charuco_board, detect_charuco_board, estimate_charuco_board_pose
from ..vision.detector import MarkerDetector


def calibrate_camera_from_chessboard_images(
    image_paths: Iterable[str | Path],
    calibration_id: str,
    board_cols: int,
    board_rows: int,
    square_size_m: float,
    min_sharpness: float = 0.0,
) -> CameraCalibration:
    """Calibrate camera intrinsics from chessboard images.

    board_cols/board_rows are the number of inner corners, not outer squares.
    Intrinsic calibration answers:
    "How does this lens/projector map 3D rays to 2D pixels?"

    Output:
    - camera_matrix: focal length and optical center
    - dist_coeffs: lens distortion correction values
    """
    import cv2

    paths = [Path(path) for path in image_paths]
    if not paths:
        raise ValueError("no calibration images were provided")

    # The same physical chessboard corner coordinates are reused for every
    # image. Only the image-space corner positions change from photo to photo.
    object_template = np.zeros((board_rows * board_cols, 3), np.float32)
    object_template[:, :2] = (
        np.mgrid[0:board_cols, 0:board_rows].T.reshape(-1, 2) * float(square_size_m)
    )

    object_points = []
    image_points = []
    image_size: tuple[int, int] | None = None
    used_images: list[dict[str, object]] = []
    excluded_images: list[dict[str, object]] = []

    for path in paths:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            excluded_images.append({"path": str(path), "reason": "image_read_failed"})
            continue
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        current_image_size = (gray.shape[1], gray.shape[0])

        if image_size is None:
            image_size = current_image_size
        elif current_image_size != image_size:
            excluded_images.append(
                {
                    "path": str(path),
                    "reason": "image_size_mismatch",
                    "image_size": list(current_image_size),
                    "expected_image_size": list(image_size),
                }
            )
            continue

        sharpness = _laplacian_sharpness(cv2, gray)
        if min_sharpness > 0.0 and sharpness < min_sharpness:
            excluded_images.append(
                {
                    "path": str(path),
                    "reason": "too_blurry",
                    "sharpness": round(sharpness, 3),
                    "min_sharpness": min_sharpness,
                }
            )
            continue

        # findChessboardCornersSB is more robust in newer OpenCV builds. The
        # fallback keeps the code usable on older installations.
        if hasattr(cv2, "findChessboardCornersSB"):
            ok, corners = cv2.findChessboardCornersSB(gray, (board_cols, board_rows))
        else:
            ok, corners = cv2.findChessboardCorners(gray, (board_cols, board_rows))
            if ok:
                criteria = (
                    cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                    30,
                    0.001,
                )
                corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

        if ok:
            object_points.append(object_template)
            image_points.append(corners)
            used_images.append(
                {
                    "path": str(path),
                    "sharpness": round(sharpness, 3),
                    "corner_count": int(board_rows * board_cols),
                }
            )
        else:
            excluded_images.append(
                {
                    "path": str(path),
                    "reason": "chessboard_not_found",
                    "sharpness": round(sharpness, 3),
                }
            )

    if len(object_points) < 5:
        raise RuntimeError(
            f"not enough valid chessboard images: {len(object_points)} found, at least 5 recommended"
        )

    # rms is the average reprojection error in pixels. Lower is better.
    rms, camera_matrix, dist_coeffs, _rvecs, _tvecs = cv2.calibrateCamera(
        object_points,
        image_points,
        image_size,
        None,
        None,
    )

    return CameraCalibration(
        calibration_id=calibration_id,
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs.reshape(-1),
        image_size=image_size,
        rms_error=float(rms),
        metadata={
            "board_cols": board_cols,
            "board_rows": board_rows,
            "square_size_m": square_size_m,
            "valid_image_count": len(object_points),
            "input_image_count": len(paths),
            "excluded_image_count": len(excluded_images),
            "used_images": used_images,
            "excluded_images": excluded_images,
            "min_sharpness": min_sharpness,
        },
    )


def calibrate_camera_from_charuco_images(
    image_paths: Iterable[str | Path],
    calibration_id: str,
    charuco_config: CharucoConfig,
    preprocess_config: PreprocessConfig,
    min_corners: int = 8,
    min_sharpness: float = 0.0,
) -> CameraCalibration:
    """Calibrate camera intrinsics from ChArUco board images.

    ChArUco calibration is usually easier than plain chessboard calibration in
    imperfect images because ArUco IDs help identify which chessboard corners
    are visible.
    """
    import cv2

    paths = [Path(path) for path in image_paths]
    if not paths:
        raise ValueError("no ChArUco calibration images were provided")

    board = create_charuco_board(charuco_config)
    all_corners = []
    all_ids = []
    image_size: tuple[int, int] | None = None
    used_images: list[dict[str, object]] = []
    excluded_images: list[dict[str, object]] = []

    for path in paths:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            excluded_images.append({"path": str(path), "reason": "image_read_failed"})
            continue

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        current_image_size = (gray.shape[1], gray.shape[0])
        if image_size is None:
            image_size = current_image_size
        elif current_image_size != image_size:
            excluded_images.append(
                {
                    "path": str(path),
                    "reason": "image_size_mismatch",
                    "image_size": list(current_image_size),
                    "expected_image_size": list(image_size),
                }
            )
            continue

        sharpness = _laplacian_sharpness(cv2, gray)
        if min_sharpness > 0.0 and sharpness < min_sharpness:
            excluded_images.append(
                {
                    "path": str(path),
                    "reason": "too_blurry",
                    "sharpness": round(sharpness, 3),
                    "min_sharpness": min_sharpness,
                }
            )
            continue

        detection = detect_charuco_board(image, charuco_config, preprocess_config)
        if detection is None:
            excluded_images.append(
                {
                    "path": str(path),
                    "reason": "charuco_not_found",
                    "sharpness": round(sharpness, 3),
                }
            )
            continue

        if detection.corner_count < min_corners:
            excluded_images.append(
                {
                    "path": str(path),
                    "reason": "not_enough_charuco_corners",
                    "corner_count": detection.corner_count,
                    "min_corners": min_corners,
                    "marker_count": detection.marker_count,
                    "sharpness": round(sharpness, 3),
                }
            )
            continue

        all_corners.append(detection.corners)
        all_ids.append(detection.ids)
        used_images.append(
            {
                "path": str(path),
                "corner_count": detection.corner_count,
                "marker_count": detection.marker_count,
                "sharpness": round(sharpness, 3),
            }
        )

    if len(all_corners) < 5:
        raise RuntimeError(
            f"not enough valid ChArUco images: {len(all_corners)} found, at least 5 recommended"
        )

    rms, camera_matrix, dist_coeffs, _rvecs, _tvecs = cv2.aruco.calibrateCameraCharuco(
        charucoCorners=all_corners,
        charucoIds=all_ids,
        board=board,
        imageSize=image_size,
        cameraMatrix=None,
        distCoeffs=None,
    )

    return CameraCalibration(
        calibration_id=calibration_id,
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs.reshape(-1),
        image_size=image_size,
        rms_error=float(rms),
        metadata={
            "calibration_type": "charuco",
            "dictionary": charuco_config.dictionary,
            "squares_x": charuco_config.squares_x,
            "squares_y": charuco_config.squares_y,
            "square_length_m": charuco_config.square_length_m,
            "marker_length_m": charuco_config.marker_length_m,
            "valid_image_count": len(all_corners),
            "input_image_count": len(paths),
            "excluded_image_count": len(excluded_images),
            "used_images": used_images,
            "excluded_images": excluded_images,
            "min_corners": min_corners,
            "min_sharpness": min_sharpness,
        },
    )


def read_robot_pose_csv(csv_path: str | Path, image_dir: str | Path | None = None) -> list[dict[str, object]]:
    """Read hand-eye samples.

    Required columns:
    image,x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg

    The pose is base_T_tcp using ABB Euler ZYX angles stored as rx/ry/rz.
    """
    base_dir = Path(image_dir) if image_dir else Path(csv_path).parent
    records = []
    with Path(csv_path).open("r", newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            image_path = Path(row["image"])
            if not image_path.is_absolute():
                image_path = base_dir / image_path
            records.append(
                {
                    "image": image_path,
                    # Convert the CSV pose into the same 4x4 transform format
                    # used everywhere else in the codebase.
                    "T_base_tcp": transform_from_pose_mm_rpy_deg(
                        float(row["x_mm"]),
                        float(row["y_mm"]),
                        float(row["z_mm"]),
                        float(row["rx_deg"]),
                        float(row["ry_deg"]),
                        float(row["rz_deg"]),
                    ),
                }
            )
    return records


def calibrate_hand_eye_from_aruco_records(
    records: list[dict[str, object]],
    calibration_id: str,
    camera_calibration: CameraCalibration,
    marker_config: MarkerConfig,
    target_marker_id: int,
    method_name: str = "TSAI",
    max_target_reprojection_error_px: float | None = None,
) -> HandEyeCalibration:
    """Calibrate eye-in-hand T_tcp_camera from robot poses and marker images.

    Hand-eye calibration answers:
    "Where is the camera mounted relative to the robot TCP?"

    OpenCV's calibrateHandEye needs multiple samples:
    - robot TCP pose from the robot controller
    - calibration target pose seen by the camera
    """
    import cv2

    if len(records) < 5:
        raise ValueError("at least 5 hand-eye samples are required; 10-20 is better")

    detector = MarkerDetector(
        marker=marker_config,
        preprocess=PreprocessConfig(),
        camera_matrix=camera_calibration.camera_matrix,
        dist_coeffs=camera_calibration.dist_coeffs,
    )

    R_gripper2base = []
    t_gripper2base = []
    R_target2cam = []
    t_target2cam = []
    valid_count = 0
    used_samples: list[dict[str, object]] = []
    excluded_samples: list[dict[str, object]] = []

    for record in records:
        image = cv2.imread(str(record["image"]), cv2.IMREAD_COLOR)
        if image is None:
            excluded_samples.append({"image": str(record["image"]), "reason": "image_read_failed"})
            continue
        observations = detector.detect(image)
        target = next((obs for obs in observations if obs.marker_id == target_marker_id), None)
        if target is None:
            excluded_samples.append(
                {
                    "image": str(record["image"]),
                    "reason": "target_marker_not_found",
                    "detected_ids": [obs.marker_id for obs in observations],
                }
            )
            continue
        if (
            max_target_reprojection_error_px is not None
            and target.reprojection_error is not None
            and target.reprojection_error > max_target_reprojection_error_px
        ):
            excluded_samples.append(
                {
                    "image": str(record["image"]),
                    "reason": "target_reprojection_error_too_high",
                    "reprojection_error_px": round(target.reprojection_error, 3),
                    "max_target_reprojection_error_px": max_target_reprojection_error_px,
                }
            )
            continue

        T_base_tcp = np.asarray(record["T_base_tcp"], dtype=float).reshape(4, 4)
        T_camera_target = target.T_camera_marker

        # The variable names mirror OpenCV's API:
        # gripper = TCP/end-effector, base = robot base,
        # target = fixed calibration marker, cam = eye-in-hand camera.
        R_gripper2base.append(T_base_tcp[:3, :3])
        t_gripper2base.append(T_base_tcp[:3, 3])
        R_target2cam.append(T_camera_target[:3, :3])
        t_target2cam.append(T_camera_target[:3, 3])
        valid_count += 1
        used_samples.append(
            {
                "image": str(record["image"]),
                "target_marker_id": target_marker_id,
                "reprojection_error_px": round(target.reprojection_error, 3)
                if target.reprojection_error is not None
                else None,
            }
        )

    if valid_count < 5:
        raise RuntimeError(f"not enough valid hand-eye samples: {valid_count}")

    method = _hand_eye_method(cv2, method_name)
    # For eye-in-hand, OpenCV returns camera-to-gripper, which is our
    # T_tcp_camera convention.
    R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
        R_gripper2base,
        t_gripper2base,
        R_target2cam,
        t_target2cam,
        method=method,
    )

    return HandEyeCalibration(
        calibration_id=calibration_id,
        T_tcp_camera=make_transform(R_cam2gripper, np.asarray(t_cam2gripper).reshape(3)),
        method=method_name.upper(),
        metadata={
            "target_marker_id": target_marker_id,
            "marker_dictionary": marker_config.dictionary,
            "marker_size_m": marker_config.marker_size_m,
            "valid_sample_count": valid_count,
            "input_sample_count": len(records),
            "excluded_sample_count": len(excluded_samples),
            "used_samples": used_samples,
            "excluded_samples": excluded_samples,
            "camera_calibration_id": camera_calibration.calibration_id,
            "max_target_reprojection_error_px": max_target_reprojection_error_px,
        },
    )


def calibrate_hand_eye_from_charuco_records(
    records: list[dict[str, object]],
    calibration_id: str,
    camera_calibration: CameraCalibration,
    charuco_config: CharucoConfig,
    preprocess_config: PreprocessConfig,
    method_name: str = "TSAI",
    max_target_reprojection_error_px: float | None = None,
    min_corners: int = 8,
) -> HandEyeCalibration:
    """Calibrate eye-in-hand T_tcp_camera using a fixed ChArUco board target."""
    import cv2

    if len(records) < 5:
        raise ValueError("at least 5 hand-eye samples are required; 10-20 is better")

    R_gripper2base = []
    t_gripper2base = []
    R_target2cam = []
    t_target2cam = []
    used_samples: list[dict[str, object]] = []
    excluded_samples: list[dict[str, object]] = []

    for record in records:
        image = cv2.imread(str(record["image"]), cv2.IMREAD_COLOR)
        if image is None:
            excluded_samples.append({"image": str(record["image"]), "reason": "image_read_failed"})
            continue

        pose = estimate_charuco_board_pose(
            image,
            charuco_config,
            preprocess_config,
            camera_calibration.camera_matrix,
            camera_calibration.dist_coeffs,
        )
        if pose is None:
            excluded_samples.append({"image": str(record["image"]), "reason": "charuco_pose_not_found"})
            continue
        if pose.corner_count < min_corners:
            excluded_samples.append(
                {
                    "image": str(record["image"]),
                    "reason": "not_enough_charuco_corners",
                    "corner_count": pose.corner_count,
                    "min_corners": min_corners,
                }
            )
            continue
        if (
            max_target_reprojection_error_px is not None
            and pose.reprojection_error is not None
            and pose.reprojection_error > max_target_reprojection_error_px
        ):
            excluded_samples.append(
                {
                    "image": str(record["image"]),
                    "reason": "target_reprojection_error_too_high",
                    "reprojection_error_px": round(pose.reprojection_error, 3),
                    "max_target_reprojection_error_px": max_target_reprojection_error_px,
                }
            )
            continue

        T_base_tcp = np.asarray(record["T_base_tcp"], dtype=float).reshape(4, 4)
        T_camera_target = pose.T_camera_board
        R_gripper2base.append(T_base_tcp[:3, :3])
        t_gripper2base.append(T_base_tcp[:3, 3])
        R_target2cam.append(T_camera_target[:3, :3])
        t_target2cam.append(T_camera_target[:3, 3])
        used_samples.append(
            {
                "image": str(record["image"]),
                "corner_count": pose.corner_count,
                "marker_count": pose.marker_count,
                "reprojection_error_px": round(pose.reprojection_error, 3)
                if pose.reprojection_error is not None
                else None,
            }
        )

    if len(used_samples) < 5:
        raise RuntimeError(f"not enough valid ChArUco hand-eye samples: {len(used_samples)}")

    method = _hand_eye_method(cv2, method_name)
    R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
        R_gripper2base,
        t_gripper2base,
        R_target2cam,
        t_target2cam,
        method=method,
    )

    return HandEyeCalibration(
        calibration_id=calibration_id,
        T_tcp_camera=make_transform(R_cam2gripper, np.asarray(t_cam2gripper).reshape(3)),
        method=method_name.upper(),
        metadata={
            "calibration_type": "charuco_hand_eye",
            "dictionary": charuco_config.dictionary,
            "squares_x": charuco_config.squares_x,
            "squares_y": charuco_config.squares_y,
            "square_length_m": charuco_config.square_length_m,
            "marker_length_m": charuco_config.marker_length_m,
            "valid_sample_count": len(used_samples),
            "input_sample_count": len(records),
            "excluded_sample_count": len(excluded_samples),
            "used_samples": used_samples,
            "excluded_samples": excluded_samples,
            "camera_calibration_id": camera_calibration.calibration_id,
            "max_target_reprojection_error_px": max_target_reprojection_error_px,
            "min_corners": min_corners,
        },
    )


def _hand_eye_method(cv2_module: object, method_name: str) -> int:
    name = method_name.upper()
    mapping = {
        "TSAI": cv2_module.CALIB_HAND_EYE_TSAI,
        "PARK": cv2_module.CALIB_HAND_EYE_PARK,
        "HORAUD": cv2_module.CALIB_HAND_EYE_HORAUD,
        "ANDREFF": cv2_module.CALIB_HAND_EYE_ANDREFF,
        "DANIILIDIS": cv2_module.CALIB_HAND_EYE_DANIILIDIS,
    }
    if name not in mapping:
        raise ValueError(f"unsupported hand-eye method: {method_name}")
    return mapping[name]


def _laplacian_sharpness(cv2_module: object, gray_image: np.ndarray) -> float:
    """Simple blur score: higher generally means sharper edges."""
    return float(cv2_module.Laplacian(gray_image, cv2_module.CV_64F).var())
