from __future__ import annotations

import argparse
import json
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

from ..calibration import (
    calibrate_camera_from_charuco_images,
    calibrate_camera_from_chessboard_images,
    calibrate_hand_eye_from_charuco_records,
    calibrate_hand_eye_from_aruco_records,
    read_robot_pose_csv,
)
from ..core.config import AppConfig, load_config
from ..core.solver import PoseSolver, SolveSettings
from ..core.storage import VisionStore
from ..core.transforms import average_transforms, transform_to_rvec_tvec
from ..core.types import GoalProfile, HandEyeCalibration, MarkerObservation
from ..network.plc_protocol import failure_plc_fields
from ..vision.camera import open_frame_source
from ..vision.charuco import detect_charuco_board, draw_detected_charuco_board, save_charuco_board_image
from ..vision.detector import MarkerDetector
from ..vision.marker_debug import (
    detect_marker_corners,
    draw_detected_markers,
    save_marker_image,
    summarize_detected_markers,
)


def main() -> None:
    """CLI entry point.

    The CLI is intentionally split into small commands:
    - camera/marker smoke tests before calibration
    - calibration commands
    - profile teaching
    - one-shot PLC response calculation
    """
    parser = argparse.ArgumentParser(prog="arv", description="AR robot vision correction CLI")
    parser.add_argument("--config", default="config/config.example.yaml", help="YAML config path")
    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser("init-db", help="create or migrate the SQLite store")
    subparsers.add_parser("list-profiles", help="list saved marker goal profiles")

    identity_parser = subparsers.add_parser(
        "save-identity-handeye",
        help="save identity TCP_T_camera for bench tests only",
    )
    identity_parser.add_argument("--id", default="default_hand_eye")

    capture_parser = subparsers.add_parser("capture-frame", help="save one camera frame")
    capture_parser.add_argument("--out", required=True)

    generate_parser = subparsers.add_parser("generate-marker", help="save a printable marker PNG")
    generate_parser.add_argument("--id", type=int, required=True, help="marker ID to generate")
    generate_parser.add_argument("--out", required=True, help="output PNG path")
    generate_parser.add_argument("--pixels", type=int, default=700, help="image size in pixels")

    charuco_generate_parser = subparsers.add_parser(
        "generate-charuco-board",
        help="save a printable ChArUco board PNG",
    )
    charuco_generate_parser.add_argument("--out", required=True)
    charuco_generate_parser.add_argument("--pixels-x", type=int, default=1400)
    charuco_generate_parser.add_argument("--pixels-y", type=int, default=2000)

    detect_parser = subparsers.add_parser(
        "detect-markers",
        help="detect marker IDs without camera calibration",
    )
    detect_parser.add_argument("--image", default=None, help="optional image path instead of camera source")
    detect_parser.add_argument("--out", default=None, help="optional annotated debug image path")
    detect_parser.add_argument("--samples", type=int, default=1, help="number of frames to inspect")

    stream_parser = subparsers.add_parser(
        "stream-markers",
        help="open a live marker detection window; space saves raw frame samples",
    )
    stream_parser.add_argument("--save-dir", default="data/samples/raw_frames")
    stream_parser.add_argument("--prefix", default="marker_sample")
    stream_parser.add_argument("--window-name", default="AR marker stream")
    stream_parser.add_argument("--max-width", type=int, default=1280)
    stream_parser.add_argument(
        "--target",
        choices=["auto", "marker", "charuco"],
        default="auto",
        help="what to draw in the live window",
    )

    camera_calib_parser = subparsers.add_parser("camera-calibrate", help="calibrate camera from chessboard images")
    camera_calib_parser.add_argument("--images-dir", required=True)
    camera_calib_parser.add_argument("--glob", default="*.png")
    camera_calib_parser.add_argument("--id", default="default_camera")
    camera_calib_parser.add_argument("--board-cols", type=int, required=True, help="inner corner columns")
    camera_calib_parser.add_argument("--board-rows", type=int, required=True, help="inner corner rows")
    camera_calib_parser.add_argument("--square-size-m", type=float, required=True)
    camera_calib_parser.add_argument(
        "--min-sharpness",
        type=float,
        default=0.0,
        help="exclude chessboard images with Laplacian sharpness below this value",
    )

    charuco_calib_parser = subparsers.add_parser(
        "camera-calibrate-charuco",
        help="calibrate camera from ChArUco board images",
    )
    charuco_calib_parser.add_argument("--images-dir", required=True)
    charuco_calib_parser.add_argument("--glob", default="*.png")
    charuco_calib_parser.add_argument("--id", default="default_camera")
    charuco_calib_parser.add_argument("--min-corners", type=int, default=8)
    charuco_calib_parser.add_argument("--min-sharpness", type=float, default=0.0)

    handeye_parser = subparsers.add_parser("handeye-calibrate", help="calibrate eye-in-hand TCP_T_camera")
    handeye_parser.add_argument("--robot-poses-csv", required=True)
    handeye_parser.add_argument("--image-dir", default=None)
    handeye_parser.add_argument("--id", default="default_hand_eye")
    handeye_parser.add_argument("--camera-id", default=None)
    handeye_parser.add_argument("--target-marker-id", type=int, required=True)
    handeye_parser.add_argument("--target-marker-size-m", type=float, default=None)
    handeye_parser.add_argument("--target-dictionary", default=None)
    handeye_parser.add_argument(
        "--max-target-reprojection-error-px",
        type=float,
        default=None,
        help="exclude hand-eye samples whose target marker reprojection error is above this value",
    )
    handeye_parser.add_argument("--method", default="TSAI")

    charuco_handeye_parser = subparsers.add_parser(
        "handeye-calibrate-charuco",
        help="calibrate eye-in-hand TCP_T_camera using a fixed ChArUco board",
    )
    charuco_handeye_parser.add_argument("--robot-poses-csv", required=True)
    charuco_handeye_parser.add_argument("--image-dir", default=None)
    charuco_handeye_parser.add_argument("--id", default="default_hand_eye")
    charuco_handeye_parser.add_argument("--camera-id", default=None)
    charuco_handeye_parser.add_argument("--min-corners", type=int, default=8)
    charuco_handeye_parser.add_argument("--max-target-reprojection-error-px", type=float, default=None)
    charuco_handeye_parser.add_argument("--method", default="TSAI")

    teach_parser = subparsers.add_parser("teach-profile", help="save goal marker observation at taught robot pose")
    teach_parser.add_argument("--name", required=True)
    teach_parser.add_argument("--marker-ids", required=True, help="two IDs, for example 10,11")
    teach_parser.add_argument("--samples", type=int, default=None)
    teach_parser.add_argument("--camera-id", default=None)
    teach_parser.add_argument("--handeye-id", default=None)

    compute_parser = subparsers.add_parser("compute-once", help="capture, detect, compute one PLC response")
    compute_parser.add_argument("--profile", default=None)
    compute_parser.add_argument("--samples", type=int, default=None)

    stream_delta_parser = subparsers.add_parser(
        "stream-delta",
        help="continuously show live delta pose for tuning and bench tests",
    )
    stream_delta_parser.add_argument("--profile", default=None)
    stream_delta_parser.add_argument("--samples", type=int, default=None)
    stream_delta_parser.add_argument("--gui", action="store_true", help="show OpenCV imshow window with delta overlay")
    stream_delta_parser.add_argument("--imshow", action="store_true", help="same as --gui; explicit OpenCV imshow mode")
    stream_delta_parser.add_argument("--window-name", default="AR delta stream")
    stream_delta_parser.add_argument("--max-width", type=int, default=1280)
    stream_delta_parser.add_argument(
        "--print-every-sec",
        type=float,
        default=0.5,
        help="terminal print interval; use 0 to print every frame",
    )
    stream_delta_parser.add_argument(
        "--json-lines",
        action="store_true",
        help="print one compact JSON object per update instead of a readable line",
    )

    args = parser.parse_args()
    config = load_config(args.config)
    store = VisionStore(config.database_path)
    try:
        _dispatch(args, config, store)
    finally:
        store.close()


def _dispatch(args: argparse.Namespace, config: AppConfig, store: VisionStore) -> None:
    """Route the parsed CLI command to the correct helper function."""
    if args.command == "init-db":
        print(f"database ready: {config.database_path}")
        return

    if args.command == "list-profiles":
        _print_json(store.list_goal_profiles())
        return

    if args.command == "save-identity-handeye":
        store.save_hand_eye_calibration(
            HandEyeCalibration(
                calibration_id=args.id,
                T_tcp_camera=np.eye(4),
                method="IDENTITY_BENCH_TEST_ONLY",
                metadata={"warning": "Use real hand-eye calibration for robot operation."},
            )
        )
        print(f"saved identity hand-eye calibration: {args.id}")
        return

    if args.command == "capture-frame":
        _capture_frame(config, args.out)
        return

    if args.command == "generate-marker":
        save_marker_image(config.marker, marker_id=args.id, pixels=args.pixels, out_path=args.out)
        print(f"saved marker ID {args.id}: {args.out}")
        return

    if args.command == "generate-charuco-board":
        save_charuco_board_image(config.charuco, args.out, args.pixels_x, args.pixels_y)
        print(f"saved ChArUco board: {args.out}")
        return

    if args.command == "detect-markers":
        _detect_markers(config, args.out, args.samples, args.image)
        return

    if args.command == "stream-markers":
        _stream_markers(config, args.save_dir, args.prefix, args.window_name, args.max_width, args.target)
        return

    if args.command == "camera-calibrate":
        image_paths = sorted(Path(args.images_dir).glob(args.glob))
        calibration = calibrate_camera_from_chessboard_images(
            image_paths=image_paths,
            calibration_id=args.id,
            board_cols=args.board_cols,
            board_rows=args.board_rows,
            square_size_m=args.square_size_m,
            min_sharpness=args.min_sharpness,
        )
        store.save_camera_calibration(calibration)
        _print_json(
            {
                "saved_camera_calibration": calibration.calibration_id,
                "rms_error": calibration.rms_error,
                "image_size": calibration.image_size,
                "metadata": calibration.metadata,
            }
        )
        return

    if args.command == "camera-calibrate-charuco":
        image_paths = sorted(Path(args.images_dir).glob(args.glob))
        calibration = calibrate_camera_from_charuco_images(
            image_paths=image_paths,
            calibration_id=args.id,
            charuco_config=config.charuco,
            preprocess_config=config.preprocess,
            min_corners=args.min_corners,
            min_sharpness=args.min_sharpness,
        )
        store.save_camera_calibration(calibration)
        _print_json(
            {
                "saved_camera_calibration": calibration.calibration_id,
                "rms_error": calibration.rms_error,
                "image_size": calibration.image_size,
                "metadata": calibration.metadata,
            }
        )
        return

    if args.command == "handeye-calibrate":
        camera_id = args.camera_id or config.runtime.camera_calibration_id
        camera_calibration = store.get_camera_calibration(camera_id)
        records = read_robot_pose_csv(args.robot_poses_csv, args.image_dir)
        target_marker_config = replace(
            config.marker,
            marker_size_m=args.target_marker_size_m
            if args.target_marker_size_m is not None
            else config.marker.marker_size_m,
            dictionary=args.target_dictionary or config.marker.dictionary,
        )
        calibration = calibrate_hand_eye_from_aruco_records(
            records=records,
            calibration_id=args.id,
            camera_calibration=camera_calibration,
            marker_config=target_marker_config,
            target_marker_id=args.target_marker_id,
            method_name=args.method,
            max_target_reprojection_error_px=args.max_target_reprojection_error_px,
        )
        store.save_hand_eye_calibration(calibration)
        _print_json(
            {
                "saved_hand_eye_calibration": calibration.calibration_id,
                "T_tcp_camera": calibration.T_tcp_camera.tolist(),
                "metadata": calibration.metadata,
            }
        )
        return

    if args.command == "handeye-calibrate-charuco":
        camera_id = args.camera_id or config.runtime.camera_calibration_id
        camera_calibration = store.get_camera_calibration(camera_id)
        records = read_robot_pose_csv(args.robot_poses_csv, args.image_dir)
        calibration = calibrate_hand_eye_from_charuco_records(
            records=records,
            calibration_id=args.id,
            camera_calibration=camera_calibration,
            charuco_config=config.charuco,
            preprocess_config=config.preprocess,
            method_name=args.method,
            max_target_reprojection_error_px=args.max_target_reprojection_error_px,
            min_corners=args.min_corners,
        )
        store.save_hand_eye_calibration(calibration)
        _print_json(
            {
                "saved_hand_eye_calibration": calibration.calibration_id,
                "T_tcp_camera": calibration.T_tcp_camera.tolist(),
                "metadata": calibration.metadata,
            }
        )
        return

    if args.command == "teach-profile":
        _teach_profile(args, config, store)
        return

    if args.command == "compute-once":
        _compute_once(args, config, store)
        return

    if args.command == "stream-delta":
        _stream_delta(args, config, store)
        return

    raise ValueError(f"unknown command: {args.command}")


def _capture_frame(config: AppConfig, out_path: str) -> None:
    """Open the configured camera source and save exactly one BGR image."""
    import cv2

    source = open_frame_source(config.camera)
    try:
        frame = source.read()
        source_info = source.info()
    finally:
        source.close()
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), frame)
    _print_json({"saved_frame": str(out), "shape": list(frame.shape), "camera": source_info})


def _detect_markers(config: AppConfig, out_path: str | None, samples: int, image_path: str | None) -> None:
    """Camera smoke test: detect marker IDs without calibration data.

    This command is deliberately simpler than compute-once. It does not estimate
    3D pose and does not need camera_matrix/dist_coeffs. Use it first when a USB
    or RTSP camera is connected.
    """
    import cv2

    if image_path:
        frame = cv2.imread(image_path, cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError(f"failed to read image: {image_path}")
        frames = [frame]
        source = None
    else:
        frames = []
        source = open_frame_source(config.camera)

    last_frame = None
    last_corners: list[np.ndarray] = []
    last_ids: list[int] = []
    id_counts: dict[int, int] = {}

    try:
        for _ in range(max(1, samples)):
            frame = frames[0] if frames else source.read()
            corners, ids = detect_marker_corners(frame, config.marker, config.preprocess)
            last_frame = frame
            last_corners = corners
            last_ids = ids
            for marker_id in ids:
                id_counts[marker_id] = id_counts.get(marker_id, 0) + 1
            time.sleep(0.03)
    finally:
        if source is not None:
            source.close()

    if out_path and last_frame is not None:
        annotated = draw_detected_markers(last_frame, last_corners, last_ids)
        out = Path(out_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), annotated)

    _print_json(
        {
            "marker_dictionary": config.marker.dictionary,
            "samples": max(1, samples),
            "source": image_path or config.camera.source,
            "detected_id_counts": id_counts,
            "last_frame_markers": summarize_detected_markers(last_corners, last_ids),
            "debug_image": out_path,
        }
    )


def _stream_markers(
    config: AppConfig,
    save_dir: str,
    prefix: str,
    window_name: str,
    max_width: int,
    target: str,
) -> None:
    """Live marker detection window.

    Controls:
    - Space: save the raw, unannotated BGR frame for later calibration/tests.
    - q or ESC: quit.

    The saved raw files are intentionally not annotated. Calibration should use
    the original camera pixels, not an image with debug drawings.
    """
    import cv2

    save_path = Path(save_dir)
    save_path.mkdir(parents=True, exist_ok=True)
    source = open_frame_source(config.camera)
    camera_info = source.info()
    saved_count = 0

    print(json.dumps({"camera": camera_info, "save_dir": str(save_path)}, indent=2, ensure_ascii=False))
    print("Controls: SPACE=save raw frame, q/ESC=quit")

    try:
        while True:
            frame = source.read()
            annotated, status_detail = _annotate_stream_frame(frame, config, target)
            display = _resize_for_display(annotated, max_width=max_width)

            status = f"{status_detail} | saved: {saved_count} | SPACE save | q/ESC quit"
            cv2.putText(
                display,
                status,
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            cv2.imshow(window_name, display)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break
            if key == 32:
                timestamp = time.strftime("%Y%m%d_%H%M%S")
                out = save_path / f"{prefix}_{timestamp}_{saved_count:04d}.png"
                cv2.imwrite(str(out), frame)
                saved_count += 1
                print(f"saved raw frame: {out}")
    finally:
        source.close()
        cv2.destroyAllWindows()


def _annotate_stream_frame(frame: np.ndarray, config: AppConfig, target: str) -> tuple[np.ndarray, str]:
    """Draw marker or ChArUco detection for the live stream window."""
    charuco_detection = None
    if target in {"auto", "charuco"}:
        charuco_detection = detect_charuco_board(frame, config.charuco, config.preprocess)
        if charuco_detection is not None:
            annotated = draw_detected_charuco_board(frame, charuco_detection)
            return (
                annotated,
                f"ChArUco corners: {charuco_detection.corner_count}, markers: {charuco_detection.marker_count}",
            )
        if target == "charuco":
            return frame.copy(), "ChArUco corners: 0, markers: 0"

    corners, ids = detect_marker_corners(frame, config.marker, config.preprocess)
    annotated = draw_detected_markers(frame, corners, ids)
    return annotated, f"ArUco IDs: {ids if ids else []}"


def _resize_for_display(frame: np.ndarray, max_width: int) -> np.ndarray:
    """Resize only the GUI display image, never the saved raw frame."""
    import cv2

    if max_width <= 0 or frame.shape[1] <= max_width:
        return frame
    scale = max_width / frame.shape[1]
    height = int(frame.shape[0] * scale)
    return cv2.resize(frame, (max_width, height), interpolation=cv2.INTER_AREA)


def _teach_profile(args: argparse.Namespace, config: AppConfig, store: VisionStore) -> None:
    """Save goal marker poses at the manually taught pre-coupling robot pose.

    Important operational meaning:
    the robot is already at the desired pre-coupling pose when this command runs.
    The observed marker poses are therefore stored as "this is what correct looks like".
    """
    marker_ids = _parse_marker_ids(args.marker_ids)
    camera_id = args.camera_id or config.runtime.camera_calibration_id
    handeye_id = args.handeye_id or config.runtime.hand_eye_calibration_id
    camera_calibration = store.get_camera_calibration(camera_id)
    detector = MarkerDetector(config.marker, config.preprocess, camera_calibration.camera_matrix, camera_calibration.dist_coeffs)
    samples = args.samples or config.runtime.teach_samples
    observations = _collect_average_observations(config, detector, samples=samples, required_ids=marker_ids)

    missing = [marker_id for marker_id in marker_ids if marker_id not in observations]
    if missing:
        raise RuntimeError(f"cannot teach profile; missing marker IDs: {missing}")

    profile = GoalProfile(
        name=args.name,
        marker_ids=tuple(marker_ids),
        marker_family=config.marker.family,
        marker_size_m=config.marker.marker_size_m,
        goal_poses={marker_id: observations[marker_id].T_camera_marker for marker_id in marker_ids},
        camera_calibration_id=camera_id,
        hand_eye_calibration_id=handeye_id,
        metadata={
            "teach_samples": samples,
            "note": "goal observation captured at robot pre-coupling taught pose",
        },
    )
    store.save_goal_profile(profile)
    _print_json({"saved_profile": profile.name, "marker_ids": list(profile.marker_ids)})


def _compute_once(args: argparse.Namespace, config: AppConfig, store: VisionStore) -> None:
    """Compute one PLC-style response for one robot request.

    This is the command that matches the intended runtime loop:
    robot/PLC requests -> vision captures current frame(s) -> vision returns
    reached_goal, Active Vision, and scaled delta fields.
    """
    profile_name = args.profile or config.runtime.profile_name
    profile = store.get_goal_profile(profile_name) if profile_name else None
    camera_id = (
        profile.camera_calibration_id
        if profile is not None and profile.camera_calibration_id
        else config.runtime.camera_calibration_id
    )
    camera_calibration = store.get_camera_calibration(camera_id)
    detector = MarkerDetector(config.marker, config.preprocess, camera_calibration.camera_matrix, camera_calibration.dist_coeffs)
    samples = args.samples or config.runtime.compute_samples
    required_ids = list(profile.marker_ids) if profile is not None else None
    observations = list(_collect_average_observations(config, detector, samples=samples, required_ids=required_ids).values())
    observations = _filter_reprojection_observations(config, observations)

    detected_ids = [observation.marker_id for observation in observations]
    if profile is None:
        if not detected_ids:
            _print_json(
                {
                    "mode": "NOT_FOUND",
                    "reason": "no marker was detected",
                    "detected_ids": detected_ids,
                    "plc_fields": failure_plc_fields(),
                }
            )
            return
        profile = store.find_profile_for_detected_ids(detected_ids)
        if profile is None:
            result = {
                "mode": "NO_PROFILE",
                "reason": "no saved profile matched the detected marker IDs",
                "detected_ids": detected_ids,
                "plc_fields": failure_plc_fields(),
            }
            _print_json(result)
            return

        # Auto profile selection needs one short detection pass first. Once the
        # matching profile is known, collect again while aiming for that
        # profile's two marker IDs. This makes --samples/runtime.compute_samples
        # stabilize the pair fusion path instead of accidentally averaging only
        # whichever marker appeared first.
        observations = list(
            _collect_average_observations(
                config,
                detector,
                samples=samples,
                required_ids=list(profile.marker_ids),
            ).values()
        )
        observations = _filter_reprojection_observations(config, observations)

    handeye_id = profile.hand_eye_calibration_id or config.runtime.hand_eye_calibration_id
    hand_eye = store.get_hand_eye_calibration(handeye_id)
    solver = PoseSolver(
        profile=profile,
        T_tcp_camera=hand_eye.T_tcp_camera,
        settings=SolveSettings(
            tolerance=config.tolerance,
            limits=config.limits,
        ),
    )
    result = solver.solve(observations)
    _print_json(result.to_json())


def _stream_delta(args: argparse.Namespace, config: AppConfig, store: VisionStore) -> None:
    """Continuously compute and display the current robot correction delta.

    This is a tuning/debug command, not the PLC request/response loop. It keeps
    the camera open and updates a rolling average every frame so you can move
    the marker or robot and immediately see how the delta changes.
    """
    import cv2

    profile_name = args.profile or config.runtime.profile_name
    profile = store.get_goal_profile(profile_name) if profile_name else None
    camera_id = (
        profile.camera_calibration_id
        if profile is not None and profile.camera_calibration_id
        else config.runtime.camera_calibration_id
    )
    camera_calibration = store.get_camera_calibration(camera_id)
    hand_eye = None
    solver = None

    detector = MarkerDetector(config.marker, config.preprocess, camera_calibration.camera_matrix, camera_calibration.dist_coeffs)
    samples = max(1, int(args.samples or config.runtime.compute_samples))
    source = open_frame_source(config.camera)
    buffers: dict[int, list[MarkerObservation]] = {}
    last_seen_frame: dict[int, int] = {}
    last_print_at = 0.0
    frame_count = 0
    max_stale_frames = max(samples * 3, 10)
    show_imshow = bool(args.gui or args.imshow)

    print(json.dumps({"camera": source.info(), "samples": samples, "profile": profile.name if profile else None}, indent=2, ensure_ascii=False))
    if show_imshow:
        print("OpenCV imshow window enabled. Controls: q/ESC=quit")
    else:
        print("Press Ctrl+C to quit")

    try:
        while True:
            frame = source.read()
            frame_count += 1
            raw_observations = _filter_reprojection_observations(config, detector.detect(frame))

            if profile is not None:
                allowed_ids = set(profile.marker_ids)
                raw_observations = [item for item in raw_observations if item.marker_id in allowed_ids]

            for observation in raw_observations:
                items = buffers.setdefault(observation.marker_id, [])
                items.append(observation)
                last_seen_frame[observation.marker_id] = frame_count
                if len(items) > samples:
                    del items[:-samples]

            _drop_stale_observation_buffers(buffers, last_seen_frame, frame_count, max_stale_frames)
            averaged_observations = _average_observation_buffers(buffers, samples)
            detected_ids = [observation.marker_id for observation in raw_observations]

            if profile is None:
                profile = store.find_profile_for_detected_ids(detected_ids)
                if profile is not None:
                    next_camera_id = profile.camera_calibration_id or camera_id
                    if next_camera_id != camera_id:
                        camera_id = next_camera_id
                        camera_calibration = store.get_camera_calibration(camera_id)
                        detector = MarkerDetector(
                            config.marker,
                            config.preprocess,
                            camera_calibration.camera_matrix,
                            camera_calibration.dist_coeffs,
                        )
                        buffers = {}
                        last_seen_frame = {}
                    handeye_id = profile.hand_eye_calibration_id or config.runtime.hand_eye_calibration_id
                    hand_eye = store.get_hand_eye_calibration(handeye_id)
                    solver = _create_solver(profile, hand_eye.T_tcp_camera, config)
                    allowed_ids = set(profile.marker_ids)
                    buffers = {
                        marker_id: items
                        for marker_id, items in buffers.items()
                        if marker_id in allowed_ids
                    }
                    last_seen_frame = {
                        marker_id: seen_at
                        for marker_id, seen_at in last_seen_frame.items()
                        if marker_id in allowed_ids
                    }
                    averaged_observations = _average_observation_buffers(buffers, samples)

            if profile is not None and solver is None:
                handeye_id = profile.hand_eye_calibration_id or config.runtime.hand_eye_calibration_id
                hand_eye = store.get_hand_eye_calibration(handeye_id)
                solver = _create_solver(profile, hand_eye.T_tcp_camera, config)

            if solver is None:
                result_payload = _simple_fail_payload(
                    mode="NOT_FOUND" if not detected_ids else "NO_PROFILE",
                    reason="no marker/profile is ready for live delta",
                    detected_ids=detected_ids,
                )
            else:
                result_payload = solver.solve(averaged_observations).to_json()
                result_payload["sample_counts"] = {
                    marker_id: len(items)
                    for marker_id, items in sorted(buffers.items())
                }

            now = time.time()
            should_print = args.print_every_sec <= 0 or now - last_print_at >= args.print_every_sec
            if should_print:
                last_print_at = now
                if args.json_lines:
                    print(json.dumps(result_payload, ensure_ascii=False), flush=True)
                else:
                    print(_format_live_delta_line(result_payload), flush=True)

            if show_imshow:
                annotated = _draw_live_marker_rendering(
                    frame,
                    config,
                    raw_observations,
                    camera_calibration.camera_matrix,
                    camera_calibration.dist_coeffs,
                )
                annotated = _draw_delta_overlay(annotated, result_payload, samples=samples, frame_count=frame_count)
                display = _resize_for_display(annotated, max_width=args.max_width)
                cv2.imshow(args.window_name, display)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
    except KeyboardInterrupt:
        print("\nstream-delta stopped")
    finally:
        source.close()
        if show_imshow:
            cv2.destroyAllWindows()


def _create_solver(profile: GoalProfile, T_tcp_camera: np.ndarray, config: AppConfig) -> PoseSolver:
    """Build the solver with the current config thresholds."""
    return PoseSolver(
        profile=profile,
        T_tcp_camera=T_tcp_camera,
        settings=SolveSettings(
            tolerance=config.tolerance,
            limits=config.limits,
        ),
    )


def _average_observation_buffers(
    buffers: dict[int, list[MarkerObservation]],
    samples: int,
) -> list[MarkerObservation]:
    """Average the recent observations held for each marker ID."""
    averaged = []
    for marker_id, items in sorted(buffers.items()):
        chosen = items[-samples:]
        if not chosen:
            continue
        averaged.append(
            MarkerObservation(
                marker_id=marker_id,
                T_camera_marker=average_transforms([item.T_camera_marker for item in chosen]),
                reprojection_error=float(np.mean([item.reprojection_error for item in chosen if item.reprojection_error is not None]))
                if any(item.reprojection_error is not None for item in chosen)
                else None,
            )
        )
    return averaged


def _drop_stale_observation_buffers(
    buffers: dict[int, list[MarkerObservation]],
    last_seen_frame: dict[int, int],
    frame_count: int,
    max_stale_frames: int,
) -> None:
    """Remove marker pose buffers that have not been refreshed recently."""
    stale_ids = [
        marker_id
        for marker_id, seen_at in last_seen_frame.items()
        if frame_count - seen_at > max_stale_frames
    ]
    for marker_id in stale_ids:
        buffers.pop(marker_id, None)
        last_seen_frame.pop(marker_id, None)


def _simple_fail_payload(mode: str, reason: str, detected_ids: list[int]) -> dict[str, object]:
    """Return the same PLC-shaped fields used by failed compute-once responses."""
    return {
        "mode": mode,
        "reason": reason,
        "reached_goal": 2,
        "active_vision": 2,
        "delta": {
            "dx_mm": 0.0,
            "dy_mm": 0.0,
            "dz_mm": 0.0,
            "rx_deg": 0.0,
            "ry_deg": 0.0,
            "rz_deg": 0.0,
        },
        "plc_fields": failure_plc_fields(),
        "detected_ids": detected_ids,
        "matched_ids": [],
    }


def _format_live_delta_line(payload: dict[str, object]) -> str:
    """Compact terminal line for humans watching live tuning."""
    delta = payload.get("delta", {})
    plc = payload.get("plc_fields", {})
    sample_counts = payload.get("sample_counts", {})
    return (
        f"{time.strftime('%H:%M:%S')} "
        f"mode={payload.get('mode')} "
        f"rg={payload.get('reached_goal', plc.get('reached_goal'))} "
        f"av={payload.get('active_vision', plc.get('active_vision'))} "
        f"ids={payload.get('matched_ids') or payload.get('detected_ids')} "
        f"dx={delta.get('dx_mm', 0.0):>7.2f}mm "
        f"dy={delta.get('dy_mm', 0.0):>7.2f}mm "
        f"dz={delta.get('dz_mm', 0.0):>7.2f}mm "
        f"rx={delta.get('rx_deg', 0.0):>6.2f}deg "
        f"ry={delta.get('ry_deg', 0.0):>6.2f}deg "
        f"rz={delta.get('rz_deg', 0.0):>6.2f}deg "
        f"samples={sample_counts}"
    )


def _draw_delta_overlay(
    frame: np.ndarray,
    payload: dict[str, object],
    samples: int,
    frame_count: int,
) -> np.ndarray:
    """Draw the live delta result on top of the camera frame."""
    import cv2

    display = frame.copy()
    delta = payload.get("delta", {})
    plc = payload.get("plc_fields", {})
    sample_counts = payload.get("sample_counts", {})
    lines = [
        f"frame {frame_count} | samples target: {samples}",
        f"mode: {payload.get('mode')} | reached_goal: {payload.get('reached_goal', plc.get('reached_goal'))} | active_vision: {payload.get('active_vision', plc.get('active_vision'))}",
        f"ids: matched={payload.get('matched_ids')} detected={payload.get('detected_ids')}",
        f"xyz mm: X {delta.get('dx_mm', 0.0):.2f} | Y {delta.get('dy_mm', 0.0):.2f} | Z {delta.get('dz_mm', 0.0):.2f}",
        f"rpy deg: RX {delta.get('rx_deg', 0.0):.2f} | RY {delta.get('ry_deg', 0.0):.2f} | RZ {delta.get('rz_deg', 0.0):.2f}",
        f"plc: X {plc.get('delta_x', 0)} Y {plc.get('delta_y', 0)} Z {plc.get('delta_z', 0)} RX {plc.get('roll_rx', 0)} RY {plc.get('pitch_ry', 0)} RZ {plc.get('yaw_rz', 0)}",
        f"sample counts: {sample_counts}",
        "q/ESC quit",
    ]
    x, y = 18, 30
    line_height = 28
    panel_height = line_height * len(lines) + 18
    panel_width = min(display.shape[1] - 20, 980)
    overlay = display.copy()
    cv2.rectangle(overlay, (10, 10), (panel_width, panel_height), (0, 0, 0), thickness=-1)
    cv2.addWeighted(overlay, 0.62, display, 0.38, 0, display)

    mode = str(payload.get("mode", ""))
    color = (0, 220, 0) if mode == "SUCCESS" else (0, 220, 255) if "TRACKING" in mode else (0, 80, 255)
    for index, line in enumerate(lines):
        cv2.putText(
            display,
            line,
            (x, y + index * line_height),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            color if index == 1 else (245, 245, 245),
            2 if index == 1 else 1,
            cv2.LINE_AA,
        )
    return display


def _draw_live_marker_rendering(
    frame: np.ndarray,
    config: AppConfig,
    observations: list[MarkerObservation],
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> np.ndarray:
    """Draw live marker outlines, IDs, centers, and pose axes.

    The outline/ID rendering shows what the camera detects in 2D. The pose axes
    are drawn only for observations that passed pose estimation and filtering,
    so they show which markers are actually being used by the delta solver.
    """
    import cv2

    corners, ids = detect_marker_corners(frame, config.marker, config.preprocess)
    rendered = draw_detected_markers(frame, corners, ids)

    axis_length_m = max(float(config.marker.marker_size_m) * 0.5, 0.01)
    for observation in observations:
        rvec, tvec = transform_to_rvec_tvec(observation.T_camera_marker)
        cv2.drawFrameAxes(
            rendered,
            camera_matrix,
            dist_coeffs,
            rvec,
            tvec,
            axis_length_m,
            2,
        )

    return rendered


def _filter_reprojection_observations(
    config: AppConfig,
    observations: list[MarkerObservation],
) -> list[MarkerObservation]:
    """Drop noisy marker poses when a reprojection-error limit is configured."""
    if config.runtime.max_marker_reprojection_error_px is None:
        return observations
    return [
        observation
        for observation in observations
        if observation.reprojection_error is None
        or observation.reprojection_error <= config.runtime.max_marker_reprojection_error_px
    ]


def _collect_average_observations(
    config: AppConfig,
    detector: MarkerDetector,
    samples: int,
    required_ids: list[int] | None,
) -> dict[int, MarkerObservation]:
    """Collect marker poses over a few frames and average them by marker ID.

    This is the first simple stabilization layer. It is intentionally basic:
    no Kalman filter yet, just a short multi-frame average so a single noisy
    frame does not directly become a robot command.
    """
    source = open_frame_source(config.camera)
    by_id: dict[int, list[MarkerObservation]] = {}
    max_attempts = max(samples * 5, samples)
    try:
        for _attempt in range(max_attempts):
            frame = source.read()
            observations = detector.detect(frame)
            for observation in observations:
                if required_ids is not None and observation.marker_id not in required_ids:
                    continue
                by_id.setdefault(observation.marker_id, []).append(observation)

            if required_ids:
                if all(len(by_id.get(marker_id, [])) >= samples for marker_id in required_ids):
                    break
            elif any(len(items) >= samples for items in by_id.values()):
                # For compute-once, this gives a short stable batch without waiting for every visible ID.
                if sum(len(items) for items in by_id.values()) >= samples:
                    break
            time.sleep(0.03)
    finally:
        source.close()

    averaged = {}
    for marker_id, items in by_id.items():
        chosen = items[-samples:]
        averaged[marker_id] = MarkerObservation(
            marker_id=marker_id,
            T_camera_marker=average_transforms([item.T_camera_marker for item in chosen]),
            reprojection_error=float(np.mean([item.reprojection_error for item in chosen if item.reprojection_error is not None]))
            if any(item.reprojection_error is not None for item in chosen)
            else None,
        )
    return averaged


def _parse_marker_ids(value: str) -> list[int]:
    parts = [part.strip() for part in value.split(",") if part.strip()]
    if len(parts) != 2:
        raise ValueError("--marker-ids must contain exactly two IDs, for example 10,11")
    return [int(part) for part in parts]


def _print_json(payload: object) -> None:
    print(json.dumps(payload, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
