"""Step 2: camera intrinsic calibration example.

Run:
    python examples/02_camera_calibration_example.py \
      --config config/local.yaml \
      --images-dir data/camera_calib_images \
      --board-cols 9 \
      --board-rows 6 \
      --square-size-m 0.025

Before running:
    Put chessboard images into data/camera_calib_images.

This stores camera_matrix/dist_coeffs into SQLite.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from ar_robot_vision.calibration import calibrate_camera_from_chessboard_images
from ar_robot_vision.core.config import load_config
from ar_robot_vision.core.storage import VisionStore


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config/local.yaml")
    parser.add_argument("--images-dir", required=True)
    parser.add_argument("--glob", default="*.png")
    parser.add_argument("--id", default="default_camera")
    parser.add_argument("--board-cols", type=int, required=True)
    parser.add_argument("--board-rows", type=int, required=True)
    parser.add_argument("--square-size-m", type=float, required=True)
    parser.add_argument("--min-sharpness", type=float, default=0.0)
    args = parser.parse_args()

    config = load_config(args.config)
    image_paths = sorted(Path(args.images_dir).glob(args.glob))

    calibration = calibrate_camera_from_chessboard_images(
        image_paths=image_paths,
        calibration_id=args.id,
        board_cols=args.board_cols,
        board_rows=args.board_rows,
        square_size_m=args.square_size_m,
        min_sharpness=args.min_sharpness,
    )

    store = VisionStore(config.database_path)
    try:
        store.save_camera_calibration(calibration)
    finally:
        store.close()

    print(
        json.dumps(
            {
                "saved_camera_calibration": calibration.calibration_id,
                "rms_error_px": calibration.rms_error,
                "valid_image_count": calibration.metadata["valid_image_count"],
                "excluded_image_count": calibration.metadata["excluded_image_count"],
                "excluded_images": calibration.metadata["excluded_images"],
                "image_size": calibration.image_size,
            },
            indent=2,
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    main()
