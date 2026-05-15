"""Step 1: camera and marker ID test.

Run:
    python examples/01_camera_and_marker_test.py --config config/local.yaml

What this checks:
    - Can the camera open?
    - Can the selected marker dictionary detect marker IDs?
    - Does the debug image show the correct marker outline?

This step does not need camera calibration or a robot.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2

from ar_robot_vision.core.config import load_config
from ar_robot_vision.vision.camera import open_frame_source
from ar_robot_vision.vision.marker_debug import (
    detect_marker_corners,
    draw_detected_markers,
    save_marker_image,
    summarize_detected_markers,
)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config/local.yaml")
    parser.add_argument("--marker-id", type=int, default=10)
    parser.add_argument("--out-dir", default="data/debug")
    args = parser.parse_args()

    config = load_config(args.config)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Create a marker image. You can print this or show it on another screen.
    marker_path = out_dir / f"marker_{args.marker_id}.png"
    save_marker_image(config.marker, args.marker_id, pixels=700, out_path=marker_path)

    # 2. Capture one frame from USB/RTSP/image source.
    source = open_frame_source(config.camera)
    try:
        frame = source.read()
    finally:
        source.close()

    frame_path = out_dir / "01_camera_frame.png"
    cv2.imwrite(str(frame_path), frame)

    # 3. Detect marker IDs. This is 2D detection only, so calibration is not needed.
    corners, ids = detect_marker_corners(frame, config.marker, config.preprocess)
    annotated = draw_detected_markers(frame, corners, ids)
    detected_path = out_dir / "01_detected_markers.png"
    cv2.imwrite(str(detected_path), annotated)

    print(
        json.dumps(
            {
                "created_marker": str(marker_path),
                "captured_frame": str(frame_path),
                "detected_debug_image": str(detected_path),
                "detected_markers": summarize_detected_markers(corners, ids),
            },
            indent=2,
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    main()
