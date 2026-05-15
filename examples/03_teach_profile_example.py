"""Step 3: teach marker pair goal profile.

Run:
    python examples/03_teach_profile_example.py \
      --config config/local.yaml \
      --name ladle_01 \
      --marker-ids 10,11

Before running:
    - Camera calibration must already be saved.
    - Hand-eye calibration ID should exist.
    - Robot must already be at the correct pre-coupling pose.
    - Both markers should be visible.

This saves "what correct looks like" for the marker pair.
"""

from __future__ import annotations

import argparse
import json

from ar_robot_vision.core.config import load_config
from ar_robot_vision.core.storage import VisionStore
from ar_robot_vision.core.transforms import average_transforms
from ar_robot_vision.core.types import GoalProfile
from ar_robot_vision.vision.camera import open_frame_source
from ar_robot_vision.vision.detector import MarkerDetector


def parse_marker_ids(value: str) -> list[int]:
    marker_ids = [int(part.strip()) for part in value.split(",") if part.strip()]
    if len(marker_ids) != 2:
        raise ValueError("--marker-ids must be two IDs, for example 10,11")
    return marker_ids


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config/local.yaml")
    parser.add_argument("--name", required=True)
    parser.add_argument("--marker-ids", required=True)
    parser.add_argument("--samples", type=int, default=20)
    args = parser.parse_args()

    config = load_config(args.config)
    marker_ids = parse_marker_ids(args.marker_ids)

    store = VisionStore(config.database_path)
    try:
        camera_calibration = store.get_camera_calibration(config.runtime.camera_calibration_id)
        detector = MarkerDetector(
            marker=config.marker,
            preprocess=config.preprocess,
            camera_matrix=camera_calibration.camera_matrix,
            dist_coeffs=camera_calibration.dist_coeffs,
        )

        by_id = {marker_id: [] for marker_id in marker_ids}
        source = open_frame_source(config.camera)
        try:
            while not all(len(items) >= args.samples for items in by_id.values()):
                frame = source.read()
                for observation in detector.detect(frame):
                    if observation.marker_id in by_id:
                        by_id[observation.marker_id].append(observation.T_camera_marker)
        finally:
            source.close()

        goal_poses = {
            marker_id: average_transforms(transforms[-args.samples:])
            for marker_id, transforms in by_id.items()
        }

        profile = GoalProfile(
            name=args.name,
            marker_ids=tuple(marker_ids),
            marker_family=config.marker.family,
            marker_size_m=config.marker.marker_size_m,
            goal_poses=goal_poses,
            camera_calibration_id=config.runtime.camera_calibration_id,
            hand_eye_calibration_id=config.runtime.hand_eye_calibration_id,
            metadata={"teach_samples": args.samples},
        )
        store.save_goal_profile(profile)
    finally:
        store.close()

    print(json.dumps({"saved_profile": args.name, "marker_ids": marker_ids}, indent=2))


if __name__ == "__main__":
    main()
