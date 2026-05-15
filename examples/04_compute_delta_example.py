"""Step 4: compute one robot delta response.

Run:
    python examples/04_compute_delta_example.py \
      --config config/local.yaml \
      --profile ladle_01

Before running:
    - Camera calibration must exist.
    - Hand-eye calibration must exist.
    - Goal profile must exist.

This prints the same kind of values that PLC communication will eventually send.
"""

from __future__ import annotations

import argparse
import json

from ar_robot_vision.core.config import load_config
from ar_robot_vision.core.solver import PoseSolver, SolveSettings
from ar_robot_vision.core.storage import VisionStore
from ar_robot_vision.vision.camera import open_frame_source
from ar_robot_vision.vision.detector import MarkerDetector


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config/local.yaml")
    parser.add_argument("--profile", required=True)
    args = parser.parse_args()

    config = load_config(args.config)
    store = VisionStore(config.database_path)
    try:
        profile = store.get_goal_profile(args.profile)
        camera_id = profile.camera_calibration_id or config.runtime.camera_calibration_id
        handeye_id = profile.hand_eye_calibration_id or config.runtime.hand_eye_calibration_id
        camera_calibration = store.get_camera_calibration(camera_id)
        hand_eye = store.get_hand_eye_calibration(handeye_id)

        detector = MarkerDetector(
            marker=config.marker,
            preprocess=config.preprocess,
            camera_matrix=camera_calibration.camera_matrix,
            dist_coeffs=camera_calibration.dist_coeffs,
        )

        source = open_frame_source(config.camera)
        try:
            frame = source.read()
        finally:
            source.close()

        observations = detector.detect(frame)
        solver = PoseSolver(
            profile=profile,
            T_tcp_camera=hand_eye.T_tcp_camera,
            settings=SolveSettings(
                tolerance=config.tolerance,
                limits=config.limits,
                max_marker_delta_disagreement_mm=config.runtime.max_marker_delta_disagreement_mm,
                max_marker_delta_disagreement_deg=config.runtime.max_marker_delta_disagreement_deg,
            ),
        )
        result = solver.solve(observations)
    finally:
        store.close()

    print(json.dumps(result.to_json(), indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
