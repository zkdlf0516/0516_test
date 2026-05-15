import unittest

import numpy as np

from ar_robot_vision.core.solver import PoseSolver, SolveSettings
from ar_robot_vision.core.transforms import make_transform
from ar_robot_vision.core.types import GoalProfile, GoalTolerance, MarkerObservation, MotionLimits


def profile():
    return GoalProfile(
        name="test",
        marker_ids=(10, 11),
        marker_family="aruco",
        marker_size_m=0.10,
        goal_poses={
            10: np.eye(4),
            11: make_transform(np.eye(3), np.array([0.2, 0.0, 0.0])),
        },
    )


class SolverTests(unittest.TestCase):
    def solver(self):
        return PoseSolver(
            profile=profile(),
            T_tcp_camera=np.eye(4),
            settings=SolveSettings(
                tolerance=GoalTolerance(xyz_mm=1.0, rpy_deg=0.2),
                limits=MotionLimits(max_xyz_mm=100.0, max_rpy_deg=3.0),
            ),
        )

    def test_pair_success_returns_zero_delta(self):
        observations = [
            MarkerObservation(10, np.eye(4)),
            MarkerObservation(11, make_transform(np.eye(3), np.array([0.2, 0.0, 0.0]))),
        ]
        result = self.solver().solve(observations)
        self.assertEqual(result.reached_goal, 1)
        self.assertEqual(result.active_vision, 1)
        self.assertEqual(result.to_plc_fields()["delta_x"], 0)

    def test_pair_uses_fused_pose_instead_of_disagreement_fail(self):
        observations = [
            MarkerObservation(10, make_transform(np.eye(3), np.array([0.01, 0.0, 0.0]))),
            MarkerObservation(11, make_transform(np.eye(3), np.array([0.2, 0.0, 0.0]))),
        ]
        result = self.solver().solve(observations)
        self.assertEqual(result.reached_goal, 0)
        self.assertEqual(result.active_vision, 1)
        self.assertEqual(result.mode, "PAIR_TRACKING")
        self.assertAlmostEqual(result.dx_mm, 5.0)

    def test_single_marker_fallback_sends_delta_but_not_success(self):
        observations = [
            MarkerObservation(10, make_transform(np.eye(3), np.array([0.01, 0.0, 0.0]))),
        ]
        result = self.solver().solve(observations)
        self.assertEqual(result.reached_goal, 0)
        self.assertEqual(result.active_vision, 1)
        self.assertEqual(result.mode, "SINGLE_MARKER")
        self.assertAlmostEqual(result.dx_mm, 10.0)

    def test_out_of_range_is_clamped_toward_goal(self):
        observations = [
            MarkerObservation(10, make_transform(np.eye(3), np.array([0.2, 0.0, 0.0]))),
        ]
        result = self.solver().solve(observations)
        self.assertEqual(result.reached_goal, 0)
        self.assertEqual(result.active_vision, 1)
        self.assertEqual(result.mode, "SINGLE_MARKER_CLAMPED")
        self.assertEqual(result.dx_mm, 100.0)
        self.assertEqual(result.to_plc_fields()["delta_x"], 10000)


if __name__ == "__main__":
    unittest.main()
