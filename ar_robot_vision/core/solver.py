from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .transforms import average_transforms, invert_transform, transform_to_delta_mm_rpy_deg
from .types import GoalProfile, GoalTolerance, MarkerObservation, MotionLimits, VisionResult


@dataclass
class SolveSettings:
    """Runtime thresholds used after marker pose detection."""

    tolerance: GoalTolerance
    limits: MotionLimits


class PoseSolver:
    """Convert marker observations into the PLC response decision.

    This class does not open cameras and does not talk to PLC. It only answers:
    "Given the current marker poses and the taught goal marker poses, how much
    should the robot TCP move?"
    """

    def __init__(self, profile: GoalProfile, T_tcp_camera: np.ndarray, settings: SolveSettings):
        # profile contains the taught "correct view" for each marker ID.
        self.profile = profile

        # T_tcp_camera is the hand-eye calibration result. It converts a camera
        # relative motion into the robot TCP coordinate system.
        self.T_tcp_camera = np.asarray(T_tcp_camera, dtype=float).reshape(4, 4)
        self.settings = settings

    def solve(self, observations: list[MarkerObservation]) -> VisionResult:
        """Return one PLC response from the currently visible markers.

        Basic logic:
        1. Match visible marker IDs against the selected goal profile.
        2. For every matched marker, compute current -> goal delta in camera coordinates.
        3. If two markers are visible, fuse the two current poses and the two goal poses.
        4. Convert the fused camera delta to TCP coordinates using hand-eye.
        5. Apply safety/status rules:
           - two markers and inside tolerance -> SUCCESS, zero delta
           - one marker -> valid correction, but never SUCCESS
           - correction larger than one robot step -> clamp to the step limit
           - not found/profile missing -> fail with zero delta
        """
        detected_ids = [observation.marker_id for observation in observations]
        by_id = {observation.marker_id: observation for observation in observations}

        # Keep the profile order. If the profile is (10, 11), matched_ids will
        # also be [10, 11] when both are visible.
        matched_ids = [marker_id for marker_id in self.profile.marker_ids if marker_id in by_id]

        if not matched_ids:
            return VisionResult(
                reached_goal=2,
                active_vision=2,
                mode="NOT_FOUND",
                reason="no marker from the selected profile was detected",
                detected_ids=detected_ids,
                matched_ids=[],
            )

        current_poses = []
        goal_poses = []
        for marker_id in matched_ids:
            goal_pose = self.profile.goal_poses.get(marker_id)
            if goal_pose is None:
                return VisionResult(
                    reached_goal=2,
                    active_vision=2,
                    mode="NO_PROFILE",
                    reason=f"profile has no goal pose for marker {marker_id}",
                    detected_ids=detected_ids,
                    matched_ids=matched_ids,
                )
            current_pose = by_id[marker_id].T_camera_marker

            current_poses.append(current_pose)
            goal_poses.append(goal_pose)

        # OpenCV gives T_camera_marker. The taught goal is also T_camera_marker.
        #
        # One marker:
        #   compare that marker's current pose with that marker's taught pose.
        #
        # Two markers:
        #   first make one virtual "pair pose" from the two current marker poses,
        #   make the same virtual pair pose from the taught goal poses, then
        #   compare those two pair poses. This is more tolerant of small marker
        #   attachment/measurement differences than comparing each marker's
        #   delta against the other and declaring UNSTABLE.
        fused_current_pose = average_transforms(current_poses)
        fused_goal_pose = average_transforms(goal_poses)
        fused_camera_delta = fused_current_pose @ invert_transform(fused_goal_pose)

        # Convert camera-coordinate delta into TCP-coordinate delta:
        # D_tcp = T_tcp_camera * D_camera * inverse(T_tcp_camera)
        tcp_delta = self.T_tcp_camera @ fused_camera_delta @ invert_transform(self.T_tcp_camera)
        dx, dy, dz, rx, ry, rz = transform_to_delta_mm_rpy_deg(tcp_delta)

        result = VisionResult(
            reached_goal=0,
            active_vision=1,
            dx_mm=round(dx, 2),
            dy_mm=round(dy, 2),
            dz_mm=round(dz, 2),
            rx_deg=round(rx, 2),
            ry_deg=round(ry, 2),
            rz_deg=round(rz, 2),
            mode="PAIR_TRACKING" if len(matched_ids) == 2 else "SINGLE_MARKER",
            reason="delta is valid for robot correction",
            detected_ids=detected_ids,
            matched_ids=matched_ids,
        )

        if len(matched_ids) == 2 and _within_goal_tolerance(result, self.settings.tolerance):
            # Success means "robot may start the final coupling push". We send
            # zero delta on purpose so the robot does not apply another tiny
            # sideways correction right before insertion.
            return VisionResult(
                reached_goal=1,
                active_vision=1,
                mode="SUCCESS",
                reason="two markers are within goal tolerance; motion delta is intentionally zero",
                detected_ids=detected_ids,
                matched_ids=matched_ids,
            )

        result = _clamp_to_motion_limits(result, self.settings.limits)
        return result


def _clamp_to_motion_limits(result: VisionResult, limits: MotionLimits) -> VisionResult:
    """Clamp each command axis to the robot's per-request motion limit.

    Example:
    if dx is 110 mm and the robot can move 100 mm per request, send 100 mm.
    The next robot request will compute the remaining residual again.
    """
    clamped_values = {
        "dx_mm": _clamp(result.dx_mm, limits.max_xyz_mm),
        "dy_mm": _clamp(result.dy_mm, limits.max_xyz_mm),
        "dz_mm": _clamp(result.dz_mm, limits.max_xyz_mm),
        "rx_deg": _clamp(result.rx_deg, limits.max_rpy_deg),
        "ry_deg": _clamp(result.ry_deg, limits.max_rpy_deg),
        "rz_deg": _clamp(result.rz_deg, limits.max_rpy_deg),
    }
    was_clamped = any(
        getattr(result, field_name) != clamped_value
        for field_name, clamped_value in clamped_values.items()
    )
    if not was_clamped:
        return result

    return VisionResult(
        reached_goal=0,
        active_vision=1,
        dx_mm=clamped_values["dx_mm"],
        dy_mm=clamped_values["dy_mm"],
        dz_mm=clamped_values["dz_mm"],
        rx_deg=clamped_values["rx_deg"],
        ry_deg=clamped_values["ry_deg"],
        rz_deg=clamped_values["rz_deg"],
        check_valve=result.check_valve,
        mode=f"{result.mode}_CLAMPED",
        reason=(
            "delta exceeded one-step robot limit, so command was clamped "
            "toward the goal"
        ),
        detected_ids=result.detected_ids,
        matched_ids=result.matched_ids,
    )


def _clamp(value: float, abs_limit: float) -> float:
    """Clamp value into [-abs_limit, +abs_limit] while preserving sign."""
    return round(max(-abs_limit, min(abs_limit, value)), 2)


def _within_goal_tolerance(result: VisionResult, tolerance: GoalTolerance) -> bool:
    """Check the final success tolerance: 1 mm and 0.20 deg by default."""
    return (
        abs(result.dx_mm) <= tolerance.xyz_mm
        and abs(result.dy_mm) <= tolerance.xyz_mm
        and abs(result.dz_mm) <= tolerance.xyz_mm
        and abs(result.rx_deg) <= tolerance.rpy_deg
        and abs(result.ry_deg) <= tolerance.rpy_deg
        and abs(result.rz_deg) <= tolerance.rpy_deg
    )
