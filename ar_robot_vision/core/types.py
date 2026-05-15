from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any

import numpy as np

from .transforms import matrix_from_jsonable, matrix_to_jsonable


# Dataclasses in this file are the vocabulary of the project.
# They keep function arguments readable: MarkerObservation is clearer than
# passing loose tuples like (id, matrix, error).


@dataclass
class MarkerObservation:
    """One detected marker and its pose in camera coordinates."""

    marker_id: int
    T_camera_marker: np.ndarray
    reprojection_error: float | None = None

    def to_json(self) -> dict[str, Any]:
        return {
            "marker_id": self.marker_id,
            "T_camera_marker": matrix_to_jsonable(self.T_camera_marker),
            "reprojection_error": self.reprojection_error,
        }

    @classmethod
    def from_json(cls, payload: dict[str, Any]) -> "MarkerObservation":
        return cls(
            marker_id=int(payload["marker_id"]),
            T_camera_marker=matrix_from_jsonable(payload["T_camera_marker"]),
            reprojection_error=payload.get("reprojection_error"),
        )


@dataclass
class MotionLimits:
    """Maximum one-step correction that vision is allowed to command."""

    max_xyz_mm: float = 100.0
    max_rpy_deg: float = 3.0


@dataclass
class GoalTolerance:
    """Final success tolerance before the robot starts the coupling push."""

    xyz_mm: float = 1.0
    rpy_deg: float = 0.20


@dataclass
class GoalProfile:
    """Taught goal observation for one marker pair.

    The profile stores each marker's individual goal pose. That is why one
    marker fallback can still work: marker 10 and marker 11 do not need to be
    treated as the same physical point.
    """

    name: str
    marker_ids: tuple[int, int]
    marker_family: str
    marker_size_m: float
    goal_poses: dict[int, np.ndarray]
    camera_calibration_id: str | None = None
    hand_eye_calibration_id: str | None = None
    metadata: dict[str, Any] = field(default_factory=dict)
    created_at: str = field(default_factory=lambda: datetime.now(timezone.utc).isoformat())
    updated_at: str = field(default_factory=lambda: datetime.now(timezone.utc).isoformat())

    def to_json(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "marker_ids": list(self.marker_ids),
            "marker_family": self.marker_family,
            "marker_size_m": self.marker_size_m,
            "goal_poses": {
                str(marker_id): matrix_to_jsonable(transform)
                for marker_id, transform in self.goal_poses.items()
            },
            "camera_calibration_id": self.camera_calibration_id,
            "hand_eye_calibration_id": self.hand_eye_calibration_id,
            "metadata": self.metadata,
            "created_at": self.created_at,
            "updated_at": self.updated_at,
        }

    @classmethod
    def from_json(cls, payload: dict[str, Any]) -> "GoalProfile":
        return cls(
            name=payload["name"],
            marker_ids=tuple(int(value) for value in payload["marker_ids"]),
            marker_family=payload["marker_family"],
            marker_size_m=float(payload["marker_size_m"]),
            goal_poses={
                int(marker_id): matrix_from_jsonable(transform)
                for marker_id, transform in payload["goal_poses"].items()
            },
            camera_calibration_id=payload.get("camera_calibration_id"),
            hand_eye_calibration_id=payload.get("hand_eye_calibration_id"),
            metadata=payload.get("metadata", {}),
            created_at=payload.get("created_at", datetime.now(timezone.utc).isoformat()),
            updated_at=payload.get("updated_at", datetime.now(timezone.utc).isoformat()),
        )


@dataclass
class CameraCalibration:
    """Saved camera intrinsic calibration."""

    calibration_id: str
    camera_matrix: np.ndarray
    dist_coeffs: np.ndarray
    image_size: tuple[int, int] | None = None
    rms_error: float | None = None
    metadata: dict[str, Any] = field(default_factory=dict)
    created_at: str = field(default_factory=lambda: datetime.now(timezone.utc).isoformat())


@dataclass
class HandEyeCalibration:
    """Saved eye-in-hand calibration, T_tcp_camera."""

    calibration_id: str
    T_tcp_camera: np.ndarray
    method: str = "TSAI"
    metadata: dict[str, Any] = field(default_factory=dict)
    created_at: str = field(default_factory=lambda: datetime.now(timezone.utc).isoformat())


@dataclass
class VisionResult:
    """One response to one robot/PLC request."""

    reached_goal: int
    active_vision: int
    dx_mm: float = 0.0
    dy_mm: float = 0.0
    dz_mm: float = 0.0
    rx_deg: float = 0.0
    ry_deg: float = 0.0
    rz_deg: float = 0.0
    check_valve: int = 0
    mode: str = "DEACTIVE"
    reason: str = ""
    detected_ids: list[int] = field(default_factory=list)
    matched_ids: list[int] = field(default_factory=list)

    def zero_motion_copy(self) -> "VisionResult":
        return VisionResult(
            reached_goal=self.reached_goal,
            active_vision=self.active_vision,
            check_valve=self.check_valve,
            mode=self.mode,
            reason=self.reason,
            detected_ids=self.detected_ids,
            matched_ids=self.matched_ids,
        )

    def to_plc_fields(self) -> dict[str, int]:
        """Scale values to PLC short fields. mm/deg are multiplied by 100."""
        return {
            "check_valve": int(self.check_valve),
            "reached_goal": int(self.reached_goal),
            "delta_x": int(round(self.dx_mm * 100.0)),
            "delta_y": int(round(self.dy_mm * 100.0)),
            "delta_z": int(round(self.dz_mm * 100.0)),
            "roll_rx": int(round(self.rx_deg * 100.0)),
            "pitch_ry": int(round(self.ry_deg * 100.0)),
            "yaw_rz": int(round(self.rz_deg * 100.0)),
            "active_vision": int(self.active_vision),
        }

    def to_json(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "reason": self.reason,
            "reached_goal": self.reached_goal,
            "active_vision": self.active_vision,
            "delta": {
                "dx_mm": self.dx_mm,
                "dy_mm": self.dy_mm,
                "dz_mm": self.dz_mm,
                "rx_deg": self.rx_deg,
                "ry_deg": self.ry_deg,
                "rz_deg": self.rz_deg,
            },
            "plc_fields": self.to_plc_fields(),
            "detected_ids": self.detected_ids,
            "matched_ids": self.matched_ids,
        }
