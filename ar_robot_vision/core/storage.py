from __future__ import annotations

import json
import sqlite3
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np

from .transforms import matrix_from_jsonable, matrix_to_jsonable
from .types import CameraCalibration, GoalProfile, HandEyeCalibration


class VisionStore:
    """Small SQLite-backed store for calibration and marker goal profiles.

    Beginner note:
    this class hides SQL from the rest of the program. Most code calls methods
    like save_goal_profile() or get_camera_calibration() and never writes SQL.
    """

    def __init__(self, db_path: str | Path):
        # SQLite is just one local file. No server setup is needed.
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self.connection = sqlite3.connect(self.db_path)
        self.connection.row_factory = sqlite3.Row
        self.init_schema()

    def close(self) -> None:
        self.connection.close()

    def init_schema(self) -> None:
        """Create tables if they do not exist yet."""
        self.connection.executescript(
            """
            CREATE TABLE IF NOT EXISTS camera_calibrations (
                id TEXT PRIMARY KEY,
                camera_matrix_json TEXT NOT NULL,
                dist_coeffs_json TEXT NOT NULL,
                image_size_json TEXT,
                rms_error REAL,
                metadata_json TEXT NOT NULL,
                created_at TEXT NOT NULL
            );

            CREATE TABLE IF NOT EXISTS hand_eye_calibrations (
                id TEXT PRIMARY KEY,
                T_tcp_camera_json TEXT NOT NULL,
                method TEXT NOT NULL,
                metadata_json TEXT NOT NULL,
                created_at TEXT NOT NULL
            );

            CREATE TABLE IF NOT EXISTS marker_profiles (
                name TEXT PRIMARY KEY,
                marker_ids_json TEXT NOT NULL,
                marker_family TEXT NOT NULL,
                marker_size_m REAL NOT NULL,
                goal_poses_json TEXT NOT NULL,
                camera_calibration_id TEXT,
                hand_eye_calibration_id TEXT,
                metadata_json TEXT NOT NULL,
                created_at TEXT NOT NULL,
                updated_at TEXT NOT NULL
            );
            """
        )
        self.connection.commit()

    def save_camera_calibration(self, calibration: CameraCalibration) -> None:
        """Insert or replace camera_matrix/dist_coeffs by calibration ID."""
        self.connection.execute(
            """
            INSERT INTO camera_calibrations (
                id, camera_matrix_json, dist_coeffs_json, image_size_json,
                rms_error, metadata_json, created_at
            )
            VALUES (?, ?, ?, ?, ?, ?, ?)
            ON CONFLICT(id) DO UPDATE SET
                camera_matrix_json=excluded.camera_matrix_json,
                dist_coeffs_json=excluded.dist_coeffs_json,
                image_size_json=excluded.image_size_json,
                rms_error=excluded.rms_error,
                metadata_json=excluded.metadata_json,
                created_at=excluded.created_at
            """,
            (
                calibration.calibration_id,
                json.dumps(np.asarray(calibration.camera_matrix, dtype=float).tolist()),
                json.dumps(np.asarray(calibration.dist_coeffs, dtype=float).reshape(-1).tolist()),
                json.dumps(list(calibration.image_size) if calibration.image_size else None),
                calibration.rms_error,
                json.dumps(calibration.metadata, ensure_ascii=False),
                calibration.created_at,
            ),
        )
        self.connection.commit()

    def get_camera_calibration(self, calibration_id: str) -> CameraCalibration:
        """Load one camera calibration from SQLite."""
        row = self.connection.execute(
            "SELECT * FROM camera_calibrations WHERE id = ?",
            (calibration_id,),
        ).fetchone()
        if row is None:
            raise KeyError(f"camera calibration not found: {calibration_id}")
        image_size_payload = json.loads(row["image_size_json"]) if row["image_size_json"] else None
        return CameraCalibration(
            calibration_id=row["id"],
            camera_matrix=np.asarray(json.loads(row["camera_matrix_json"]), dtype=float),
            dist_coeffs=np.asarray(json.loads(row["dist_coeffs_json"]), dtype=float),
            image_size=tuple(image_size_payload) if image_size_payload else None,
            rms_error=row["rms_error"],
            metadata=json.loads(row["metadata_json"]),
            created_at=row["created_at"],
        )

    def save_hand_eye_calibration(self, calibration: HandEyeCalibration) -> None:
        """Insert or replace T_tcp_camera by calibration ID."""
        self.connection.execute(
            """
            INSERT INTO hand_eye_calibrations (
                id, T_tcp_camera_json, method, metadata_json, created_at
            )
            VALUES (?, ?, ?, ?, ?)
            ON CONFLICT(id) DO UPDATE SET
                T_tcp_camera_json=excluded.T_tcp_camera_json,
                method=excluded.method,
                metadata_json=excluded.metadata_json,
                created_at=excluded.created_at
            """,
            (
                calibration.calibration_id,
                json.dumps(matrix_to_jsonable(calibration.T_tcp_camera)),
                calibration.method,
                json.dumps(calibration.metadata, ensure_ascii=False),
                calibration.created_at,
            ),
        )
        self.connection.commit()

    def get_hand_eye_calibration(self, calibration_id: str) -> HandEyeCalibration:
        """Load one hand-eye calibration from SQLite."""
        row = self.connection.execute(
            "SELECT * FROM hand_eye_calibrations WHERE id = ?",
            (calibration_id,),
        ).fetchone()
        if row is None:
            raise KeyError(f"hand-eye calibration not found: {calibration_id}")
        return HandEyeCalibration(
            calibration_id=row["id"],
            T_tcp_camera=matrix_from_jsonable(json.loads(row["T_tcp_camera_json"])),
            method=row["method"],
            metadata=json.loads(row["metadata_json"]),
            created_at=row["created_at"],
        )

    def save_goal_profile(self, profile: GoalProfile) -> None:
        """Insert or replace a marker pair goal profile."""
        now = datetime.now(timezone.utc).isoformat()
        profile.updated_at = now
        if not profile.created_at:
            profile.created_at = now
        self.connection.execute(
            """
            INSERT INTO marker_profiles (
                name, marker_ids_json, marker_family, marker_size_m, goal_poses_json,
                camera_calibration_id, hand_eye_calibration_id, metadata_json,
                created_at, updated_at
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            ON CONFLICT(name) DO UPDATE SET
                marker_ids_json=excluded.marker_ids_json,
                marker_family=excluded.marker_family,
                marker_size_m=excluded.marker_size_m,
                goal_poses_json=excluded.goal_poses_json,
                camera_calibration_id=excluded.camera_calibration_id,
                hand_eye_calibration_id=excluded.hand_eye_calibration_id,
                metadata_json=excluded.metadata_json,
                updated_at=excluded.updated_at
            """,
            (
                profile.name,
                json.dumps(list(profile.marker_ids)),
                profile.marker_family,
                profile.marker_size_m,
                json.dumps(
                    {
                        str(marker_id): matrix_to_jsonable(transform)
                        for marker_id, transform in profile.goal_poses.items()
                    }
                ),
                profile.camera_calibration_id,
                profile.hand_eye_calibration_id,
                json.dumps(profile.metadata, ensure_ascii=False),
                profile.created_at,
                profile.updated_at,
            ),
        )
        self.connection.commit()

    def get_goal_profile(self, name: str) -> GoalProfile:
        """Load one marker pair goal profile by name."""
        row = self.connection.execute(
            "SELECT * FROM marker_profiles WHERE name = ?",
            (name,),
        ).fetchone()
        if row is None:
            raise KeyError(f"goal profile not found: {name}")
        return GoalProfile(
            name=row["name"],
            marker_ids=tuple(int(value) for value in json.loads(row["marker_ids_json"])),
            marker_family=row["marker_family"],
            marker_size_m=float(row["marker_size_m"]),
            goal_poses={
                int(marker_id): matrix_from_jsonable(transform)
                for marker_id, transform in json.loads(row["goal_poses_json"]).items()
            },
            camera_calibration_id=row["camera_calibration_id"],
            hand_eye_calibration_id=row["hand_eye_calibration_id"],
            metadata=json.loads(row["metadata_json"]),
            created_at=row["created_at"],
            updated_at=row["updated_at"],
        )

    def list_goal_profiles(self) -> list[dict[str, Any]]:
        """Return a short list for `arv list-profiles`."""
        rows = self.connection.execute(
            """
            SELECT name, marker_ids_json, marker_family, marker_size_m,
                   camera_calibration_id, hand_eye_calibration_id, updated_at
            FROM marker_profiles
            ORDER BY name
            """
        ).fetchall()
        return [
            {
                "name": row["name"],
                "marker_ids": json.loads(row["marker_ids_json"]),
                "marker_family": row["marker_family"],
                "marker_size_m": row["marker_size_m"],
                "camera_calibration_id": row["camera_calibration_id"],
                "hand_eye_calibration_id": row["hand_eye_calibration_id"],
                "updated_at": row["updated_at"],
            }
            for row in rows
        ]

    def find_profile_for_detected_ids(self, detected_ids: list[int]) -> GoalProfile | None:
        """Choose the saved profile that best matches currently detected IDs."""
        detected = set(int(value) for value in detected_ids)
        best: tuple[int, GoalProfile] | None = None
        for item in self.list_goal_profiles():
            profile = self.get_goal_profile(item["name"])
            overlap = len(detected.intersection(profile.marker_ids))
            if overlap == 0:
                continue
            if best is None or overlap > best[0]:
                best = (overlap, profile)
        return best[1] if best else None
