from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from .types import GoalTolerance, MotionLimits


# This file is the bridge between config/local.yaml and Python code.
# The user edits YAML. The program uses these dataclasses.


@dataclass
class CameraSourceConfig:
    """Camera input settings.

    source:
        usb  -> local webcam index
        rtsp -> network camera URL
        image -> one still image for debugging
    """

    source: str = "usb"  # usb, rtsp, image
    usb_index: int = 0
    rtsp_url: str = ""
    image_path: str = ""
    width: int | None = None
    height: int | None = None
    fps: float | None = None
    warmup_frames: int = 5


@dataclass
class MarkerConfig:
    """Marker detector settings shared by generation/detection/pose estimation."""

    family: str = "aruco"
    dictionary: str = "DICT_4X4_250"
    marker_size_m: float = 0.10


@dataclass
class CharucoConfig:
    """ChArUco board settings for camera/hand-eye calibration."""

    dictionary: str = "DICT_4X4_250"
    squares_x: int = 5
    squares_y: int = 7
    square_length_m: float = 0.04
    marker_length_m: float = 0.02


@dataclass
class PreprocessConfig:
    """Optional image preprocessing switches.

    Keep all false at first. Turn them on one by one only when real plant
    images are too dark, low contrast, or noisy.
    """

    use_clahe: bool = False
    clahe_clip_limit: float = 2.0
    clahe_tile_grid_size: int = 8
    sharpen: bool = False
    adaptive_threshold: bool = False


@dataclass
class RuntimeConfig:
    """IDs and thresholds used during teaching and compute-once."""

    profile_name: str | None = None
    camera_calibration_id: str = "default_camera"
    hand_eye_calibration_id: str = "default_hand_eye"
    teach_samples: int = 20
    compute_samples: int = 5
    max_marker_reprojection_error_px: float | None = None
    # Kept only so older local.yaml files still load. Pair marker disagreement
    # is no longer used for UNSTABLE decisions; two visible markers are fused
    # into one virtual pair pose instead.
    max_marker_delta_disagreement_mm: float = 5.0
    max_marker_delta_disagreement_deg: float = 1.0


@dataclass
class AppConfig:
    """Top-level application config loaded from YAML."""

    database_path: Path
    camera: CameraSourceConfig = field(default_factory=CameraSourceConfig)
    marker: MarkerConfig = field(default_factory=MarkerConfig)
    charuco: CharucoConfig = field(default_factory=CharucoConfig)
    preprocess: PreprocessConfig = field(default_factory=PreprocessConfig)
    runtime: RuntimeConfig = field(default_factory=RuntimeConfig)
    limits: MotionLimits = field(default_factory=MotionLimits)
    tolerance: GoalTolerance = field(default_factory=GoalTolerance)


def _resolve_path(config_path: Path, value: str | Path) -> Path:
    """Resolve paths relative to the YAML file location."""
    path = Path(value)
    if path.is_absolute():
        return path
    return (config_path.parent / path).resolve()


def _read_section(payload: dict[str, Any], key: str) -> dict[str, Any]:
    """Return one YAML section as a dict, with a friendly error if malformed."""
    value = payload.get(key, {})
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise ValueError(f"config section '{key}' must be a mapping")
    return value


def load_config(path: str | Path) -> AppConfig:
    """Load config YAML and return typed AppConfig.

    This function is called by every CLI command before doing real work.
    """
    config_path = Path(path).resolve()
    payload = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}

    database_path = _resolve_path(config_path, payload.get("database_path", "data/vision_profiles.sqlite"))

    camera_payload = _read_section(payload, "camera")
    marker_payload = _read_section(payload, "marker")
    charuco_payload = _read_section(payload, "charuco")
    preprocess_payload = _read_section(payload, "preprocess")
    runtime_payload = _read_section(payload, "runtime")
    limits_payload = _read_section(payload, "limits")
    tolerance_payload = _read_section(payload, "tolerance")

    camera = CameraSourceConfig(**camera_payload)
    if camera.image_path:
        camera.image_path = str(_resolve_path(config_path, camera.image_path))

    return AppConfig(
        database_path=database_path,
        camera=camera,
        marker=MarkerConfig(**marker_payload),
        charuco=CharucoConfig(**charuco_payload),
        preprocess=PreprocessConfig(**preprocess_payload),
        runtime=RuntimeConfig(**runtime_payload),
        limits=MotionLimits(**limits_payload),
        tolerance=GoalTolerance(**tolerance_payload),
    )
