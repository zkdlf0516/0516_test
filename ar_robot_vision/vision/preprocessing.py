from __future__ import annotations

import numpy as np

from ..core.config import PreprocessConfig


def preprocess_for_marker_detection(frame_bgr: np.ndarray, config: PreprocessConfig) -> np.ndarray:
    """Return a grayscale image for marker detection.

    The default path is intentionally plain grayscale. Steel-process images can be
    harsh, so CLAHE/sharpen/adaptive threshold are config switches for trials.
    """
    import cv2

    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

    if config.use_clahe:
        tile = max(2, int(config.clahe_tile_grid_size))
        clahe = cv2.createCLAHE(
            clipLimit=float(config.clahe_clip_limit),
            tileGridSize=(tile, tile),
        )
        gray = clahe.apply(gray)

    if config.sharpen:
        kernel = np.array([[0, -1, 0], [-1, 5, -1], [0, -1, 0]], dtype=np.float32)
        gray = cv2.filter2D(gray, -1, kernel)

    if config.adaptive_threshold:
        gray = cv2.adaptiveThreshold(
            gray,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY,
            21,
            3,
        )

    return gray
