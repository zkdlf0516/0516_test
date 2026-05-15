from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..core.config import CameraSourceConfig


class FrameSource:
    """Common interface for USB, RTSP, and image-file inputs."""

    def read(self) -> np.ndarray:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def info(self) -> dict[str, object]:
        """Return source information when available."""
        return {}


@dataclass
class VideoCaptureSource(FrameSource):
    """FrameSource backed by cv2.VideoCapture."""

    capture: object
    warmup_frames: int = 0
    requested: dict[str, object] | None = None

    def read(self) -> np.ndarray:
        import cv2

        # Some cameras return old buffered frames right after opening. Warmup
        # reads help us use the latest frame.
        for _ in range(max(0, self.warmup_frames)):
            self.capture.read()
        ok, frame = self.capture.read()
        if not ok or frame is None:
            raise RuntimeError("failed to read frame from camera source")
        if frame.ndim != 3:
            frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        return frame

    def close(self) -> None:
        self.capture.release()

    def info(self) -> dict[str, object]:
        """Read actual camera properties through cv2.CAP_PROP_*.

        These values are useful because `capture.set(...)` is a request. A real
        camera can accept a different resolution/FPS from the one we asked for.
        """
        import cv2

        fourcc_int = int(self.capture.get(cv2.CAP_PROP_FOURCC))
        fourcc = "".join(chr((fourcc_int >> 8 * i) & 0xFF) for i in range(4))
        return {
            "requested": self.requested or {},
            "actual_width": int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            "actual_height": int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            "actual_fps": float(self.capture.get(cv2.CAP_PROP_FPS)),
            "actual_fourcc": fourcc.strip(),
            "backend": self.capture.getBackendName() if hasattr(self.capture, "getBackendName") else None,
        }


@dataclass
class ImageFileSource(FrameSource):
    """FrameSource for one still image.

    Useful when debugging marker detection without a real camera connected.
    """

    path: Path

    def read(self) -> np.ndarray:
        import cv2

        frame = cv2.imread(str(self.path), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError(f"failed to read image: {self.path}")
        return frame

    def info(self) -> dict[str, object]:
        return {"source": "image", "path": str(self.path)}


def open_frame_source(config: CameraSourceConfig) -> FrameSource:
    """Open the camera source described in config/local.yaml.

    All callers use the same read()/close() interface, so the rest of the
    program does not care whether input is USB, RTSP, or a PNG file.
    """
    import cv2

    source = config.source.lower()
    if source == "image":
        if not config.image_path:
            raise ValueError("camera.image_path is required when source=image")
        return ImageFileSource(Path(config.image_path))

    if source == "usb":
        capture = cv2.VideoCapture(int(config.usb_index))
    elif source == "rtsp":
        if not config.rtsp_url:
            raise ValueError("camera.rtsp_url is required when source=rtsp")
        capture = cv2.VideoCapture(config.rtsp_url, cv2.CAP_FFMPEG)
    else:
        raise ValueError(f"unsupported camera source: {config.source}")

    requested = {
        "source": config.source,
        "width": config.width,
        "height": config.height,
        "fps": config.fps,
    }

    if config.width:
        # These are requests, not guarantees. Some cameras may choose the
        # closest supported resolution.
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, int(config.width))
    if config.height:
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, int(config.height))
    if config.fps:
        capture.set(cv2.CAP_PROP_FPS, float(config.fps))
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    if not capture.isOpened():
        raise RuntimeError(f"failed to open camera source: {config.source}")

    return VideoCaptureSource(capture=capture, warmup_frames=config.warmup_frames, requested=requested)
