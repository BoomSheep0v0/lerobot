import os
from threading import Lock

import cv2

from ..opencv import OpenCVCamera
from .configuration_kinova_gen3_vision import KinovaGen3VisionCameraConfig

_capture_lock = Lock()
_OPTIONS = "OPENCV_FFMPEG_CAPTURE_OPTIONS"


class KinovaGen3VisionCamera(OpenCVCamera):
    """The robot configures the sensor over Kortex before opening the RTSP stream."""

    def __init__(self, config: KinovaGen3VisionCameraConfig) -> None:
        super().__init__(config)
        self.backend = cv2.CAP_FFMPEG

    def connect(self, warmup: bool = True) -> None:
        with _capture_lock:
            previous = os.environ.get(_OPTIONS)
            os.environ.setdefault(
                _OPTIONS, "rtsp_transport;tcp|buffer_size;102400|fflags;nobuffer|flags;low_delay"
            )
            try:
                super().connect(warmup=warmup)
            finally:
                if previous is None:
                    os.environ.pop(_OPTIONS, None)

    def _configure_capture_settings(self) -> None:
        # RTSP properties are read-only. The stream can report a variable frame rate.
        if self.videocapture is None:
            raise ConnectionError("Missing Gen3 RTSP capture")
        size = (
            round(self.videocapture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            round(self.videocapture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        )
        if size != (self.capture_width, self.capture_height):
            raise RuntimeError(f"Unexpected Gen3 RTSP resolution {size}")
