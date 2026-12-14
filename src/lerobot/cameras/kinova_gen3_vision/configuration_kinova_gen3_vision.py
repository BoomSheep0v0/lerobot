from dataclasses import dataclass

from ..configs import CameraConfig, Cv2Rotation
from ..opencv import OpenCVCameraConfig


@CameraConfig.register_subclass("kinova_gen3_vision")
@dataclass
class KinovaGen3VisionCameraConfig(OpenCVCameraConfig):
    # Keep URLs as strings. pathlib normalizes rtsp:// to rtsp:/.
    index_or_path: str = "rtsp://192.168.1.10/color"  # type: ignore[assignment]
    width: int = 640
    height: int = 480
    fps: int = 30
    warmup_s: int = 2

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.fps not in (6, 15, 30):
            raise ValueError("Gen3 vision requires 6, 15 or 30 FPS")
        size = (self.width, self.height)
        if self.rotation in (Cv2Rotation.ROTATE_90, Cv2Rotation.ROTATE_270):
            size = size[::-1]
        if size not in ((320, 240), (424, 240), (480, 270), (640, 480), (1280, 720), (1920, 1080)):
            raise ValueError(f"Unsupported Gen3 sensor resolution: {size}")
