import math
from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.cameras.kinova_gen3_vision import KinovaGen3VisionCameraConfig
from lerobot.cameras.opencv import OpenCVCameraConfig

from ..config import RobotConfig


@RobotConfig.register_subclass("kinova_gen3")
@dataclass
class KinovaGen3Config(RobotConfig):
    id: str | None = "kinova_gen3"
    ip: str = "192.168.1.10"
    port: int = 10000
    kinova_user: str = "admin"
    kinova_pwd: str | None = field(default=None, repr=False)
    session_inactivity_timeout: int = 10000
    connection_inactivity_timeout: int = 2000
    action_timeout_duration: float = 20.0
    no_op: bool = False
    home_on_connect: bool = False
    speed: float = 20.0
    max_speed_deg_s: float | None = None
    command_timeout_s: float | None = None
    tracker_rate_hz: float = 50.0
    kp_deg_per_deg: float = 1.5
    deadband_deg: float = 0.5
    gripper_rate_hz: float = 20.0
    gripper_kp_per_unit: float = 0.15
    gripper_deadband: float = 0.01
    gripper_max_speed: float = 0.75
    cameras: dict[str, CameraConfig] = field(
        default_factory=lambda: {
            "wrist": KinovaGen3VisionCameraConfig(),
            "top": OpenCVCameraConfig(index_or_path=0, width=640, height=480, fps=30),
        }
    )

    def __post_init__(self) -> None:
        super().__post_init__()
        for camera in self.cameras.values():
            if (
                isinstance(camera, KinovaGen3VisionCameraConfig)
                and camera.index_or_path == "rtsp://192.168.1.10/color"
            ):
                camera.index_or_path = f"rtsp://{self.ip}/color"
        for name in (
            "command_timeout_s",
            "tracker_rate_hz",
            "gripper_rate_hz",
            "speed",
            "max_speed_deg_s",
            "action_timeout_duration",
            "session_inactivity_timeout",
            "connection_inactivity_timeout",
            "gripper_max_speed",
            "kp_deg_per_deg",
            "gripper_kp_per_unit",
        ):
            value = getattr(self, name)
            if value is not None and (not math.isfinite(value) or value <= 0):
                raise ValueError(f"{name} must be finite and positive")
        if (
            self.gripper_max_speed > 1
            or not 0 <= self.gripper_deadband <= 1
            or not 0 <= self.deadband_deg <= 180
        ):
            raise ValueError("Invalid gripper limit or controller deadband")
