from typing import Any

from lerobot.utils.decorators import check_if_not_connected

from ..teleoperator import Teleoperator
from .config_kinova_gen3_teleop_no_op import KinovaGen3TeleopNoOpConfig


class KinovaGen3TeleopNoOp(Teleoperator):
    """Produces real zero-position targets. Use robot.no_op to inhibit motion."""

    config_class = KinovaGen3TeleopNoOpConfig
    name = "kinova_gen3_teleop_no_op"

    def __init__(self, config: KinovaGen3TeleopNoOpConfig) -> None:
        super().__init__(config)
        self.config = config
        self._is_connected = False

    @property
    def action_features(self) -> dict[str, type]:
        return {**{f"joint_id_{i}.pos": float for i in range(7)}, "gripper.pos": float}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._is_connected

    @property
    def is_calibrated(self) -> bool:
        return True

    def connect(self, calibrate: bool = True) -> None:
        self._is_connected = True

    def configure(self) -> None:
        pass

    def calibrate(self) -> None:
        pass

    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        return dict.fromkeys(self.action_features, 0.0)

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        pass

    def disconnect(self) -> None:
        self._is_connected = False
