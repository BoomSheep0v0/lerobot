from ..so_leader import SO101Leader
from .config_kinova_gen3_so101_leader import KinovaGen3So101LeaderConfig


class KinovaGen3So101Leader(SO101Leader):
    config_class = KinovaGen3So101LeaderConfig
    name = "kinova_gen3_so101_leader"

    @property
    def action_features(self) -> dict[str, type]:
        return {**{f"joint_id_{i}.pos": float for i in range(7)}, "gripper.pos": float}

    def get_action(self) -> dict[str, float]:
        leader = super().get_action()
        return {
            "joint_id_0.pos": leader["shoulder_pan.pos"],
            "joint_id_1.pos": leader["shoulder_lift.pos"] + 20.0,
            "joint_id_2.pos": 180.0,
            "joint_id_3.pos": -leader["elbow_flex.pos"] - 90.0,
            "joint_id_4.pos": 0.0,
            "joint_id_5.pos": 20.0 - leader["wrist_flex.pos"],
            "joint_id_6.pos": leader["wrist_roll.pos"],
            "gripper.pos": (100.0 - leader["gripper.pos"]) * 0.01,
        }

    def send_feedback(self, feedback: dict[str, float]) -> None:
        # Gen3 observations are not SO-101 motor goals.
        pass
