from dataclasses import dataclass

from ..config import TeleoperatorConfig
from ..so_leader import SO101LeaderConfig


@TeleoperatorConfig.register_subclass("kinova_gen3_so101_leader")
@dataclass
class KinovaGen3So101LeaderConfig(SO101LeaderConfig):
    def __post_init__(self) -> None:
        if not self.use_degrees:
            raise ValueError("Gen3 SO-101 mapping requires use_degrees=true")
