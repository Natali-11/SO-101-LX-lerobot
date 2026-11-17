"""Конфигурация leader-руки на магнитных энкодерах AS5600."""

from dataclasses import dataclass, field
from pathlib import Path

from lerobot.teleoperators import TeleoperatorConfig


def _default_channels() -> dict[str, int]:
    # Сустав -> канал мультиплексора TCA9548A (= номер числа в строке от ESP32).
    # Порядок как у follower и оригинальной SO-101.
    return {
        "shoulder_pan": 0,
        "shoulder_lift": 1,
        "elbow_flex": 2,
        "wrist_flex": 3,
        "wrist_roll": 4,
        "gripper": 5,
    }


@TeleoperatorConfig.register_subclass("so101_encoder_leader")
@dataclass
class SO101EncoderLeaderConfig(TeleoperatorConfig):
    # Порт ESP32 leader-руки, в Windows вида "COM5".
    port: str

    channels: dict[str, int] = field(default_factory=_default_channels)

    # Follower нужен только для калибровки leader: leader отдаёт углы сразу
    # в единицах follower, и связь между ними измеряется на обеих руках сразу.
    follower_port: str | None = None
    follower_id: str | None = None
    follower_calibration_dir: Path | None = None

    baudrate: int = 115200
    read_timeout_s: float = 0.05
    # ESP32 перезагружается при открытии порта; столько ждать, пока он начнёт слать данные.
    startup_wait_s: float = 1.5
    # Сколько ждать первой полной строки данных при подключении.
    first_data_timeout_s: float = 5.0
