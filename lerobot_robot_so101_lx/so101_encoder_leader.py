"""Leader-рука на магнитных энкодерах AS5600 для follower SO101LXFollower.

Железо и прошивка ESP32 — из проекта open-source-leader-arm
(https://github.com/Matheshwaranpitchai/open-source-leader-arm, лицензия Apache 2.0);
у нас копия прошивки с другими выводами I2C, формат данных тот же. После строк диагностики,
начинающихся с '#', она 100 раз в секунду шлёт строку из чисел через запятую:
сырой угол каждого энкодера 0–4095 (4096 на оборот) или -1, если канал не читается.

Чем отличается от плагина encoder_leader из того проекта: тот отдаёт суставы
в условных единицах −100…100, пересчитанных по пределам модели MuJoCo, а наш
follower ждёт градусы от середины своего хода. Здесь leader отдаёт действия сразу
в единицах follower (градусы, захват — проценты). Связь измеряется калибровкой
по двум одинаковым позам обеих рук и хранится в файле, так что калибровать leader
нужно один раз, а не при каждом запуске.
"""

import json
import logging
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import serial

from lerobot.lerobot_types import RobotAction
from lerobot.teleoperators import Teleoperator
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_so101_encoder_leader import SO101EncoderLeaderConfig
from .config_so101_lx_follower import SO101LXFollowerConfig
from .so101_lx_follower import GRIPPER, SO101LXFollower

logger = logging.getLogger(__name__)

COUNTS_PER_REV = 4096
DEG_PER_COUNT = 360.0 / COUNTS_PER_REV
# Минимальный поворот сустава между позами калибровки, градусы (для захвата — его рукоятки).
MIN_MOVE_DEG = 20.0
# Минимальное изменение захвата follower между позами, проценты.
MIN_GRIPPER_MOVE = 20.0
# Допустимое расхождение поворотов leader и follower между позами, градусы.
MAX_MISMATCH_DEG = 15.0
# Через сколько секунд без данных от ESP32 предупреждать.
STALE_WARN_S = 1.0


def _wrap(delta: int) -> int:
    """Разность углов энкодера в пределах полуоборота: −2048…2047."""
    return (delta + COUNTS_PER_REV // 2) % COUNTS_PER_REV - COUNTS_PER_REV // 2


@dataclass
class JointMapping:
    """value_follower = offset + scale * (угол leader от ref_raw, градусы)."""

    channel: int
    ref_raw: int
    offset: float
    scale: float


class SO101EncoderLeader(Teleoperator):
    config_class = SO101EncoderLeaderConfig
    name = "so101_encoder_leader"

    def __init__(self, config: SO101EncoderLeaderConfig):
        super().__init__(config)
        self.config = config
        self._ser: serial.Serial | None = None
        self._buf = b""
        self._last_raw: dict[str, int] = {}
        self._total: dict[str, int] = {}  # отклонение от ref_raw в отсчётах, без скачков через 0/4095
        self._last_data_time = 0.0
        self._last_stale_warning = 0.0

    # ------------------------------------------------------------ описание

    @property
    def action_features(self) -> dict[str, type]:
        return {f"{joint}.pos": float for joint in self.config.channels}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    # --------------------------------------------------------- подключение

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self._ser = serial.Serial(self.config.port, self.config.baudrate, timeout=self.config.read_timeout_s)
        try:
            time.sleep(self.config.startup_wait_s)
            self._ser.reset_input_buffer()
            self._buf = b""
            self._wait_first_data()
            if not self.is_calibrated and calibrate:
                self.calibrate()
        except BaseException:
            self._close()
            raise
        self._reset_tracking()
        logger.info(f"{self} connected on {self.config.port}.")

    def configure(self) -> None:
        pass

    @check_if_not_connected
    def disconnect(self) -> None:
        self._close()
        logger.info(f"{self} disconnected.")

    def _close(self) -> None:
        if self._ser is not None:
            self._ser.close()
        self._ser = None

    # ------------------------------------------------------- чтение ESP32

    def _poll(self) -> list[int] | None:
        """Самая свежая полная строка данных из порта или None, если новой нет."""
        self._buf += self._ser.read(self._ser.in_waiting or 1)
        if b"\n" not in self._buf:
            return None
        *lines, self._buf = self._buf.split(b"\n")
        need = max(self.config.channels.values()) + 1
        for line in reversed(lines):
            line = line.strip()
            if not line or line.startswith(b"#"):
                continue
            try:
                counts = [int(x) for x in line.split(b",")]
            except ValueError:
                continue
            if len(counts) >= need:
                return counts
        return None

    def _wait_first_data(self) -> list[int]:
        """Дождаться строки, где читаются все нужные каналы, с понятной ошибкой, если её нет."""
        deadline = time.monotonic() + self.config.first_data_timeout_s
        last = None
        while time.monotonic() < deadline:
            counts = self._poll()
            if counts is not None:
                last = counts
                bad = [j for j, ch in self.config.channels.items() if counts[ch] < 0]
                if not bad:
                    self._last_data_time = time.monotonic()
                    return counts
        if last is None:
            raise ConnectionError(
                f"От ESP32 на {self.config.port} не приходят данные. Проверьте порт и прошивку "
                "(в мониторе порта Arduino IDE на 115200 должны идти строки из 6 чисел)."
            )
        bad = {j: self.config.channels[j] for j, ch in self.config.channels.items() if last[ch] < 0}
        raise ConnectionError(
            f"Не читаются энкодеры (сустав: канал): {bad}. Проверьте провода и магниты этих каналов; "
            "диагностику печатает прошивка при старте в мониторе порта."
        )

    def _read_fresh(self) -> dict[str, int]:
        """Свежие сырые углы всех суставов (ждёт новую полную строку)."""
        counts = self._wait_first_data()
        return {joint: counts[ch] for joint, ch in self.config.channels.items()}

    def _measure_move(self, start: dict[str, int], prompt: str) -> tuple[dict[str, int], dict[str, int]]:
        """Ждать ENTER и всё это время следить за энкодерами.

        Возвращает сырые углы в конце и поворот каждого сустава от `start` в отсчётах.
        По двум снимкам нельзя понять, повернулся сустав на 190° вперёд или на 170° назад,
        поэтому поворот складывается из мелких шагов, пока оператор двигает руку.
        """
        channels = self.config.channels
        last, moved = dict(start), dict.fromkeys(start, 0)
        stop = threading.Event()

        def track() -> None:
            while not stop.is_set():
                counts = self._poll()
                if counts is None:
                    continue
                for joint, ch in channels.items():
                    if counts[ch] >= 0:
                        moved[joint] += _wrap(counts[ch] - last[joint])
                        last[joint] = counts[ch]

        tracker = threading.Thread(target=track, daemon=True)
        tracker.start()
        try:
            input(prompt)
        finally:
            stop.set()
            tracker.join()
        end = self._read_fresh()
        for joint, raw in end.items():
            moved[joint] += _wrap(raw - last[joint])
        return end, moved

    def _reset_tracking(self) -> None:
        self._last_raw = {}
        self._total = {}

    def _update(self, counts: list[int]) -> None:
        for joint, cal in self.calibration.items():
            raw = counts[cal.channel]
            if raw < 0:
                continue  # канал временно не читается — держим прошлое значение
            if joint not in self._last_raw:
                # Первое чтение: отклонение от опорной позы в пределах полуоборота.
                self._total[joint] = _wrap(raw - cal.ref_raw)
            else:
                self._total[joint] += _wrap(raw - self._last_raw[joint])
            self._last_raw[joint] = raw

    # ---------------------------------------------------------- калибровка

    @property
    def is_calibrated(self) -> bool:
        return set(self.calibration) == set(self.config.channels) and all(
            self.calibration[j].channel == ch for j, ch in self.config.channels.items()
        )

    def _load_calibration(self, fpath: Path | None = None) -> None:
        fpath = self.calibration_fpath if fpath is None else fpath
        with open(fpath, encoding="utf-8") as f:
            data = json.load(f)
        self.calibration = {joint: JointMapping(**values) for joint, values in data.items()}

    def _save_calibration(self, fpath: Path | None = None) -> None:
        fpath = self.calibration_fpath if fpath is None else fpath
        with open(fpath, "w", encoding="utf-8") as f:
            json.dump({joint: asdict(m) for joint, m in self.calibration.items()}, f, indent=4)

    @check_if_not_connected
    def calibrate(self) -> None:
        if self.is_calibrated:
            answer = input(
                f"Найден файл калибровки leader для id '{self.id}'. ENTER — оставить его, "
                "'c' и ENTER — калибровать заново: "
            )
            if answer.strip().lower() != "c":
                return

        cfg = self.config
        if not cfg.follower_port or not cfg.follower_id:
            raise RuntimeError(
                "Для калибровки leader нужен follower: укажите --teleop.follower_port=COMx "
                "и --teleop.follower_id=<id калибровки follower>."
            )
        follower = SO101LXFollower(
            SO101LXFollowerConfig(
                port=cfg.follower_port, id=cfg.follower_id, calibration_dir=cfg.follower_calibration_dir
            )
        )
        if not follower.is_calibrated:
            raise RuntimeError(
                f"Follower '{cfg.follower_id}' не откалиброван. Сначала: lerobot-calibrate "
                f"--robot.type=so101_lx_follower --robot.port={cfg.follower_port} --robot.id={cfg.follower_id}"
            )
        missing = [j for j in cfg.channels if f"{j}.pos" not in follower.action_features]
        if missing:
            raise RuntimeError(f"У follower нет суставов {missing}: наборы суставов leader и follower должны совпадать.")

        print(f"\nКалибровка {self}: обе руки ставятся в две одинаковые позы.")
        input("Придержите follower и нажмите ENTER — его моторы будут отпущены...")
        follower.connect(calibrate=False)
        try:
            follower.bus.disable_torque()
            input(
                "\nПоза 1. Поставьте ОБЕ руки в одинаковую позу: сложенную позу отдыха\n"
                "(leader — в держатель), захват закрыт. Нажмите ENTER..."
            )
            leader_1, follower_1 = self._read_fresh(), follower.get_observation()
            _, moved = self._measure_move(
                leader_1,
                "\nПоза 2. Переведите ОБЕ руки в другую одинаковую позу: каждый сустав повернуть\n"
                "на 30–90° в одну и ту же сторону у обеих рук (плечо приподнять, локоть разогнуть,\n"
                "кисть наклонить и повернуть), захват полностью открыть. Нажмите ENTER...",
            )
            follower_2 = follower.get_observation()
        finally:
            follower.disconnect()

        calibration, problems, mismatches = {}, [], {}
        for joint, ch in cfg.channels.items():
            d_leader = moved[joint] * DEG_PER_COUNT
            f1, f2 = follower_1[f"{joint}.pos"], follower_2[f"{joint}.pos"]
            d_follower = f2 - f1
            min_follower = MIN_GRIPPER_MOVE if joint == GRIPPER else MIN_MOVE_DEG
            if abs(d_leader) < MIN_MOVE_DEG or abs(d_follower) < min_follower:
                problems.append(f"{joint}: leader {d_leader:+.0f}°, follower {d_follower:+.0f}")
                continue
            if joint == GRIPPER:
                # Рукоятка leader и захват follower устроены по-разному: линейная связь по двум точкам.
                scale = d_follower / d_leader
                offset = f1
            else:
                # Суставы рук одинаковые: поворот на градус = поворот на градус, ищем только направление.
                scale = 1.0 if d_follower * d_leader > 0 else -1.0
                mismatches[joint] = d_follower - scale * d_leader
                offset = (f1 + (f2 - scale * d_leader)) / 2
            # Опорная точка — посередине между позами: при запуске телеуправления положение
            # leader считается от неё в пределах полуоборота, так запас в обе стороны больше.
            half = moved[joint] // 2
            ref_raw = (leader_1[joint] + half) % COUNTS_PER_REV
            offset += scale * half * DEG_PER_COUNT
            calibration[joint] = JointMapping(channel=ch, ref_raw=ref_raw, offset=offset, scale=scale)

        if problems:
            raise RuntimeError(
                "Между позами почти не двигались (нужно ≥20° у leader и follower, у захвата ≥20 %):\n  "
                + "\n  ".join(problems)
                + "\nКалибровка не сохранена, запустите её ещё раз."
            )

        self.calibration = calibration
        self._save_calibration()
        self._reset_tracking()

        print(f"\n{'сустав':<15}{'канал':>6}{'связь':>16}{'расхождение, °':>16}")
        for joint, m in calibration.items():
            link = f"{m.scale:+.2f} %/°" if joint == GRIPPER else ("прямая" if m.scale > 0 else "обратная")
            mismatch = f"{mismatches[joint]:+.1f}" if joint in mismatches else "—"
            print(f"{joint:<15}{m.channel:>6}{link:>16}{mismatch:>16}")
        bad = {j: v for j, v in mismatches.items() if abs(v) > MAX_MISMATCH_DEG}
        if bad:
            print(
                f"\nВНИМАНИЕ: у {list(bad)} поворот leader и follower между позами разошёлся больше чем на "
                f"{MAX_MISMATCH_DEG:.0f}°. Скорее всего, позы рук не совпадали — откалибруйте ещё раз."
            )
        print("Калибровка leader сохранена в", self.calibration_fpath)

    # -------------------------------------------------------------- работа

    @check_if_not_connected
    def get_action(self) -> RobotAction:
        if not self.is_calibrated:
            raise RuntimeError(f"{self} не откалиброван. Запустите lerobot-calibrate для leader.")
        counts = self._poll()
        now = time.monotonic()
        if counts is not None:
            self._update(counts)
            self._last_data_time = now
        elif now - self._last_data_time > STALE_WARN_S and now - self._last_stale_warning > STALE_WARN_S:
            self._last_stale_warning = now
            logger.warning(f"{self}: нет данных от ESP32 {now - self._last_data_time:.1f} с — follower стоит.")
        if len(self._total) < len(self.calibration):
            # Данных ещё нет: дождаться первой строки, чтобы не отдать пустое действие.
            self._update(self._wait_first_data())

        action: RobotAction = {}
        for joint, m in self.calibration.items():
            value = m.offset + m.scale * self._total[joint] * DEG_PER_COUNT
            if joint == GRIPPER:
                value = min(100.0, max(0.0, value))
            action[f"{joint}.pos"] = value
        return action

    def send_feedback(self, feedback: dict) -> None:
        pass
