"""Управление follower-рукой из программы с окном (scripts/arm_gui.py), без самого окна.

Вся работа с портом идёт в одном фоновом потоке: он ~20 раз в секунду читает положение
суставов и, если моторы держат, отправляет цели. Окно только задаёт цели и читает
состояние (`snapshot()`), поэтому не подвисает, пока идёт обмен с моторами.

Цели не отправляются моторам скачком: поток плавно ведёт «текущую команду» к цели
со скоростью `speed` (градусов в секунду; для захвата — процентов в секунду).
"""

from __future__ import annotations

import json
import logging
import queue
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from .config_so101_lx_follower import SO101LXFollowerConfig
from .lx_bus import DEGREES_PER_STEP
from .so101_lx_follower import GRIPPER, SO101LXFollower

logger = logging.getLogger(__name__)

LOOP_HZ = 20
# Сустав считается доехавшим, если отстаёт от цели не больше чем на столько градусов (%).
REACH_TOLERANCE = 3.0
# Столько ошибок обмена подряд — и программа отключается от руки.
MAX_ERRORS_IN_ROW = 15


def joint_limits(robot: SO101LXFollower) -> dict[str, tuple[float, float]]:
    """Пределы каждого сустава в единицах робота по калибровке."""
    limits = {}
    for motor, cal in robot.calibration.items():
        if motor == GRIPPER:
            limits[f"{motor}.pos"] = (0.0, 100.0)
        else:
            half = (cal.range_max - cal.range_min) / 2 * DEGREES_PER_STEP
            limits[f"{motor}.pos"] = (-half, half)
    return limits


@dataclass
class ArmState:
    """Что видит окно. Копия, её можно читать без блокировок."""

    connected: bool = False
    holding: bool = False  # моторы держат положение (команды идут)
    present: dict[str, float] = field(default_factory=dict)
    target: dict[str, float] = field(default_factory=dict)
    limits: dict[str, tuple[float, float]] = field(default_factory=dict)
    playing: str | None = None  # имя позы, к которой сейчас едем по программе
    loop_hz: float = 0.0
    error: str | None = None
    message: str | None = None
    health: dict[str, tuple[float | None, int | None]] = field(default_factory=dict)
    health_time: float = 0.0  # когда прочитаны health (time.monotonic), 0 — ещё не читали


class ArmController:
    def __init__(self, robot_factory=None):
        # robot_factory(port, robot_id) -> SO101LXFollower; заменяется в тестах.
        self._robot_factory = robot_factory or (
            lambda port, robot_id: SO101LXFollower(SO101LXFollowerConfig(port=port, id=robot_id))
        )
        self._lock = threading.Lock()
        self._state = ArmState()
        self._commands: queue.Queue = queue.Queue()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.speed = 40.0  # градусов (%) в секунду

    # ------------------------------------------------------------ для окна

    def snapshot(self) -> ArmState:
        with self._lock:
            s = self._state
            return ArmState(
                connected=s.connected,
                holding=s.holding,
                present=dict(s.present),
                target=dict(s.target),
                limits=dict(s.limits),
                playing=s.playing,
                loop_hz=s.loop_hz,
                error=s.error,
                message=s.message,
                health=dict(s.health),
                health_time=s.health_time,
            )

    @property
    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def connect(self, port: str, robot_id: str) -> None:
        """Запустить поток; подключение к руке идёт в нём, результат — в snapshot()."""
        if self.is_running:
            raise RuntimeError("Уже подключено.")
        self._stop.clear()
        self._commands = queue.Queue()
        with self._lock:
            self._state = ArmState(message=f"Подключение к {port}...")
        self._thread = threading.Thread(target=self._run, args=(port, robot_id), daemon=True)
        self._thread.start()

    def disconnect(self, timeout: float = 5.0) -> None:
        """Отключиться. Моторы будут отпущены — рука упадёт, если её не придержать."""
        if not self.is_running:
            return
        self._stop.set()
        self._thread.join(timeout)

    def set_target(self, key: str, value: float) -> None:
        """Новая цель для одного сустава. Если моторы не держали — сначала включится удержание."""
        self._commands.put(("target", {key: value}))

    def go_to(self, pose: dict[str, float]) -> None:
        self._commands.put(("target", dict(pose)))

    def hold(self) -> None:
        """Держать текущее положение (и остановить проигрывание поз)."""
        self._commands.put(("hold", None))

    def release(self) -> None:
        """Отпустить моторы: руку можно двигать руками. Без поддержки она упадёт."""
        self._commands.put(("release", None))

    def play(self, poses: list[tuple[str, dict[str, float]]], pause_s: float = 0.5) -> None:
        """Проехать позы по очереди: дождаться каждой, постоять pause_s, ехать дальше."""
        self._commands.put(("play", (list(poses), pause_s)))

    def check_health(self) -> None:
        """Прочитать напряжение и температуру моторов (результат — в snapshot().health)."""
        self._commands.put(("health", None))

    # -------------------------------------------------------------- поток

    def _set(self, **kwargs) -> None:
        with self._lock:
            for key, value in kwargs.items():
                setattr(self._state, key, value)

    def _run(self, port: str, robot_id: str) -> None:
        try:
            robot = self._robot_factory(port, robot_id)
            if not robot.is_calibrated:
                raise RuntimeError(
                    f"Нет калибровки для id '{robot_id}'. Нажмите «Калибровка руки» "
                    f"(файл ищется в {robot.calibration_fpath})."
                )
            robot.connect(calibrate=False)
        except Exception as e:
            logger.exception("Подключение не удалось")
            self._set(connected=False, error=f"Не подключилось: {e}", message=None)
            return

        try:
            self._loop(robot)
        finally:
            try:
                robot.disconnect()
            except Exception as e:
                logger.warning(f"Ошибка при отключении: {e}")
            self._set(connected=False, holding=False, playing=None, loop_hz=0.0)

    def _loop(self, robot: SO101LXFollower) -> None:
        limits = joint_limits(robot)
        present = robot.get_observation()
        target = dict(present)
        commanded = dict(present)
        holding = False
        program: list[tuple[str, dict[str, float]]] = []
        pause_s = 0.5
        step_started = 0.0
        reached_at: float | None = None
        errors_in_row = 0
        self._set(connected=True, present=present, target=target, limits=limits, error=None,
                  message="Подключено. Моторы пока не держат — рука свободна.")

        period = 1.0 / LOOP_HZ
        last = time.perf_counter()
        while not self._stop.is_set():
            # --- команды от окна
            while True:
                try:
                    kind, arg = self._commands.get_nowait()
                except queue.Empty:
                    break
                if kind == "target":
                    if not holding:
                        commanded = dict(present)
                        target = dict(present)
                        holding = True
                    for key, value in arg.items():
                        if key in limits:
                            lo, hi = limits[key]
                            target[key] = min(hi, max(lo, float(value)))
                    program = []
                elif kind == "hold":
                    program = []
                    target = dict(present)
                    commanded = dict(present)
                    holding = True
                elif kind == "release":
                    program = []
                    holding = False
                    try:
                        robot.bus.disable_torque()
                    except Exception as e:
                        self._set(error=f"Не удалось отпустить моторы: {e}")
                elif kind == "play":
                    program, pause_s = arg
                    if not holding:
                        commanded = dict(present)
                        holding = True
                    step_started, reached_at = 0.0, None
                    if program:
                        target = self._clip(program[0][1], target, limits)
                elif kind == "health":
                    self._set(health=self._read_health(robot), health_time=time.monotonic())

            now = time.perf_counter()
            dt, last = now - last, now

            # --- чтение положения
            try:
                present = robot.get_observation()
                errors_in_row = 0
            except Exception as e:
                errors_in_row += 1
                self._set(error=f"Ошибка чтения: {e}")
                if errors_in_row >= MAX_ERRORS_IN_ROW:
                    self._set(error=f"Связь с рукой потеряна: {e}")
                    return
                time.sleep(period)
                continue

            # --- программа поз
            if holding and program:
                ramp_done = commanded == target
                if ramp_done and step_started == 0.0:
                    step_started = time.monotonic()  # команда дошла до цели, ждём сами моторы
                reached = ramp_done and all(abs(present[k] - target[k]) <= REACH_TOLERANCE for k in target)
                # Захват, сжавший предмет, до цели не доедет: не ждать дольше 3 с.
                timed_out = ramp_done and time.monotonic() - step_started > 3.0
                if (reached or timed_out) and reached_at is None:
                    reached_at = time.monotonic()
                if reached_at is not None and time.monotonic() - reached_at >= pause_s:
                    program = program[1:]
                    reached_at, step_started = None, 0.0
                    if program:
                        target = self._clip(program[0][1], target, limits)

            # --- отправка
            if holding:
                max_step = self.speed * min(dt, 0.2)
                for key in target:
                    diff = target[key] - commanded[key]
                    commanded[key] += max(-max_step, min(max_step, diff))
                # Время движения мотора — чуть больше периода цикла, чтобы шаги сливались в плавное движение.
                robot.config.move_time_ms = int(min(100, max(40, dt * 1000 * 1.2)))
                try:
                    robot.send_action({k: v for k, v in commanded.items()})
                    errors_in_row = 0
                except Exception as e:
                    errors_in_row += 1
                    self._set(error=f"Ошибка отправки: {e}")
                    if errors_in_row >= MAX_ERRORS_IN_ROW:
                        self._set(error=f"Связь с рукой потеряна: {e}")
                        return
            else:
                target = dict(present)
                commanded = dict(present)

            self._set(
                present=present,
                target=dict(target),
                holding=holding,
                playing=program[0][0] if (holding and program) else None,
                loop_hz=1.0 / dt if dt > 0 else 0.0,
            )
            elapsed = time.perf_counter() - now
            if elapsed < period:
                time.sleep(period - elapsed)

    @staticmethod
    def _clip(pose: dict[str, float], current: dict[str, float], limits) -> dict[str, float]:
        result = dict(current)
        for key, value in pose.items():
            if key in limits:
                lo, hi = limits[key]
                result[key] = min(hi, max(lo, float(value)))
        return result

    @staticmethod
    def _read_health(robot: SO101LXFollower) -> dict[str, tuple[float | None, int | None]]:
        health = {}
        for motor in robot.bus.motors:
            try:
                voltage = robot.bus.read_voltage(motor)
            except Exception:
                voltage = None
            try:
                temperature = robot.bus.read_temperature(motor)
            except Exception:
                temperature = None
            health[motor] = (voltage, temperature)
        return health


class PoseStore:
    """Сохранённые позы руки: JSON-файл {имя: {"shoulder_pan.pos": градусы, ...}}, порядок сохраняется."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self.poses: dict[str, dict[str, float]] = {}
        if self.path.is_file():
            try:
                self.poses = json.loads(self.path.read_text(encoding="utf-8"))
            except (OSError, ValueError) as e:
                logger.warning(f"Не удалось прочитать позы из {self.path}: {e}")

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.poses, ensure_ascii=False, indent=2), encoding="utf-8")

    def names(self) -> list[str]:
        return list(self.poses)

    def add(self, name: str, pose: dict[str, float]) -> None:
        self.poses[name] = {k: round(float(v), 1) for k, v in pose.items()}
        self.save()

    def remove(self, name: str) -> None:
        self.poses.pop(name, None)
        self.save()

    def move(self, name: str, offset: int) -> None:
        names = self.names()
        i = names.index(name)
        j = max(0, min(len(names) - 1, i + offset))
        names.insert(j, names.pop(i))
        self.poses = {n: self.poses[n] for n in names}
        self.save()
