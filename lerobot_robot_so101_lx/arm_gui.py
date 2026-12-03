"""Окно для управления follower-рукой SO-101 на LX без ввода команд в терминале.

Запуск (в окружении conda `lerobot`):
    python scripts\\arm_gui.py          (из корня репозитория)
    python -m lerobot_robot_so101_lx.arm_gui   (откуда угодно, если пакет установлен)
Из LeLab с --arm so101_lx — кнопкой «Окно управления» на карточке робота.

Что умеет:
  * подключиться к руке (порт и id калибровки выбираются из списков);
  * двигать каждый сустав ползунком, плавно, с выбранной скоростью;
  * держать положение / отпустить моторы, чтобы поставить руку руками;
  * запоминать позы и проезжать их по очереди;
  * показать напряжение и температуру моторов;
  * открыть в отдельном окне команды LeRobot: калибровку и телеуправление с leader.

Esc — остановиться и держать текущее положение.
"""

import json
import logging
import shlex
import subprocess
import sys
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, simpledialog, ttk

from serial.tools import list_ports

from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, HF_LEROBOT_HOME
from .arm_controller import ArmController, PoseStore

ROBOT_TYPE = "so101_lx_follower"
CALIBRATION_DIR = Path(HF_LEROBOT_CALIBRATION) / "robots" / ROBOT_TYPE
POSES_DIR = Path(HF_LEROBOT_HOME) / "so101_lx_poses"
SETTINGS_FILE = Path(HF_LEROBOT_HOME) / "so101_lx_gui.json"

JOINT_TITLES = {
    "shoulder_pan.pos": "Поворот плеча",
    "shoulder_lift.pos": "Подъём плеча",
    "elbow_flex.pos": "Локоть",
    "wrist_flex.pos": "Наклон запястья",
    "wrist_roll.pos": "Поворот запястья",
    "gripper.pos": "Захват",
}
# После калибровки с drive_mode 1 у захвата 0 % — закрыт, 100 % — открыт (как у оригинальной SO-101).
GRIPPER_OPEN, GRIPPER_CLOSED = 100.0, 0.0
POLL_MS = 100
# Нормы для сервоприводов LX: питание 6–8,4 В; выше ~70 °C мотор перегревается.
VOLTAGE_MIN, VOLTAGE_MAX = 6.0, 8.4
TEMPERATURE_WARN = 65


def health_report(health: dict[str, tuple[float | None, int | None]]) -> tuple[str, bool]:
    """Текст для окна «Напряжение и температура» и есть ли в нём предупреждения."""
    lines, warnings, unread = [], [], []
    for motor, (volt, temp) in health.items():
        v = f"{volt:.2f} В" if volt is not None else "не прочитано"
        t = f"{temp} °C" if temp is not None else "не прочитано"
        lines.append(f"{motor:<15} {v:>14}   {t:>13}")
        if volt is None or temp is None:
            unread.append(motor)
        if volt is not None and not VOLTAGE_MIN <= volt <= VOLTAGE_MAX:
            warnings.append(f"{motor}: напряжение {volt:.2f} В вне нормы {VOLTAGE_MIN:g}–{VOLTAGE_MAX:g} В")
        if temp is not None and temp >= TEMPERATURE_WARN:
            warnings.append(f"{motor}: {temp} °C — мотор перегрет, дайте ему остыть")
    text = "\n".join(lines)
    if unread:
        text += ("\n\nНе ответили: " + ", ".join(unread) +
                 ". Проверьте кабель шины к этим моторам и попробуйте ещё раз.")
    if warnings:
        text += "\n\n" + "\n".join(warnings)
    return text, bool(warnings or unread)


def load_settings() -> dict:
    try:
        return json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def save_settings(settings: dict) -> None:
    try:
        SETTINGS_FILE.parent.mkdir(parents=True, exist_ok=True)
        SETTINGS_FILE.write_text(json.dumps(settings, ensure_ascii=False, indent=2), encoding="utf-8")
    except OSError:
        pass


def available_ports() -> list[str]:
    return [p.device for p in sorted(list_ports.comports(), key=lambda p: p.device)]


def calibration_ids() -> list[str]:
    if not CALIBRATION_DIR.is_dir():
        return []
    return sorted(p.stem for p in CALIBRATION_DIR.glob("*.json"))


def open_in_console(args: list[str]) -> None:
    """Запустить команду в отдельном окне консоли (в ней работают вопросы и ENTER)."""
    if sys.platform == "win32":
        # cmd /k — окно не закроется после завершения, чтобы можно было прочитать вывод.
        subprocess.Popen(["cmd", "/k", *args], creationflags=subprocess.CREATE_NEW_CONSOLE)
    else:
        subprocess.Popen(["x-terminal-emulator", "-e", " ".join(shlex.quote(a) for a in args)])


class ArmGui:
    def __init__(self, root: tk.Tk, controller: ArmController | None = None):
        self.root = root
        self.ctrl = controller or ArmController()
        self.settings = load_settings()
        self.poses: PoseStore | None = None
        self.joint_rows: dict[str, dict] = {}
        self._dragging: set[str] = set()
        self._was_connected = False
        self._last_error: str | None = None
        self._shown_health_time = 0.0

        root.title("SO-101 LX — управление рукой")
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind("<Escape>", lambda e: self.stop_and_hold())

        self._build_connection()
        self.joints_frame = ttk.LabelFrame(root, text="Суставы (цель / сейчас)")
        self.joints_frame.grid(row=1, column=0, sticky="nsew", padx=8, pady=4)
        ttk.Label(self.joints_frame, text="Подключитесь к руке — появятся ползунки суставов.").grid(padx=8, pady=8)
        self._build_motion()
        self._build_poses()
        self._build_lerobot()
        self.status = ttk.Label(root, text="", anchor="w", relief="sunken")
        self.status.grid(row=4, column=0, columnspan=2, sticky="ew")
        root.columnconfigure(0, weight=1)

        self._set_connected_widgets(False)
        self.root.after(POLL_MS, self.poll)

    # ---------------------------------------------------------- построение

    def _build_connection(self) -> None:
        f = ttk.LabelFrame(self.root, text="Подключение")
        f.grid(row=0, column=0, columnspan=2, sticky="ew", padx=8, pady=4)
        ttk.Label(f, text="Порт:").grid(row=0, column=0, padx=4)
        self.port_var = tk.StringVar(value=self.settings.get("port", ""))
        self.port_box = ttk.Combobox(f, textvariable=self.port_var, width=10)
        self.port_box.grid(row=0, column=1)
        ttk.Label(f, text="id калибровки:").grid(row=0, column=2, padx=(12, 4))
        self.id_var = tk.StringVar(value=self.settings.get("robot_id", "my_lx_arm"))
        self.id_box = ttk.Combobox(f, textvariable=self.id_var, width=16)
        self.id_box.grid(row=0, column=3)
        ttk.Button(f, text="Обновить списки", command=self.refresh_lists).grid(row=0, column=4, padx=4)
        self.connect_btn = ttk.Button(f, text="Подключить", command=self.toggle_connection)
        self.connect_btn.grid(row=0, column=5, padx=4)
        self.conn_label = ttk.Label(f, text="не подключено", foreground="gray")
        self.conn_label.grid(row=0, column=6, padx=8)
        self.refresh_lists()

    def _build_motion(self) -> None:
        f = ttk.LabelFrame(self.root, text="Движение")
        f.grid(row=2, column=0, sticky="ew", padx=8, pady=4)
        self.hold_btn = ttk.Button(f, text="Держать положение (Esc)", command=self.stop_and_hold)
        self.hold_btn.grid(row=0, column=0, padx=4, pady=4)
        self.release_btn = ttk.Button(f, text="Отпустить моторы…", command=self.release)
        self.release_btn.grid(row=0, column=1, padx=4)
        self.zero_btn = ttk.Button(f, text="Все суставы в 0°…", command=self.go_zero)
        self.zero_btn.grid(row=0, column=2, padx=4)
        self.open_btn = ttk.Button(f, text="Открыть захват", command=lambda: self.ctrl.set_target("gripper.pos", GRIPPER_OPEN))
        self.open_btn.grid(row=0, column=3, padx=4)
        self.close_btn = ttk.Button(f, text="Закрыть захват", command=lambda: self.ctrl.set_target("gripper.pos", GRIPPER_CLOSED))
        self.close_btn.grid(row=0, column=4, padx=4)

        ttk.Label(f, text="Скорость, °/с:").grid(row=1, column=0, sticky="e")
        self.speed_var = tk.DoubleVar(value=self.settings.get("speed", 40.0))
        speed = ttk.Scale(f, from_=5, to=120, variable=self.speed_var, command=self._on_speed)
        speed.grid(row=1, column=1, columnspan=2, sticky="ew", padx=4)
        self.speed_label = ttk.Label(f, width=5)
        self.speed_label.grid(row=1, column=3, sticky="w")
        self.health_btn = ttk.Button(f, text="Напряжение и температура", command=self.ctrl.check_health)
        self.health_btn.grid(row=1, column=4, padx=4, pady=4)
        self._on_speed()

    def _build_poses(self) -> None:
        f = ttk.LabelFrame(self.root, text="Позы")
        f.grid(row=1, column=1, rowspan=2, sticky="nsew", padx=8, pady=4)
        self.pose_list = tk.Listbox(f, height=12, width=24, exportselection=False)
        self.pose_list.grid(row=0, column=0, columnspan=2, sticky="nsew", padx=4, pady=4)
        self.pose_list.bind("<Double-Button-1>", lambda e: self.go_pose())
        buttons = [
            ("Запомнить текущую", self.save_pose),
            ("Поехать в выбранную", self.go_pose),
            ("Выше", lambda: self.move_pose(-1)),
            ("Ниже", lambda: self.move_pose(1)),
            ("Удалить", self.delete_pose),
            ("Проиграть все", self.play_all),
        ]
        self.pose_buttons = []
        for i, (text, cmd) in enumerate(buttons):
            b = ttk.Button(f, text=text, command=cmd)
            b.grid(row=1 + i // 2, column=i % 2, sticky="ew", padx=2, pady=2)
            self.pose_buttons.append(b)
        ttk.Label(f, text="Пауза между позами, с:").grid(row=4, column=0, sticky="e")
        self.pause_var = tk.DoubleVar(value=self.settings.get("pause_s", 0.5))
        ttk.Spinbox(f, from_=0, to=10, increment=0.5, textvariable=self.pause_var, width=5).grid(row=4, column=1, sticky="w")
        f.rowconfigure(0, weight=1)

    def _build_lerobot(self) -> None:
        f = ttk.LabelFrame(self.root, text="Команды LeRobot (откроются в отдельном окне, рука будет отключена здесь)")
        f.grid(row=3, column=0, columnspan=2, sticky="ew", padx=8, pady=4)
        ttk.Button(f, text="Калибровка руки", command=self.run_calibrate).grid(row=0, column=0, padx=4, pady=4)
        ttk.Label(f, text="Leader: порт").grid(row=0, column=1, padx=(16, 4))
        self.leader_port_var = tk.StringVar(value=self.settings.get("leader_port", ""))
        self.leader_port_box = ttk.Combobox(f, textvariable=self.leader_port_var, width=8)
        self.leader_port_box.grid(row=0, column=2)
        ttk.Label(f, text="id").grid(row=0, column=3, padx=4)
        self.leader_id_var = tk.StringVar(value=self.settings.get("leader_id", "my_leader"))
        ttk.Entry(f, textvariable=self.leader_id_var, width=12).grid(row=0, column=4)
        ttk.Label(f, text="Гц").grid(row=0, column=5, padx=4)
        self.fps_var = tk.IntVar(value=self.settings.get("fps", 20))
        ttk.Spinbox(f, from_=5, to=30, textvariable=self.fps_var, width=4).grid(row=0, column=6)
        ttk.Button(f, text="Калибровка leader", command=self.run_leader_calibrate).grid(row=0, column=7, padx=4)
        ttk.Button(f, text="Телеуправление", command=self.run_teleoperate).grid(row=0, column=8, padx=4)
        self.refresh_lists()

    def _build_joint_rows(self, limits: dict[str, tuple[float, float]]) -> None:
        for child in self.joints_frame.winfo_children():
            child.destroy()
        self.joint_rows = {}
        for row, (key, (lo, hi)) in enumerate(limits.items()):
            unit = "%" if key.startswith("gripper") else "°"
            ttk.Label(self.joints_frame, text=JOINT_TITLES.get(key, key), width=17).grid(row=row, column=0, sticky="w", padx=4)
            var = tk.DoubleVar(value=0.0)
            scale = ttk.Scale(self.joints_frame, from_=lo, to=hi, variable=var, length=360,
                              command=lambda _v, k=key: self._on_slider(k))
            scale.grid(row=row, column=1, padx=4, pady=3, sticky="ew")
            scale.bind("<ButtonPress-1>", lambda e, k=key: self._dragging.add(k))
            scale.bind("<ButtonRelease-1>", lambda e, k=key: self._dragging.discard(k))
            target_label = ttk.Label(self.joints_frame, width=8, anchor="e")
            target_label.grid(row=row, column=2)
            present_label = ttk.Label(self.joints_frame, width=8, anchor="e", foreground="#1f6fb2")
            present_label.grid(row=row, column=3)
            ttk.Label(self.joints_frame, text=f"{lo:.0f}…{hi:.0f}{unit}", foreground="gray").grid(row=row, column=4, padx=4)
            self.joint_rows[key] = dict(var=var, scale=scale, target=target_label, present=present_label, unit=unit)
        self.joints_frame.columnconfigure(1, weight=1)

    # ----------------------------------------------------------- действия

    def refresh_lists(self) -> None:
        ports = available_ports()
        self.port_box["values"] = ports
        if hasattr(self, "leader_port_box"):
            self.leader_port_box["values"] = ports
        self.id_box["values"] = calibration_ids()

    def toggle_connection(self) -> None:
        if self.ctrl.is_running:
            self.disconnect()
            return
        port, robot_id = self.port_var.get().strip(), self.id_var.get().strip()
        if not port or not robot_id:
            messagebox.showwarning("Подключение", "Укажите порт (например, COM4) и id калибровки.")
            return
        self._remember()
        self._last_error = None
        self.ctrl.connect(port, robot_id)
        self.poses = PoseStore(POSES_DIR / f"{robot_id}.json")
        self._refresh_pose_list()

    def disconnect(self, ask: bool = True) -> bool:
        if not self.ctrl.is_running:
            return True
        if ask and not messagebox.askokcancel(
            "Отключение", "Моторы будут отпущены, и рука упадёт под своим весом.\nПридержите её и нажмите OK."
        ):
            return False
        self.ctrl.disconnect()
        return True

    def stop_and_hold(self) -> None:
        if self.ctrl.is_running:
            self.ctrl.hold()

    def release(self) -> None:
        if messagebox.askokcancel("Отпустить моторы", "Рука упадёт под своим весом.\nПридержите её и нажмите OK."):
            self.ctrl.release()

    def go_zero(self) -> None:
        state = self.ctrl.snapshot()
        if messagebox.askokcancel(
            "Все суставы в 0°",
            "Все суставы поедут в середину своего хода (захват не тронется).\n"
            "Убедитесь, что рука ничего не заденет.",
        ):
            self.ctrl.go_to({k: 0.0 for k in state.limits if not k.startswith("gripper")})

    def save_pose(self) -> None:
        state = self.ctrl.snapshot()
        if not state.connected or self.poses is None:
            return
        name = simpledialog.askstring("Запомнить позу", "Название позы:", parent=self.root)
        if not name:
            return
        if name in self.poses.poses and not messagebox.askyesno("Позы", f"Поза «{name}» уже есть. Заменить?"):
            return
        # Запоминаем фактическое положение: так можно поставить руку руками при отпущенных моторах.
        self.poses.add(name, state.present)
        self._refresh_pose_list(select=name)

    def _selected_pose(self) -> str | None:
        sel = self.pose_list.curselection()
        return self.pose_list.get(sel[0]) if sel else None

    def go_pose(self) -> None:
        name = self._selected_pose()
        if name and self.poses:
            self.ctrl.play([(name, self.poses.poses[name])], pause_s=0)

    def move_pose(self, offset: int) -> None:
        name = self._selected_pose()
        if name and self.poses:
            self.poses.move(name, offset)
            self._refresh_pose_list(select=name)

    def delete_pose(self) -> None:
        name = self._selected_pose()
        if name and self.poses and messagebox.askyesno("Позы", f"Удалить позу «{name}»?"):
            self.poses.remove(name)
            self._refresh_pose_list()

    def play_all(self) -> None:
        if not self.poses or not self.poses.poses:
            return
        try:
            pause = float(self.pause_var.get())
        except (tk.TclError, ValueError):
            pause = 0.5
        self.ctrl.play(list(self.poses.poses.items()), pause_s=pause)

    def _refresh_pose_list(self, select: str | None = None) -> None:
        self.pose_list.delete(0, "end")
        for i, name in enumerate(self.poses.names() if self.poses else []):
            self.pose_list.insert("end", name)
            if name == select:
                self.pose_list.selection_set(i)

    def _on_speed(self, *_args) -> None:
        self.ctrl.speed = float(self.speed_var.get())
        self.speed_label.config(text=f"{self.ctrl.speed:.0f}")

    def _on_slider(self, key: str) -> None:
        # Цель отправляем только когда ползунок двигает человек, а не программа.
        if key in self._dragging:
            self.ctrl.set_target(key, self.joint_rows[key]["var"].get())

    # ------------------------------------------------- команды LeRobot

    def _lerobot(self, script: str, *args: str) -> None:
        port, robot_id = self.port_var.get().strip(), self.id_var.get().strip()
        if not port or not robot_id:
            messagebox.showwarning("LeRobot", "Укажите порт руки и id калибровки.")
            return
        if not self.disconnect():
            return
        self._remember()
        open_in_console([sys.executable, "-m", f"lerobot.scripts.{script}", *args])
        self.status.config(text="Команда открыта в отдельном окне. Когда она закончится, подключитесь снова.")

    def run_calibrate(self) -> None:
        port, robot_id = self.port_var.get().strip(), self.id_var.get().strip()
        self._lerobot("lerobot_calibrate", f"--robot.type={ROBOT_TYPE}", f"--robot.port={port}", f"--robot.id={robot_id}")

    def _leader_args(self) -> list[str] | None:
        leader_port, leader_id = self.leader_port_var.get().strip(), self.leader_id_var.get().strip()
        if not leader_port or not leader_id:
            messagebox.showwarning("Leader", "Укажите порт ESP32 leader-руки и его id.")
            return None
        return ["--teleop.type=so101_encoder_leader", f"--teleop.port={leader_port}", f"--teleop.id={leader_id}"]

    def run_leader_calibrate(self) -> None:
        leader = self._leader_args()
        if leader:
            port, robot_id = self.port_var.get().strip(), self.id_var.get().strip()
            self._lerobot("lerobot_calibrate", *leader, f"--teleop.follower_port={port}", f"--teleop.follower_id={robot_id}")

    def run_teleoperate(self) -> None:
        leader = self._leader_args()
        if leader:
            port, robot_id = self.port_var.get().strip(), self.id_var.get().strip()
            self._lerobot(
                "lerobot_teleoperate", f"--robot.type={ROBOT_TYPE}", f"--robot.port={port}",
                f"--robot.id={robot_id}", *leader, f"--fps={int(self.fps_var.get())}",
            )

    # ------------------------------------------------------ обновление

    def _set_connected_widgets(self, connected: bool) -> None:
        state = "normal" if connected else "disabled"
        for w in (self.hold_btn, self.release_btn, self.zero_btn, self.open_btn, self.close_btn,
                  self.health_btn, *self.pose_buttons):
            w.config(state=state)
        for w in (self.port_box, self.id_box):
            w.config(state="disabled" if connected else "normal")

    def poll(self) -> None:
        try:
            self._update()
        finally:
            self.root.after(POLL_MS, self.poll)

    def _update(self) -> None:
        s = self.ctrl.snapshot()
        running = self.ctrl.is_running
        self.connect_btn.config(text="Отключить" if running else "Подключить")

        if s.connected and not self._was_connected:
            self._build_joint_rows(s.limits)
            self._set_connected_widgets(True)
        elif not s.connected and self._was_connected:
            self._set_connected_widgets(False)
        self._was_connected = s.connected

        if s.connected:
            text = "моторы держат" if s.holding else "моторы отпущены (рука свободна)"
            self.conn_label.config(text=f"подключено, {text}", foreground="green" if s.holding else "#b07000")
        elif running:
            self.conn_label.config(text="подключение…", foreground="gray")
        else:
            self.conn_label.config(text="не подключено", foreground="gray")

        for key, row in self.joint_rows.items():
            if key not in s.present:
                continue
            # Пока моторы отпущены, ползунок показывает фактическое положение.
            value = s.target.get(key, s.present[key]) if s.holding else s.present[key]
            if key not in self._dragging:
                row["var"].set(value)
            row["target"].config(text=f"{row['var'].get():6.1f}{row['unit']}" if s.holding else "—")
            row["present"].config(text=f"{s.present[key]:6.1f}{row['unit']}")

        parts = []
        if s.connected:
            parts.append(f"{s.loop_hz:4.0f} Гц")
        if s.playing:
            parts.append(f"еду в позу «{s.playing}»")
        if s.health_time and s.health_time != self._shown_health_time:
            self._shown_health_time = s.health_time
            text, problems = health_report(s.health)
            (messagebox.showwarning if problems else messagebox.showinfo)("Напряжение и температура", text)
        if s.error:
            parts.append(f"ОШИБКА: {s.error}")
        elif s.message and not s.holding:
            parts.append(s.message)
        if parts:
            self.status.config(text="   |   ".join(parts), foreground="red" if s.error else "black")
        if s.error and s.error != self._last_error and not s.connected and not running:
            messagebox.showerror("Рука", s.error)
        self._last_error = s.error

    def _remember(self) -> None:
        self.settings.update(
            port=self.port_var.get().strip(),
            robot_id=self.id_var.get().strip(),
            speed=float(self.speed_var.get()),
            leader_port=self.leader_port_var.get().strip(),
            leader_id=self.leader_id_var.get().strip(),
            fps=int(self.fps_var.get()),
        )
        try:
            self.settings["pause_s"] = float(self.pause_var.get())
        except (tk.TclError, ValueError):
            pass
        save_settings(self.settings)

    def on_close(self) -> None:
        if not self.disconnect():
            return
        self._remember()
        self.root.destroy()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    root = tk.Tk()
    ArmGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
