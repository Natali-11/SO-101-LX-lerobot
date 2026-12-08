"""Тесты leader на энкодерах без железа: имитация ESP32 и follower."""

import json
import sys
import time

import pytest
import serial

pytest.importorskip("lerobot")

from lerobot.motors import MotorCalibration  # noqa: E402
from lerobot.teleoperators import make_teleoperator_from_config  # noqa: E402
from test_lx_bus import FakeSerial  # noqa: E402

from lerobot_robot_so101_lx import SO101EncoderLeader, SO101EncoderLeaderConfig  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
LEADER_PORT = "COM_LEADER"
FOLLOWER_PORT = "COM_FOLLOWER"


class FakeESP32:
    """Шлёт строки как прошивка open-source-leader-arm: сначала диагностику, потом углы."""

    def __init__(self, raw):
        self.raw = list(raw)
        self.is_open = True
        self.timeout = None
        self._pending = b"# channel scan\n# ch0: AS5600 found, magnet ok, raw 1\n# scan done\n"

    @property
    def in_waiting(self):
        return len(self._pending) + 64

    def read(self, size=1):
        # Каждое чтение «приносит» новую строку данных — как поток на 100 Гц.
        self._pending += (",".join(str(v) for v in self.raw) + "\n").encode()
        data, self._pending = self._pending[:size], self._pending[size:]
        return data

    def reset_input_buffer(self):
        self._pending = b""

    def write(self, data):
        return len(data)

    def close(self):
        self.is_open = False


# Follower: суставы 200..800 (середина 500, 0,24°/шаг), захват 300..600.
FOLLOWER_CAL = {
    name: MotorCalibration(id=i, drive_mode=0, homing_offset=0, range_min=200, range_max=800)
    for i, name in enumerate(JOINTS[:-1], start=1)
}
FOLLOWER_CAL["gripper"] = MotorCalibration(id=6, drive_mode=0, homing_offset=0, range_min=300, range_max=600)

# Позы калибровки. Поза 1: суставы follower на середине, захват закрыт (300 = 0 %).
LEADER_POSE_1 = [100, 4000, 2000, 1000, 3000, 500]
FOLLOWER_POSE_1 = {1: 500, 2: 500, 3: 500, 4: 500, 5: 500, 6: 300}
# Поза 2: суставы повёрнуты на 48° (200 шагов follower = 546 отсчётов энкодера); у плеча
# энкодер проходит через 0/4095, у локтя и запястья направление энкодера обратное.
# Рукоятка leader повёрнута на 90° (1024 отсчёта), захват открыт полностью (600 = 100 %).
LEADER_POSE_2 = [100 + 546, (4000 + 546) % 4096, 2000 - 546, 1000 - 546, 3000 + 546, 500 + 1024]
FOLLOWER_POSE_2 = {1: 700, 2: 700, 3: 700, 4: 700, 5: 700, 6: 600}


@pytest.fixture
def hw(monkeypatch, tmp_path):
    esp = FakeESP32(LEADER_POSE_1)
    follower = FakeSerial(dict(FOLLOWER_POSE_1))
    ports = {LEADER_PORT: esp, FOLLOWER_PORT: follower}

    def open_port(port, *args, **kwargs):
        dev = ports[port]
        dev.is_open = True
        return dev

    monkeypatch.setattr(serial, "Serial", open_port)
    follower_dir = tmp_path / "follower"
    follower_dir.mkdir()
    with open(follower_dir / "arm.json", "w") as f:
        json.dump({k: vars(v) for k, v in FOLLOWER_CAL.items()}, f)
    return esp, follower, tmp_path


def leader_config(tmp_path, **kwargs):
    params = dict(
        port=LEADER_PORT,
        id="leader",
        calibration_dir=tmp_path / "leader",
        follower_port=FOLLOWER_PORT,
        follower_id="arm",
        follower_calibration_dir=tmp_path / "follower",
        startup_wait_s=0,
        first_data_timeout_s=0.5,
    )
    params.update(kwargs)
    return SO101EncoderLeaderConfig(**params)


def two_pose_operator(esp, follower, monkeypatch, pose_2_leader=LEADER_POSE_2):
    """Имитация оператора: на вопросах про позы ставит обе руки в нужное положение."""

    def fake_input(prompt=""):
        if "Поза 1" in prompt:
            esp.raw = list(LEADER_POSE_1)
            follower.positions.update(FOLLOWER_POSE_1)
        elif "Поза 2" in prompt:
            esp.raw = list(pose_2_leader)
            follower.positions.update(FOLLOWER_POSE_2)
        return ""

    monkeypatch.setattr("builtins.input", fake_input)


def calibrated_leader(hw, monkeypatch) -> SO101EncoderLeader:
    esp, follower, tmp_path = hw
    two_pose_operator(esp, follower, monkeypatch)
    leader = SO101EncoderLeader(leader_config(tmp_path))
    leader.connect(calibrate=False)
    leader.calibrate()
    return leader


def test_factory_and_features(hw):
    _, _, tmp_path = hw
    leader = make_teleoperator_from_config(leader_config(tmp_path))
    assert isinstance(leader, SO101EncoderLeader)
    assert list(leader.action_features) == [f"{j}.pos" for j in JOINTS]
    assert not leader.is_calibrated


def test_calibration_maps_leader_to_follower_units(hw, monkeypatch):
    esp, follower, tmp_path = hw
    leader = calibrated_leader(hw, monkeypatch)
    assert not any(follower.torque.values())  # follower отпущен при калибровке

    # В позе 2 leader должен выдавать ровно то, что follower показывал в позе 2.
    esp.raw = list(LEADER_POSE_2)
    action = leader.get_action()
    for joint in JOINTS[:-1]:
        assert action[f"{joint}.pos"] == pytest.approx(48.0, abs=0.1)
    assert action["gripper.pos"] == pytest.approx(100.0)

    # Назад в позу 1 (плечо снова через 0/4095): все суставы около 0°, захват закрыт.
    esp.raw = list(LEADER_POSE_1)
    action = leader.get_action()
    for joint in JOINTS[:-1]:
        assert action[f"{joint}.pos"] == pytest.approx(0.0, abs=0.1)
    assert action["gripper.pos"] == pytest.approx(0.0)

    # Калибровка сохраняется и читается заново.
    leader.disconnect()
    again = SO101EncoderLeader(leader_config(tmp_path))
    assert again.is_calibrated
    assert again.calibration == leader.calibration
    assert again.calibration["elbow_flex"].scale == -1.0
    assert again.calibration["shoulder_pan"].scale == 1.0


def test_tracks_continuously_beyond_half_turn(hw, monkeypatch):
    esp, _, _ = hw
    leader = calibrated_leader(hw, monkeypatch)
    esp.raw = list(LEADER_POSE_1)
    leader.get_action()
    # Поворачиваем wrist_roll на 270° мелкими шагами — значение растёт непрерывно.
    raw = LEADER_POSE_1[4]
    for _ in range(30):
        raw = (raw + 102) % 4096
        esp.raw[4] = raw
        value = leader.get_action()["wrist_roll.pos"]
    assert value == pytest.approx(30 * 102 * 360 / 4096, abs=0.1)


def test_unreadable_channel_keeps_last_value(hw, monkeypatch):
    esp, _, _ = hw
    leader = calibrated_leader(hw, monkeypatch)
    esp.raw = list(LEADER_POSE_2)
    before = leader.get_action()["elbow_flex.pos"]
    esp.raw[2] = -1
    assert leader.get_action()["elbow_flex.pos"] == pytest.approx(before)


def test_calibration_rejects_joint_that_did_not_move(hw, monkeypatch):
    esp, follower, tmp_path = hw
    pose_2 = list(LEADER_POSE_2)
    pose_2[3] = LEADER_POSE_1[3]  # запястье leader не повернули
    two_pose_operator(esp, follower, monkeypatch, pose_2_leader=pose_2)
    leader = SO101EncoderLeader(leader_config(tmp_path))
    leader.connect(calibrate=False)
    with pytest.raises(RuntimeError, match="wrist_flex"):
        leader.calibrate()
    assert not leader.calibration_fpath.exists()


def test_calibration_requires_follower(hw):
    _, _, tmp_path = hw
    leader = SO101EncoderLeader(leader_config(tmp_path, follower_port=None))
    leader.connect(calibrate=False)
    with pytest.raises(RuntimeError, match="follower_port"):
        leader.calibrate()


def test_connect_reports_bad_encoder(hw):
    esp, _, tmp_path = hw
    esp.raw[3] = -1
    with pytest.raises(ConnectionError, match="wrist_flex"):
        SO101EncoderLeader(leader_config(tmp_path)).connect(calibrate=False)


def test_lerobot_calibrate_and_teleoperate_commands(hw, monkeypatch):
    """Настоящие команды LeRobot: калибровка leader, затем телеуправление follower."""
    from lerobot.scripts import lerobot_calibrate, lerobot_teleoperate

    esp, follower, tmp_path = hw
    two_pose_operator(esp, follower, monkeypatch)
    teleop_args = [
        "--teleop.type=so101_encoder_leader", f"--teleop.port={LEADER_PORT}", "--teleop.id=leader",
        f"--teleop.calibration_dir={tmp_path / 'leader'}", "--teleop.startup_wait_s=0",
    ]
    monkeypatch.setattr(sys, "argv", ["lerobot-calibrate", *teleop_args,
        f"--teleop.follower_port={FOLLOWER_PORT}", "--teleop.follower_id=arm",
        f"--teleop.follower_calibration_dir={tmp_path / 'follower'}"])
    lerobot_calibrate.calibrate()
    assert (tmp_path / "leader" / "leader.json").is_file()

    # Leader в позе 2 — follower должен поехать туда же.
    esp.raw = list(LEADER_POSE_2)
    follower.positions.update(FOLLOWER_POSE_1)
    monkeypatch.setattr(sys, "argv", ["lerobot-teleoperate", *teleop_args,
        "--robot.type=so101_lx_follower", f"--robot.port={FOLLOWER_PORT}", "--robot.id=arm",
        f"--robot.calibration_dir={tmp_path / 'follower'}", "--fps=25", "--teleop_time_s=0.5"])
    lerobot_teleoperate.teleoperate()
    assert {i: follower.positions[i] for i in range(1, 7)} == FOLLOWER_POSE_2
    assert not esp.is_open and not follower.is_open


def test_calibration_counts_moves_beyond_half_turn(hw, monkeypatch):
    """Сустав повернули на 192° между позами: по двум снимкам знак не определить, а слежение определяет."""
    esp, follower, tmp_path = hw
    cal = json.loads((tmp_path / "follower" / "arm.json").read_text())
    cal["wrist_flex"].update(range_min=0, range_max=1000)  # 240° хода, середина 500
    (tmp_path / "follower" / "arm.json").write_text(json.dumps(cal))

    pose_2 = list(LEADER_POSE_2)
    turn = round(192 / 360 * 4096)  # 2185 отсчётов — больше полуоборота
    pose_2[3] = (LEADER_POSE_1[3] + turn) % 4096
    follower_pose_2 = {**FOLLOWER_POSE_2, 4: 900}  # 100 -> 900 шагов = +192°

    def fake_input(prompt=""):
        if "Поза 1" in prompt:
            esp.raw = list(LEADER_POSE_1)
            follower.positions.update(FOLLOWER_POSE_1)
            follower.positions[4] = 100
        elif "Поза 2" in prompt:
            raw = list(LEADER_POSE_1)
            for step in range(1, 23):  # оператор поворачивает запястье плавно
                raw[3] = (LEADER_POSE_1[3] + turn * step // 22) % 4096
                esp.raw = list(raw)
                time.sleep(0.02)
            esp.raw = list(pose_2)
            follower.positions.update(follower_pose_2)
        return ""

    monkeypatch.setattr("builtins.input", fake_input)
    leader = SO101EncoderLeader(leader_config(tmp_path))
    leader.connect(calibrate=False)
    leader.calibrate()
    assert leader.calibration["wrist_flex"].scale == 1.0

    esp.raw = list(pose_2)
    assert leader.get_action()["wrist_flex.pos"] == pytest.approx(96.0, abs=0.5)  # 900 шагов
