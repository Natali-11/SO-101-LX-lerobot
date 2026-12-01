"""Тесты управления рукой для окна (без окна и без железа)."""

import json
import time

import pytest
import serial

pytest.importorskip("lerobot")

from lerobot.motors import MotorCalibration  # noqa: E402
from test_lx_bus import FakeSerial  # noqa: E402

from lerobot_robot_so101_lx import SO101LXFollower, SO101LXFollowerConfig  # noqa: E402
from lerobot_robot_so101_lx.arm_controller import ArmController, PoseStore  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


@pytest.fixture
def fake(monkeypatch, tmp_path):
    port = FakeSerial({1: 500, 2: 500, 3: 500, 4: 500, 5: 500, 6: 300})
    monkeypatch.setattr(serial, "Serial", lambda *args, **kwargs: port)
    cal = {name: MotorCalibration(id=i, drive_mode=0, homing_offset=0, range_min=200, range_max=800)
           for i, name in enumerate(JOINTS[:-1], start=1)}
    cal["gripper"] = MotorCalibration(id=6, drive_mode=0, homing_offset=0, range_min=300, range_max=600)
    (tmp_path / "arm.json").write_text(json.dumps({k: vars(v) for k, v in cal.items()}))
    return port, tmp_path


def make_controller(tmp_path) -> ArmController:
    def factory(port, robot_id):
        return SO101LXFollower(SO101LXFollowerConfig(port=port, id=robot_id, calibration_dir=tmp_path))

    ctrl = ArmController(robot_factory=factory)
    ctrl.speed = 200.0
    return ctrl


def wait_for(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_connect_reads_without_holding(fake):
    port, tmp_path = fake
    ctrl = make_controller(tmp_path)
    ctrl.connect("COM_TEST", "arm")
    try:
        assert wait_for(lambda: ctrl.snapshot().connected)
        s = ctrl.snapshot()
        assert not s.holding
        assert s.present["shoulder_pan.pos"] == pytest.approx(0.0)
        assert s.limits["elbow_flex.pos"] == pytest.approx((-72.0, 72.0))
        assert s.limits["gripper.pos"] == (0.0, 100.0)
        time.sleep(0.2)
        assert not any(port.torque.values())  # подключение само моторы не включает
    finally:
        ctrl.disconnect()
    assert not ctrl.snapshot().connected
    assert not any(port.torque.values())


def test_slider_moves_joint_smoothly_and_clips(fake):
    port, tmp_path = fake
    ctrl = make_controller(tmp_path)
    ctrl.speed = 100.0
    ctrl.connect("COM_TEST", "arm")
    try:
        assert wait_for(lambda: ctrl.snapshot().connected)
        ctrl.set_target("wrist_flex.pos", 24.0)  # 24° = 100 шагов
        time.sleep(0.1)
        # Плавно: через 0,1 с при 100°/с мотор ещё не доехал до цели.
        assert 500 < port.positions[4] < 600
        assert wait_for(lambda: port.positions[4] == 600)
        assert ctrl.snapshot().holding
        assert all(port.torque.values())  # остальные суставы держат, где были
        assert port.positions[1] == 500

        ctrl.set_target("wrist_flex.pos", 500.0)  # за пределом калибровки
        assert wait_for(lambda: port.positions[4] == 800)
        assert ctrl.snapshot().target["wrist_flex.pos"] == pytest.approx(72.0)
    finally:
        ctrl.disconnect()


def test_release_follows_hand_and_hold_keeps_position(fake):
    port, tmp_path = fake
    ctrl = make_controller(tmp_path)
    ctrl.connect("COM_TEST", "arm")
    try:
        assert wait_for(lambda: ctrl.snapshot().connected)
        ctrl.hold()
        assert wait_for(lambda: all(port.torque.values()))
        ctrl.release()
        assert wait_for(lambda: not any(port.torque.values()))
        # Руку двигают руками: программа только читает.
        port.positions[2] = 625
        assert wait_for(lambda: ctrl.snapshot().present["shoulder_lift.pos"] == pytest.approx(30.0))
        time.sleep(0.2)
        assert not any(port.torque.values())
        assert port.positions[2] == 625
        ctrl.hold()
        assert wait_for(lambda: all(port.torque.values()))
        assert port.positions[2] == 625  # держит там, где оставили
    finally:
        ctrl.disconnect()


def test_play_poses_in_order(fake):
    port, tmp_path = fake
    ctrl = make_controller(tmp_path)
    ctrl.connect("COM_TEST", "arm")
    try:
        assert wait_for(lambda: ctrl.snapshot().connected)
        base = ctrl.snapshot().present
        first = dict(base, **{"shoulder_pan.pos": 24.0})
        second = dict(base, **{"shoulder_pan.pos": -24.0, "gripper.pos": 100.0})
        visited = []
        ctrl.play([("first", first), ("second", second)], pause_s=0.1)
        end = time.monotonic() + 8
        while time.monotonic() < end:
            if port.positions[1] in (600, 400) and (not visited or visited[-1] != port.positions[1]):
                visited.append(port.positions[1])
            if ctrl.snapshot().playing is None and visited[-1:] == [400]:
                break
            time.sleep(0.01)
        assert visited == [600, 400]
        assert port.positions[6] == 600
        assert ctrl.snapshot().playing is None
    finally:
        ctrl.disconnect()


def test_missing_calibration_reports_error(fake):
    _, tmp_path = fake
    ctrl = make_controller(tmp_path)
    ctrl.connect("COM_TEST", "no_such_arm")
    assert wait_for(lambda: not ctrl.is_running)
    assert "Нет калибровки" in ctrl.snapshot().error


def test_lost_connection_disconnects(fake):
    port, tmp_path = fake
    ctrl = make_controller(tmp_path)
    ctrl.connect("COM_TEST", "arm")
    assert wait_for(lambda: ctrl.snapshot().connected)
    port.drop_next = 10_000
    assert wait_for(lambda: not ctrl.is_running, timeout=15)
    assert "потеряна" in ctrl.snapshot().error


def test_health(fake):
    _, tmp_path = fake
    ctrl = make_controller(tmp_path)
    ctrl.connect("COM_TEST", "arm")
    try:
        assert wait_for(lambda: ctrl.snapshot().connected)
        ctrl.check_health()
        assert wait_for(lambda: len(ctrl.snapshot().health) == 6)
        assert ctrl.snapshot().health["gripper"] == (pytest.approx(7.4), 31)
    finally:
        ctrl.disconnect()


def test_pose_store(tmp_path):
    path = tmp_path / "poses" / "arm.json"
    store = PoseStore(path)
    store.add("rest", {"a.pos": 1.234})
    store.add("up", {"a.pos": 50})
    store.add("down", {"a.pos": -50})
    store.move("down", -2)
    assert PoseStore(path).names() == ["down", "rest", "up"]
    store.remove("rest")
    again = PoseStore(path)
    assert again.names() == ["down", "up"]
    assert again.poses["down"] == {"a.pos": -50.0}
