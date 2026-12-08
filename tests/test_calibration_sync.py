"""Перенос файлов калибровки между папкой пользователя и репозиторием."""

import importlib.util
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent.parent / "scripts" / "calibration_sync.py"
spec = importlib.util.spec_from_file_location("calibration_sync", SCRIPT)
sync = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sync)

FOLLOWER = Path("robots") / "so101_lx_follower" / "SO-101-LX-lerobot.json"
LEADER = Path("teleoperators") / "so101_encoder_leader" / "my_leader.json"


def write(root: Path, rel: Path, text: str) -> None:
    (root / rel).parent.mkdir(parents=True, exist_ok=True)
    (root / rel).write_text(text)


def test_export_then_import_on_another_computer(tmp_path):
    computer_1, repo, computer_2 = tmp_path / "pc1", tmp_path / "repo", tmp_path / "pc2"
    write(computer_1, FOLLOWER, '{"a": 1}')
    write(computer_1, LEADER, '{"b": 2}')
    write(computer_1, Path("robots") / "so_follower" / "other.json", "{}")  # чужое устройство не трогаем

    report = sync.copy_all(computer_1, repo)
    assert len(report) == 2 and all("добавлен" in line for line in report)
    assert not (repo / "robots" / "so_follower").exists()

    sync.copy_all(repo, computer_2)
    assert (computer_2 / FOLLOWER).read_text() == '{"a": 1}'
    assert (computer_2 / LEADER).read_text() == '{"b": 2}'
    assert all("совпадает" in line for line in sync.status(computer_2, repo))


def test_changed_file_is_backed_up(tmp_path):
    repo, computer = tmp_path / "repo", tmp_path / "pc"
    write(repo, LEADER, '{"new": 1}')
    write(computer, LEADER, '{"old": 1}')
    assert "РАЗЛИЧАЕТСЯ" in sync.status(computer, repo)[0]

    report = sync.copy_all(repo, computer)
    assert "обновлён" in report[0]
    assert (computer / LEADER).read_text() == '{"new": 1}'
    backups = list((computer / LEADER).parent.glob("my_leader.json.bak-*"))
    assert len(backups) == 1 and backups[0].read_text() == '{"old": 1}'
    assert "без изменений" in sync.copy_all(repo, computer)[0]


def test_only_named_calibrations(tmp_path):
    computer, repo = tmp_path / "pc", tmp_path / "repo"
    write(computer, FOLLOWER, "{}")
    write(computer, Path("robots") / "so101_lx_follower" / "my_lx_arm.json", "{}")
    sync.copy_all(computer, repo, ["SO-101-LX-lerobot"])
    assert [p.name for p in (repo / FOLLOWER).parent.iterdir()] == ["SO-101-LX-lerobot.json"]
