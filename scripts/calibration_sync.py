"""Файлы калибровки рук: из папки пользователя в репозиторий и обратно.

LeRobot, LeLab и окно управления ищут калибровку в папке пользователя
(%USERPROFILE%\\.cache\\huggingface\\lerobot\\calibration\\...), а не в репозитории.
Чтобы работать с теми же руками на другом компьютере, файлы хранятся ещё и в
папке calibration_files/ репозитория.

Примеры (из корня репозитория, в окружении conda `lerobot`):
    python scripts\\calibration_sync.py export   — после калибровки: скопировать в репозиторий
    python scripts\\calibration_sync.py import   — на другом компьютере после git pull
    python scripts\\calibration_sync.py status   — показать, где какие файлы и совпадают ли

Калибровка описывает руки, а не компьютер: если руки не разбирали, переносить её можно.
Переносятся только устройства этого проекта: ведомая рука на LX и ведущая на энкодерах.
"""

import argparse
import filecmp
import os
import shutil
import sys
import time
from pathlib import Path

REPO_DIR = Path(__file__).resolve().parent.parent / "calibration_files"
# Подпапки как в папке калибровки LeRobot: тип устройства / имя класса.
DEVICE_DIRS = [
    Path("robots") / "so101_lx_follower",
    Path("teleoperators") / "so101_encoder_leader",
]


def user_calibration_dir() -> Path:
    """Папка калибровки LeRobot на этом компьютере (с учётом HF_LEROBOT_CALIBRATION)."""
    try:
        from lerobot.utils.constants import HF_LEROBOT_CALIBRATION

        return Path(HF_LEROBOT_CALIBRATION)
    except ImportError:
        home = Path(os.environ.get("HF_HOME", Path.home() / ".cache" / "huggingface"))
        return Path(os.environ.get("HF_LEROBOT_CALIBRATION", home / "lerobot" / "calibration"))


def _files(root: Path) -> dict[Path, Path]:
    """Относительный путь -> полный путь всех файлов калибровки под root."""
    found = {}
    for device in DEVICE_DIRS:
        folder = root / device
        if folder.is_dir():
            for f in sorted(folder.glob("*.json")):
                found[device / f.name] = f
    return found


def copy_all(src_root: Path, dst_root: Path, names: list[str] | None = None) -> list[str]:
    """Скопировать файлы калибровки. Отличающийся файл в dst сохраняется копией .bak-<время>."""
    report = []
    for rel, src in _files(src_root).items():
        if names and src.stem not in names:
            continue
        dst = dst_root / rel
        if dst.exists() and filecmp.cmp(src, dst, shallow=False):
            report.append(f"  без изменений  {rel}")
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        if dst.exists():
            backup = dst.with_name(f"{dst.name}.bak-{time.strftime('%Y%m%d-%H%M%S')}")
            shutil.copy2(dst, backup)
            report.append(f"  обновлён       {rel}  (старый сохранён как {backup.name})")
        else:
            report.append(f"  добавлен       {rel}")
        shutil.copy2(src, dst)
    return report


def status(user_root: Path, repo_root: Path) -> list[str]:
    user, repo = _files(user_root), _files(repo_root)
    lines = []
    for rel in sorted(set(user) | set(repo)):
        if rel not in repo:
            state = "только на компьютере (сделайте export)"
        elif rel not in user:
            state = "только в репозитории (сделайте import)"
        elif filecmp.cmp(user[rel], repo[rel], shallow=False):
            state = "совпадает"
        else:
            state = "РАЗЛИЧАЕТСЯ"
        lines.append(f"  {str(rel):<60} {state}")
    return lines or ["  файлов калибровки нет ни там, ни там"]


def main() -> int:
    parser = argparse.ArgumentParser(description="Перенос файлов калибровки рук между компьютерами через репозиторий")
    parser.add_argument("action", choices=["export", "import", "status"])
    parser.add_argument("names", nargs="*", help="только эти калибровки (имя файла без .json), по умолчанию все")
    args = parser.parse_args()

    user_root = user_calibration_dir()
    print(f"Папка калибровки на компьютере: {user_root}")
    print(f"Папка в репозитории:            {REPO_DIR}\n")
    if args.action == "status":
        lines = status(user_root, REPO_DIR)
    elif args.action == "export":
        lines = copy_all(user_root, REPO_DIR, args.names) or ["  на компьютере нет файлов калибровки"]
    else:
        lines = copy_all(REPO_DIR, user_root, args.names) or ["  в репозитории нет файлов калибровки"]
    print("\n".join(lines))
    if args.action == "export":
        print("\nДальше: git add calibration_files, git commit, git push.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
