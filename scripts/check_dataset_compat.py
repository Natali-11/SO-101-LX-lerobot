"""Сравнение датасета LeRobot (например, оригинальной SO-101) с нашей рукой на LX.

Скачивается только описание датасета (meta/info.json и meta/stats.json, без видео),
поэтому проверка быстрая и рука для неё не нужна.

Примеры (в окружении conda `lerobot`):
    python scripts\\check_dataset_compat.py --repo-id lerobot/svla_so101_pickplace
    python scripts\\check_dataset_compat.py --repo-id lerobot/svla_so101_pickplace --robot-id my_lx_arm
    python scripts\\check_dataset_compat.py --root путь\\к\\своему\\датасету --robot-id my_lx_arm

Что проверяется:
  1. те же ли суставы и в том же ли порядке в action и observation.state;
  2. похожи ли единицы на наши (градусы от середины хода, захват 0–100 %);
  3. с --robot-id: укладываются ли значения датасета в откалиброванные пределы руки;
  4. какие в датасете камеры (имена, размер) и частота — пригодится для своей записи.
"""

import argparse
import json
import sys
from pathlib import Path

from lerobot_robot_so101_lx import SO101LXFollower, SO101LXFollowerConfig
from lerobot_robot_so101_lx.lx_bus import DEGREES_PER_STEP

GRIPPER_KEY = "gripper.pos"


def _fetch(repo_id: str | None, root: str | None, relpath: str) -> Path:
    """Путь к файлу датасета: на диске (--root) или скачанный с Hugging Face."""
    if root:
        return Path(root) / relpath
    from huggingface_hub import hf_hub_download

    return Path(hf_hub_download(repo_id, relpath, repo_type="dataset"))


def load_meta(repo_id: str | None, root: str | None) -> tuple[dict, dict, str]:
    """Описание датасета, статистика и откуда она взята (или почему её нет)."""
    info = json.loads(_fetch(repo_id, root, "meta/info.json").read_text(encoding="utf-8"))
    try:
        stats = json.loads(_fetch(repo_id, root, "meta/stats.json").read_text(encoding="utf-8"))
        if stats.get("action", {}).get("min") is not None:
            return info, stats, "meta/stats.json"
        reason = "в meta/stats.json нет статистики action"
    except Exception as e:
        reason = f"meta/stats.json не получен ({type(e).__name__})"

    # Запасной путь: посчитать пределы прямо по записанным действиям первого файла данных.
    try:
        import pyarrow.parquet as pq
    except ImportError:
        return info, {}, f"{reason}; для расчёта по данным нужен pyarrow: pip install pyarrow"
    data_path = info.get("data_path", "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet")
    try:
        relpath = data_path.format(chunk_index=0, file_index=0, episode_chunk=0, episode_index=0)
        rows = pq.read_table(_fetch(repo_id, root, relpath), columns=["action"]).column("action").to_pylist()
    except Exception as e:
        return info, {}, f"{reason}; файл данных не прочитан ({type(e).__name__}: {e})"
    if not rows:
        return info, {}, f"{reason}; файл данных пуст"
    columns = list(zip(*rows))
    stats = {"action": {"min": [min(c) for c in columns], "max": [max(c) for c in columns]}}
    return info, stats, f"{relpath} ({len(rows)} шагов; {reason})"


def compare_names(title: str, theirs: list[str] | None, ours: list[str]) -> bool:
    if theirs is None:
        print(f"  {title}: в датасете нет имён суставов — сравнить нельзя")
        return False
    if theirs == ours:
        print(f"  {title}: совпадает ({len(ours)} суставов, тот же порядок)")
        return True
    if sorted(theirs) == sorted(ours):
        print(f"  {title}: те же суставы, но ДРУГОЙ порядок\n    у них: {theirs}\n    у нас: {ours}")
        return False
    print(f"  {title}: НЕ совпадает")
    print(f"    нет у нас:     {[n for n in theirs if n not in ours]}")
    print(f"    нет в датасете: {[n for n in ours if n not in theirs]}")
    return False


def our_limits(robot: SO101LXFollower) -> dict[str, tuple[float, float]]:
    limits = {}
    for motor, cal in robot.calibration.items():
        if motor == "gripper":
            limits[f"{motor}.pos"] = (0.0, 100.0)
        else:
            half = (cal.range_max - cal.range_min) / 2 * DEGREES_PER_STEP
            limits[f"{motor}.pos"] = (-half, half)
    return limits


def main() -> int:
    parser = argparse.ArgumentParser(description="Совместимость датасета LeRobot с рукой SO-101 на LX")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--repo-id", help="датасет на Hugging Face, например lerobot/svla_so101_pickplace")
    source.add_argument("--root", help="папка датасета на диске")
    parser.add_argument("--robot-id", help="id калибровки руки, чтобы сравнить диапазоны углов")
    args = parser.parse_args()

    robot = SO101LXFollower(SO101LXFollowerConfig(port="не используется", id=args.robot_id or "compat_check"))
    ours = list(robot.action_features)

    info, stats, stats_source = load_meta(args.repo_id, args.root)
    features = info.get("features", {})
    print(f"Датасет: {args.repo_id or args.root}")
    print(f"  тип робота: {info.get('robot_type')}, частота: {info.get('fps')} Гц, "
          f"эпизодов: {info.get('total_episodes')}, формат: {info.get('codebase_version')}")

    print("\n1. Суставы")
    action_names = features.get("action", {}).get("names")
    state_names = features.get("observation.state", {}).get("names")
    ok_action = compare_names("action", action_names, ours)
    ok_state = compare_names("observation.state", state_names, ours)

    print("\n2. Единицы (по пределам action)")
    units_ok = None
    if not stats.get("action") or not action_names:
        print(f"  не определить: {stats_source}")
    else:
        print(f"  источник: {stats_source}")
        mins, maxs = stats["action"]["min"], stats["action"]["max"]
        body = [i for i, n in enumerate(action_names) if n != GRIPPER_KEY]
        biggest = max(max(abs(mins[i]), abs(maxs[i])) for i in body) if body else 0
        if biggest > 100.5:
            print(f"  суставы до {biggest:.0f} — это градусы, как у нас")
            units_ok = True
        else:
            print(f"  все суставы в пределах ±{biggest:.0f}: это могут быть и градусы, и условные −100…100\n"
                  "  (старые записи SO-101 с use_degrees=false). Уточните в описании датасета.")
        if GRIPPER_KEY in action_names:
            i = action_names.index(GRIPPER_KEY)
            print(f"  захват: {mins[i]:.0f}…{maxs[i]:.0f} (у нас 0–100 %)")

        if robot.calibration:
            print(f"\n3. Диапазоны против калибровки '{args.robot_id}'")
            limits = our_limits(robot)
            print(f"  {'сустав':<17}{'датасет':>16}{'наша рука':>16}")
            outside = []
            for i, name in enumerate(action_names):
                if name not in limits:
                    continue
                lo, hi = limits[name]
                flag = ""
                if mins[i] < lo - 1 or maxs[i] > hi + 1:
                    flag = "  <- выходит за пределы"
                    outside.append(name)
                print(f"  {name:<17}{mins[i]:>7.0f} …{maxs[i]:>6.0f}{lo:>8.0f} …{hi:>6.0f}{flag}")
            if outside:
                print("  Значения за пределами наша рука обрежет по упорам: движение будет повторено не полностью.")
        elif args.robot_id:
            print(f"\n3. Калибровки '{args.robot_id}' не найдено — диапазоны не сравнить")

    print("\n4. Камеры")
    cameras = {k: v.get("shape") for k, v in features.items() if k.startswith("observation.images.")}
    if cameras:
        for key, shape in cameras.items():
            print(f"  {key.removeprefix('observation.images.')}: {shape}")
    else:
        print("  камер нет")

    print("\nИтог:", end=" ")
    if not (ok_action and ok_state):
        print("суставы не совпадают — данные несовместимы без переделки.")
        return 1
    if units_ok:
        print("суставы и единицы совпадают — формат данных совместим с нашей рукой.")
        return 0
    print("суставы совпадают, но единицы НЕ подтверждены — см. пункт 2.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
