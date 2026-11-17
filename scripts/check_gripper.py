"""Проверка захвата и его защиты от перегрева на настоящей руке.

Пример (из корня репозитория, в окружении conda `lerobot`):
    python scripts\\check_gripper.py --port COM4 --id my_lx_arm
    python scripts\\check_gripper.py --port COM4 --id my_lx_arm --target 100

Скрипт несколько секунд подряд, как при телеуправлении, командует захвату ехать
в --target (в процентах: 0 — один край откалиброванного хода, 100 — другой)
и печатает, где губки и что реально отправлено мотору. Остальные суставы
держат положение. Потом захват возвращается в исходное положение.

Если захват при этом раскрывается, а не закрывается, запустите с другим --target
(0 вместо 100 или наоборот).

Проверка защиты: положите между губками мягкий нехрупкий предмет (ластик).
Губки упрутся, и примерно через 0,5 с защита должна включиться: «отправлено»
станет чуть дальше «положения», а не равным --target.
"""

import argparse
import sys
import time

from lerobot_robot_so101_lx import SO101LXFollower, SO101LXFollowerConfig

KEY = "gripper.pos"


def main() -> int:
    parser = argparse.ArgumentParser(description="Проверка захвата и защиты от перегрева")
    parser.add_argument("--port", required=True, help="порт, например COM4")
    parser.add_argument("--id", required=True, help="то же имя, что в lerobot-calibrate --robot.id")
    parser.add_argument("--target", type=float, default=0.0, help="куда закрывать, %% (0 или 100)")
    parser.add_argument("--seconds", type=float, default=4.0, help="сколько держать команду, с")
    parser.add_argument("--fps", type=float, default=25.0, help="частота цикла, Гц")
    args = parser.parse_args()

    robot = SO101LXFollower(SO101LXFollowerConfig(port=args.port, id=args.id))
    if KEY not in robot.action_features:
        print("В конфиге нет сустава gripper. Проверьте, что стоят файлы для 6 моторов.")
        return 1
    if not robot.is_calibrated:
        print(f"Нет калибровки для id '{args.id}'. Сначала lerobot-calibrate.")
        return 1

    robot.connect(calibrate=False)
    try:
        hold = robot.get_observation()
        start = hold[KEY]
        print(f"Захват сейчас: {start:.0f} %. Команда: ехать в {args.target:.0f} % в течение {args.seconds:.0f} с.")
        input("Придержите руку, при желании вложите предмет между губками и нажмите ENTER (Ctrl+C — отмена)...")

        print(f"\n{'время, с':>8} {'положение, %':>13} {'отправлено, %':>14}  защита")
        period = 1.0 / args.fps
        t0 = time.perf_counter()
        next_print = 0.0
        triggered_at = None
        while (elapsed := time.perf_counter() - t0) < args.seconds:
            cycle_start = time.perf_counter()
            obs = robot.get_observation()
            action = dict(hold)
            action[KEY] = args.target
            sent = robot.send_action(action)
            active = robot._gripper_squeeze_dir != 0
            if active and triggered_at is None:
                triggered_at = elapsed
            if elapsed >= next_print:
                print(f"{elapsed:8.2f} {obs[KEY]:13.1f} {sent[KEY]:14.1f}  {'ВКЛЮЧЕНА' if active else '-'}")
                next_print += 0.25
            time.sleep(max(0.0, period - (time.perf_counter() - cycle_start)))

        final = robot.get_observation()[KEY]
        print()
        if triggered_at is not None:
            print(f"Защита включилась через {triggered_at:.2f} с: захват упёрся на {final:.0f} %.")
        elif abs(final - args.target) <= 5:
            print(f"Захват свободно дошёл до {final:.0f} %, защите срабатывать было не нужно.")
        else:
            print(f"Захват остановился на {final:.0f} %, не дойдя до цели, но защита НЕ включилась — пришлите этот вывод.")

        print(f"Возвращаю захват в {start:.0f} %...")
        back = dict(hold)
        back[KEY] = start
        for _ in range(int(args.fps * 1.5)):
            robot.get_observation()
            robot.send_action(back)
            time.sleep(period)
        return 0
    finally:
        try:
            input("\nПридержите руку и нажмите ENTER — моторы будут отпущены...")
        finally:
            robot.disconnect()


if __name__ == "__main__":
    sys.exit(main())
