# Проект: SO-101 на сервоприводах LewanSoul LX + LeRobot

## Цель
Повторить роборуку SO-101 (Hugging Face LeRobot) как можно ближе к оригиналу,
но на сервоприводах LewanSoul LX вместо Feetech STS3215, и пользоваться
инструментами LeRobot: телеуправление, запись датасетов, обучение и запуск политик.

## Железо
- 6 сервоприводов LewanSoul LX (шина TTL, 115200, шкала 0–1000 = 0–240°, 1 шаг ≈ 0,24°).
  ID: 1 shoulder_pan, 2 shoulder_lift, 3 elbow_flex, 4 wrist_flex, 5 wrist_roll, 6 gripper.
- Плата LewanSoul подключается по USB, в Windows это COM-порт (не /dev/ttyUSB0).
- Новые сервоприводы имеют ID = 1. ID назначать строго по одному мотору на шине.
- Питание сервоприводов отдельно от USB. Блок даёт 8,4 В (одно время было 9,4 В —
  проверить маркировку моторов, для не-HV версий предел 8,4 В).
- Плата в лаборатории — COM4.
- Leader-рука: проект open-source-leader-arm
  (https://github.com/Matheshwaranpitchai/open-source-leader-arm, Apache 2.0):
  6 энкодеров AS5600 + мультиплексор TCA9548A + ESP32. Прошивка firmware.ino из того
  проекта без изменений; их плагин encoder_leader НЕ используем (у него единицы
  −100…100 по пределам MuJoCo, не совпадают с нашим follower).

## Программное окружение (Windows)
- Глобальный Python 3.13: на нём работает `lx_setup.py` (pyserial стоит).
- Conda-окружение `lerobot` (Miniforge), Python 3.12, `lerobot` 0.6.2 установлен
  из исходников в режиме editable: клон в `C:\Users\pomol\lerobot`,
  коммит 772bc21 (`pip install -e ".[feetech]"`). Не делать там `git pull` без нужды.
- Не ставить `lerobot[all]`: зависимость `placo` не собирается на Windows.
- В cmd использовать двойные кавычки в командах pip.
- Работающий код протокола LX: папка `LewanSoul-master/src`
  (`lx_setup.py`: info / assign / test / set_pos / set_temp_limit / reset / scan).

## Устройство драйвера (пакет `lerobot_robot_so101_lx`)
Шина LeRobot (`SerialMotorsBus`) работает через rustypot, а rustypot 1.13.1
поддерживает только Feetech и Dynamixel, поэтому от неё не наследуемся.
1. `lx_bus.py` — `LXBus`, тонкая обёртка над `lewansoul_lx16a.py` (копия из
   `LewanSoul-master/src`): read_positions(), write_positions(),
   enable_torque(), disable_torque(). Сырые шаги 0–1000. Позиция читается
   одним обращением к порту (быстрее, чем через библиотеку).
2. `so101_lx_follower.py` — `SO101LXFollower(Robot)`, тип `so101_lx_follower`.
   Суставы в градусах (0° в середине откалиброванного диапазона), захват 0–100 %.
   Защиты в send_action: обрезка по калибровке, max_relative_target, предел
   скорости 180°/с, защита захвата от перегрева (если губки упёрлись дольше 0,5 с,
   цель подтягивается к фактическому положению).
3. Калибровка — штатный файл LeRobot (`MotorCalibration`): range_min, range_max
   в шагах; drive_mode = 1 разворачивает сустав; homing_offset не используется.
   В моторы ничего не пишется. Файл: %USERPROFILE%\.cache\huggingface\lerobot\
   calibration\robots\so101_lx_follower\<id>.json
4. Саму библиотеку LeRobot не правим. `lerobot-setup-motors` не поддерживается:
   ID назначаются через `scripts/center_motors.py --set-id`.
5. `so101_encoder_leader.py` — `SO101EncoderLeader(Teleoperator)`, тип
   `so101_encoder_leader`. Читает строки ESP32, отдаёт действия сразу в единицах
   follower. Калибровка по двум одинаковым позам обеих рук (нужен откалиброванный
   follower): для суставов только направление (масштаб 1°=1°), для захвата —
   линейная связь рукоятка → проценты. Хранится в своём JSON, делается один раз.
Имена суставов как в SO-101: shoulder_pan, shoulder_lift, elbow_flex,
wrist_flex, wrist_roll, gripper; ключи действий вида "shoulder_pan.pos".

## Скрипты
- `scripts/center_motors.py` — назначить ID (`--set-id`), выставить моторы на 500
  и держать, пока надеваются качалки.
- `scripts/check_bus.py` — связь с моторами и частота цикла (`--write`).
- `scripts/check_robot.py` — сдвиг одного сустава (`--joint`) и сравнение с командой.
- `scripts/check_gripper.py` — захват в настоящем цикле, проверка защиты от перегрева.
- `scripts/check_dataset_compat.py` — сравнить датасет LeRobot (оригинальной SO-101 или свой)
  с нашей рукой: суставы, порядок, единицы, диапазоны против калибровки, камеры.
- Тесты без железа: `python -m pytest tests` (имитация моторов в `tests/test_lx_bus.py`).

## Сборка руки (правило)
Мотор на 500 → сустав в середине своего хода → надеть качалку. Тогда весь ход
сустава помещается в шкалу мотора (240°). Признак ошибки: в калибровке у сустава
с упорами range_min = 0 или range_max = 1000.

## Состояние
- Проверено на 5 моторах (без захвата): шина, калибровка, движение wrist_flex
  совпало с командой (ошибка < 1°). Частота: чтение 32 мс, чтение+запись 37 мс
  → 27 Гц на 5 моторах; на 6 ожидается ~22 Гц.
- Найдено: качалка shoulder_lift стояла со сдвигом (калибровка давала 0–700, потом
  ложные 0–1000), elbow_flex у края шкалы. Решение — пересборка с центровкой.
- Пересборка с центровкой: калибровка 6 моторов без выходов за шкалу у суставов
  с упорами. Захват: 0 % = открыт при drive_mode 0 — решено перевернуть (drive_mode 1).
- Не проверено на железе: защита захвата, быстрое чтение позиции в LXBus, leader
  (на имитации проходят lerobot-calibrate и lerobot-teleoperate).

## Ближайшие шаги
1. Захват: drive_mode 1 в калибровке, `check_gripper.py` без предмета и с ластиком.
2. Частота с 6 моторами (`check_bus.py`); телеуправление запускать с `--fps=20` или 25.
3. Leader: собрать, прошить firmware.ino, проверить монитор порта (6 чисел в строке).
4. Калибровка leader:
   `lerobot-calibrate --teleop.type=so101_encoder_leader --teleop.port=COMx --teleop.id=my_leader
    --teleop.follower_port=COM4 --teleop.follower_id=my_lx_arm`
5. `lerobot-teleoperate --robot.type=so101_lx_follower --robot.port=COM4 --robot.id=my_lx_arm
    --teleop.type=so101_encoder_leader --teleop.port=COMx --teleop.id=my_leader --fps=20`
6. Камеры (2 USB-камеры, 640×480, 30 fps), затем `lerobot-record`.
7. ML: начать с ACT на своих ~50 эпизодах, затем дообучение SmolVLA.
   ACT в LeRobot требует хотя бы одну камеру. Обучение — не на ноутбуке
   (i5-1235U, Iris Xe, нет NVIDIA): Kaggle / Colab / GPU в вузе; запуск ACT на ноутбуке.
