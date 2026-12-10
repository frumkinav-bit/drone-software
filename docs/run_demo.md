# Запуск демо: тестовые данные → телеметрия → журнал

Все команды выполняются внутри Dev Container, из корня репозитория.

```bash
colcon build                                        # собрать все пакеты
source install/setup.bash                           # подключить собранное
ros2 launch uav_bringup telemetry_demo.launch.py    # запустить три узла
```

Во втором терминале (после `source install/setup.bash`):

```bash
ros2 topic echo /uav/telemetry     # смотреть телеметрию
ros2 topic hz /uav/telemetry       # проверить частоту
```

Команда автопилоту (заглушка `autopilot_bridge` пишет её в журнал, автопилоту ничего не уходит):

```bash
ros2 topic pub --once /uav/command uav_interfaces/msg/Command "{command: 2}"   # 2 = взлёт
```

Подробнее про команды и про режим с настоящим PX4 — в [autopilot_interface.md](autopilot_interface.md).

Результат: файл `telemetry_logs/telemetry_ГГГГММДД_ЧЧММСС.csv` со строками телеметрии.
Узел `test_data_player` отправляет 1 строку в секунду (параметр `rate_hz`) и останавливается, когда данные закончились.

Другой файл или скорость: `ros2 launch uav_bringup telemetry_demo.launch.py csv_path:=data/test/my.csv rate_hz:=10.0`
(число для `rate_hz` пишем с точкой, например `10.0`).

Всё сразу (сборка, тесты, четыре демо, проверка журналов): `bash scripts/demo_check.sh` (подробнее в [demo_scenario.md](demo_scenario.md)).

## Запись и проверка журнала

После демо в папке `telemetry_logs/` появится файл `telemetry_<дата>_<время>.csv`. Проверка:

```
ros2 run uav_telemetry check_telemetry_log telemetry_logs/<файл>.csv --source data/test/sample_telemetry.csv
```

Полёт по маршруту моделирования: `csv_path:=data/test/sample_mission.csv` (в терминале появятся строки `Статус миссии: IDLE -> RUNNING` на взлёте и `RUNNING -> DONE` после посадки).
Дополнительно записать всё в rosbag2: `record_bag:=true` (папка `bags/run`; воспроизведение — `ros2 bag play bags/run`).

## Демо ошибок

`ros2 launch uav_bringup telemetry_demo.launch.py csv_path:=data/test/sample_faults.csv` — данные с намеренными ошибками.
Результат: код `BAD_DATA` в `telemetry_*.csv` и пояснения в `events_*.csv`. Описание — в [errors.md](errors.md).

## Демо лидара

`ros2 launch uav_bringup lidar_demo.launch.py` — то же демо плюс искусственный скан лидара и узел `lidar_processor`.
Подробности и ожидаемые сообщения — в [lidar.md](lidar.md).

## Сообщение RawState

`/uav/raw_state` — состояние от автопилота. Поля те же, что в `Telemetry`, но без `uav_id` и `mission_status`:
их добавляет `telemetry_node`. `mission_status` задаёт узел `mission_monitor` по режиму полёта (см. [telemetry_format.md](telemetry_format.md)).

## Ограничения

- QoS для тем `/uav/*` сейчас по умолчанию (reliable); для тем PX4 `/fmu/out/*` мост уже использует best effort.
- Данные в `data/test/` синтетические.
- Тесты: `python3 -m pytest src/uav_autopilot/test src/uav_telemetry/test src/uav_lidar/test` (чтение CSV, диагностика, проверка журнала, обработка лидара).
