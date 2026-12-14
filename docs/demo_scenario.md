# Сценарий демонстрации программной части (приёмка 14 декабря)

Длительность ≈ 10 минут. Всё выполняется в Dev Container, из корня репозитория, после `colcon build --symlink-install` и `source install/setup.bash`.
Реальных полётов нет: показываем тестовые данные, искусственный скан лидара и результаты запуска PX4 SITL вместе с группой моделирования.

## За день до показа

```bash
git checkout main && git pull
bash scripts/demo_check.sh
```

Скрипт собирает ПО, гоняет автотесты и четыре демо, проверяет журналы и в конце печатает `ИТОГО: PASS=…, FAIL=0`. Подробный вывод лежит в `telemetry_logs/demo_check_report.txt`.
Если есть `FAIL`, разбираем до показа. Перед самой демонстрацией достаточно `bash scripts/demo_check.sh --fast` (без сборки).

## Ход демонстрации

| Время | Что показываем | Команда | Что должно быть видно |
| --- | --- | --- | --- |
| 0:00 | Архитектура: узлы, темы, форматы | открыть [architecture.md](architecture.md) | цепочка `autopilot_bridge → telemetry_node → журнал`, лидар и диагностика сбоку |
| 1:30 | Телеметрия и статус миссии | `ros2 launch uav_bringup telemetry_demo.launch.py csv_path:=data/test/sample_mission.csv` | `Статус миссии: IDLE -> RUNNING` на взлёте, `RUNNING -> DONE` после посадки; по `LAND` в конце пойдёт WARN |
| | во втором терминале | `ros2 topic hz /uav/telemetry` | частота ≈ 1 Гц |
| 3:00 | Проверка журнала | `ros2 run uav_telemetry check_telemetry_log $(ls -t telemetry_logs/telemetry_*.csv \| head -1)` | «проблем не найдено» |
| 3:30 | Проверка маршрута по журналу | `ros2 run uav_telemetry check_mission_log $(ls -t telemetry_logs/telemetry_*.csv \| head -1)` | все точки WP1–WP4 пройдены по порядку |
| 4:00 | Положение для группы зрения | `ros2 run uav_telemetry export_pose_enu $(ls -t telemetry_logs/telemetry_*.csv \| head -1) --out telemetry_logs/pose_enu_demo.csv` | файл с x, y, z, курсом в ENU |
| 4:30 | Обработка ошибок | `ros2 launch uav_bringup telemetry_demo.launch.py csv_path:=data/test/sample_faults.csv` | `BAD_DATA` в `telemetry_*.csv`, пояснения в `events_*.csv`; значения не подменяются |
| 6:00 | Лидар | `ros2 launch uav_bringup lidar_demo.launch.py` | стена приближается до 0,8 м: `OBSTACLE_NEAR`, затем `OBSTACLE_CLOSE`; на 25-й секунде `LIDAR_LOST` |
| 7:30 | Результат запусков PX4 SITL (6 и 11 декабря); группа моделирования показывает то же в своей демонстрации ([demo_14_dec.md](../simulation/docs/demo_14_dec.md)) | `ros2 run uav_telemetry check_mission_log data/test/sitl_run_20261211.csv`; события запуска: `simulation/results/loss_of_link_20261211/events_20261211_171146.csv` | запуск 11.12 с остановкой Agent на 10 с: WP1 и WP2 пройдены, WP3 и WP4 «не проверено из-за потери данных»; в журнале событий `AUTOPILOT_LOST` 17:13:18, «Данные PX4 снова приходят» 17:13:36, `RUNNING -> DONE` 17:13:47; запуск 6.12: WP1–WP4 пройдены, промахи 0,14–0,22 м |
| 9:00 | Что не проверено | открыть [limitations.md](limitations.md) | честный список: `AUTOPILOT_LOST` на PX4, перезапуск узлов, реальное железо |
| 9:30 | Что передаём 15 декабря | список ниже | код, инструкции, тесты, ограничения |

Каждое демо останавливаем через `Ctrl+C`, когда данные закончились (в конце `diagnostics_node` пишет `TELEMETRY_LOST`: данные кончились, это ожидаемо).

## Что передаём 15 декабря

| Артефакт | Где лежит |
| --- | --- |
| Исходный код ПО (версия 1.0.0) | репозиторий, тег `v1.0.0` |
| Инструкции запуска | [README.md](../README.md), [run_demo.md](run_demo.md), [sitl_run.md](sitl_run.md), этот файл |
| Тесты и приёмочный скрипт | `src/*/test`, `scripts/demo_check.sh`, CI на GitHub |
| Форматы и интерфейсы | [telemetry_format.md](telemetry_format.md), [autopilot_interface.md](autopilot_interface.md), [lidar.md](lidar.md), [errors.md](errors.md) |
| Известные ограничения и план на следующий семестр | [limitations.md](limitations.md), [../CHANGELOG.md](../CHANGELOG.md) |

## Если что-то пошло не так

| Симптом | Что делать |
| --- | --- |
| `ros2: command not found` | `source install/setup.bash` |
| `package 'uav_bringup' not found` | `colcon build --symlink-install`, затем `source install/setup.bash` |
| Нет строк `Статус миссии` | проверь, что `csv_path:=data/test/sample_mission.csv`; в стандартном демо режимы другие |
| Сборка ругается на старые файлы | `rm -rf build install log`, повторить сборку |
| Демо не останавливается | `Ctrl+C`, при необходимости ещё раз |
