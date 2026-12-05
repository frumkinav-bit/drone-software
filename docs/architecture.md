# Архитектура ПО БПЛА

Программа делится на независимые ROS 2-узлы. Узлы общаются только через темы (topics) и сервисы (services).

| Узел | Назначение | Публикует | Подписан на | Нужен к |
| --- | --- | --- | --- | --- |
| `test_data_player` | читает тестовые данные (CSV), имитирует автопилот | `/uav/raw_state` | — | 2 ноября |
| `autopilot_bridge` | связь с автопилотом (PX4): заглушка и режим px4, перевод данных в наши сообщения, передача команд | `/uav/raw_state`, `/fmu/in/vehicle_command` | `/uav/command`, `/fmu/out/...` | 9 ноября |
| `telemetry_node` | собирает данные в одно сообщение телеметрии | `/uav/telemetry` | `/uav/raw_state`, `/uav/lidar_status` | 2–6 ноября |
| `telemetry_logger` | пишет журнал (CSV, rosbag2) | — | `/uav/telemetry` | 16 ноября |
| `lidar_processor` | обработка данных лидара, диагностика ([lidar.md](lidar.md)) | `/uav/lidar_status` | `/lidar/scan`, `/uav/raw_state` | 23 ноября |
| `mission_monitor` | следит за ходом миссии (IDLE → RUNNING → DONE / ABORTED) по режиму полёта | `/uav/mission_status` | `/uav/raw_state` | 30 ноября |
| `event_logger` | общий журнал событий (CSV) | — | `/rosout` | 7 декабря |
| `diagnostics_node` | ошибки, предупреждения, понятные логи | `/diagnostics` | темы статуса | 7 декабря |

Маршрут в PX4 загружает группа моделирования (`simulation/tools/mission.py`) или QGroundControl, поэтому сервисы `/mission/upload`, `/mission/start`, `/mission/abort` пока не нужны (решение 12 в [decisions.md](decisions.md)).

Запуск вместе с симуляцией — в [sitl_run.md](sitl_run.md), обработка лидара — в [lidar.md](lidar.md).

Интерфейс с автопилотом — в [autopilot_interface.md](autopilot_interface.md). Формат сообщений — в [telemetry_format.md](telemetry_format.md), решения — в [decisions.md](decisions.md), сроки — в [plan.md](plan.md).
