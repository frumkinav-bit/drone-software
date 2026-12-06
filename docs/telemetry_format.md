# Формат телеметрии

Сообщение `uav_interfaces/msg/Telemetry`, тема `/uav/telemetry`, частота 10 Гц (предложение, согласуется с инженером по автопилоту).
Состав полей соответствует разделу «Требования к телеметрии» технического задания.

## Поля

| Поле | Тип | Единицы | Описание |
| --- | --- | --- | --- |
| header | std_msgs/Header | — | метка времени измерения |
| uav_id | string | — | идентификатор БПЛА, например `uav_01` |
| latitude | float64 | градусы | широта, WGS84 |
| longitude | float64 | градусы | долгота, WGS84 |
| altitude_m | float32 | м | высота над точкой взлёта (в PX4: −z локальной позиции) |
| speed_mps | float32 | м/с | скорость |
| roll_deg | float32 | градусы | крен |
| pitch_deg | float32 | градусы | тангаж |
| yaw_deg | float32 | градусы | курс, 0 = север, по часовой стрелке, 0…360 (как в PX4) |
| battery_voltage_v | float32 | В | напряжение аккумулятора |
| battery_percent | int8 | % | заряд 0–100, `-1` если неизвестен |
| link_state | uint8 | — | 0 нет связи, 1 слабая, 2 нормальная (как определяется — ниже) |
| flight_mode | string | — | режим полёта, список ниже |
| mission_status | string | — | `IDLE`, `RUNNING`, `DONE`, `ABORTED` |
| alerts | string[] | — | коды аварийных событий, пустой список = норма |

## Статус миссии (`mission_status`)

Определяет узел `mission_monitor` по режиму полёта и высоте (`/uav/mission_status`):
`TAKEOFF` или `MISSION` → `RUNNING`; `LAND` у земли (ниже 0,3 м) после `RUNNING` → `DONE`; посадка последним пунктом миссии (режим остаётся `MISSION`): после подъёма выше 1 м и снижения ниже 0,3 м → `DONE` (так садит `mission.py`); `RTL` или ручной режим посреди миссии → `ABORTED`
(и в `alerts` добавляется `MISSION_ABORT`); `HOLD` посреди миссии — пауза, статус не меняется; новый `TAKEOFF` или `MISSION` начинает миссию заново.
Без запущенного `mission_monitor` статус остаётся `IDLE`.

## Режимы полёта (`flight_mode`)

`STABILIZED` (Manual и Stabilized у мультикоптера PX4 — один режим), `ALTITUDE`, `POSITION`, `HOLD`,
`MISSION`, `RTL`, `LAND`, `TAKEOFF`, `OFFBOARD`, `UNKNOWN` (неизвестный номер режима PX4).
Соответствие номерам PX4 — в [autopilot_interface.md](autopilot_interface.md).
В тестовых CSV (`data/test/`) остались старые значения `MANUAL` и `AUTO`: тестовые данные они не портят,
но настоящий автопилот их не выдаёт.

## Состояние связи (`link_state`)

- `0` — PX4 сообщил о потере пульта или наземной станции (флаги `failsafe_flags`);
- `1` — потери нет, но уровень сигнала ниже порога (по умолчанию 30%): порога в PX4 нет, задаём сами;
- `2` — нормальная.

## Система координат

Широта и долгота — WGS84, градусы. Курс — 0 = север, по часовой стрелке (система NED, как в PX4).
Высота — над точкой взлёта. Для данных из Gazebo (ENU) курс пересчитывается: `yaw_deg = 90° − yaw_ENU`.
Подробнее — в `simulation/docs/conventions.md`, раздел 2а.

## Пороги диагностики

Заряд аккумулятора: предупреждение ниже 15%, серьёзная проблема ниже 7% (значения PX4 по умолчанию,
параметры `battery_warn_percent` и `battery_error_percent` узла `diagnostics_node`).
Предупреждения также выдаются для режимов `RTL`, `LAND` и `UNKNOWN`.

## Коды аварийных событий (предложение)

| Код | Когда возникает |
| --- | --- |
| LINK_WEAK | слабый сигнал связи |
| LINK_LOST | потеря связи с наземной системой |
| SENSOR_FAIL | потеря или недостоверность данных датчика |
| LOW_BATTERY | критический заряд аккумулятора |
| ROUTE_BLOCKED | невозможно продолжить маршрут |
| MISSION_ABORT | миссия прервана (статус `ABORTED`: возврат RTL посреди миссии или ручной перехват управления) |
| OBSTACLE_NEAR | препятствие ближе 3 м по данным лидара ([lidar.md](lidar.md)) |
| OBSTACLE_CLOSE | препятствие ближе 1 м по данным лидара |
| LIDAR_LOST | нет данных лидара больше 1 с |
| BAD_DATA | значения от автопилота не прошли проверку (NaN, широта вне ±90°, заряд вне 0…100 и т. п.) |

Все коды, действия и сообщения журнала событий — в [errors.md](errors.md).

## Журнал CSV

Одна строка на сообщение, разделитель запятая, первая строка — заголовки в порядке полей выше.
Время `stamp_iso` в формате ISO 8601 (UTC). Список `alerts` записывается одной ячейкой через точку с запятой.
Пример: `data/test/sample_telemetry.csv` (синтетические данные, не результат реального полёта).
Ещё один пример — `data/test/sample_mission.csv`: взлёт, маршрут WP1–WP4 из `simulation/tools/route.py` и посадка
(создаётся командой `python3 tools/make_mission_sample.py`).

### Проверка журнала

```
ros2 run uav_telemetry check_telemetry_log telemetry_logs/telemetry_XXXX.csv --source data/test/sample_telemetry.csv
```

Проверяются: заголовки, время (не идёт назад, нет пропусков больше 2 с), числа и их диапазоны
(широта, долгота, заряд 0–100, связь 0–2) и, если указан `--source`, совпадение с исходным файлом по числу строк и значениям.
Код возврата 0 — всё в порядке, 1 — найдены проблемы (они перечислены в выводе).

### Проверка полёта по маршруту

```
ros2 run uav_telemetry check_mission_log telemetry_logs/telemetry_XXXX.csv
ros2 run uav_telemetry export_pose_enu telemetry_logs/telemetry_XXXX.csv --out pose_enu.csv
```

`check_mission_log` проверяет, что дрон прошёл через точки WP1–WP4 из `simulation/tools/route.py` по порядку, на высоте маршрута
и с промахом не больше радиуса принятия. `export_pose_enu` переводит журнал в положение дрона в мире Gazebo (x — восток, y — север, z — вверх) с метками времени.
Подробнее — в [sitl_run.md](sitl_run.md).

### Потеря телеметрии

`diagnostics_node` раз в секунду проверяет, приходят ли сообщения. Если тишина дольше `telemetry_timeout_s`
(по умолчанию 3 с), он пишет ошибку `TELEMETRY_LOST` и публикует её в `/diagnostics`; когда данные возобновляются — сообщает об этом.

### Журнал событий

Узел `event_logger` пишет все сообщения узлов из `/rosout` в `telemetry_logs/events_<дата>_<время>.csv`
(колонки `stamp_iso, level, node, message`). Подробнее — в [errors.md](errors.md).

## Надёжность передачи (QoS)

| Что | QoS |
| --- | --- |
| `/uav/telemetry`, `/uav/raw_state` | сейчас reliable (по умолчанию), очередь 10; best effort — после проверки с настоящим PX4 |
| темы `/fmu/out/*` от PX4 | best effort (так их публикует PX4) |
| команды и сервисы миссии | reliable |
| `/diagnostics` | reliable |
