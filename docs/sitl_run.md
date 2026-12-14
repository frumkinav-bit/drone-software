# Запуск наших узлов вместе с симуляцией (PX4 SITL)

Инструкция для совместной проверки с группой моделирования. Наши узлы запускаются на ноутбуке группы
(Windows 11 + WSL2, Ubuntu 24.04), рядом с Gazebo и PX4. Окружение — по `simulation/README.md`
(раздел «Телеметрия и лидар в ROS 2»): ROS 2 Jazzy, Micro XRCE-DDS Agent, `px4_msgs` из ветки `release/1.17` в `~/ros2_ws`.

## Один раз: собрать наш репозиторий

```bash
source ~/simulation/tools/ros_env.sh          # подключает ROS 2 и ~/ros2_ws (там px4_msgs)
cd ~ && git clone https://github.com/frumkinav-bit/drone-software.git
cd ~/drone-software && colcon build --symlink-install
```

Если репозиторий уже есть: `cd ~/drone-software && git pull && colcon build --symlink-install`.
Папку `src/px4_msgs` в нашем репозитории клонировать не нужно: пакет берётся из `~/ros2_ws`.

## Каждый раз: порядок запуска

| Окно | Команда | Что должно появиться |
| --- | --- | --- |
| 1 | `cd ~/simulation && gz sim -r worlds/test_field.sdf` | Gazebo с полигоном |
| 2 | `bash ~/simulation/tools/px4_run.sh`, затем в `pxh>` команды `param set NAV_DLL_ACT 0`, `param set NAV_MC_ALT_RAD 2.0` и `param set EKF2_GPS_CTRL 7` (высота GNSS в фильтре, иначе высота PX4 уходит до 1,7 м) | `Ready for takeoff!`; после этого подождать 2 минуты |
| 3 | `bash ~/simulation/tools/ros_run.sh` | Agent и мост запущены |
| 4 | `bash ~/simulation/tools/check_ros.sh` | темы `/fmu/out/...` и `/lidar/scan` с частотами |
| 5 | наши узлы (ниже) | `autopilot_bridge запущен в режиме px4` и данные |
| 6 | `python3 ~/simulation/tools/mission.py` | маршрут WP1–WP4 и посадка |

**Для проверок лидара** в окне 1 запускать мир без маркеров маршрута: `gz sim -r worlds/test_field_nomarkers.sdf` (остальные шаги те же). В обычных мирах лидар видит шесты маркеров WP1–WP4 как препятствия (`gpu_lidar` берёт и объекты без коллизий), и `OBSTACLE_NEAR` горит на земле до взлёта. Подробнее: `simulation/docs/results_14_dec.md`.

Окно 5:

```bash
source ~/simulation/tools/ros_env.sh
cd ~/drone-software && source install/setup.bash
ros2 launch uav_bringup autopilot_px4.launch.py use_sim_time:=true lidar:=true \
     consider_rc_loss:=false consider_gcs_loss:=false record_bag:=true
```

Параметры: `use_sim_time:=true` — время из `/clock` Gazebo; `lidar:=true` — запустить `lidar_processor`;
`consider_rc_loss:=false` и `consider_gcs_loss:=false` — не считать связь потерянной из-за отсутствия пульта и QGroundControl;
`record_bag:=true` — дополнительно писать rosbag2 в `bags/run` (наши темы, не телеметрию PX4).

## Что смотреть в окне 5 во время полёта

- В первые секунды нет сообщений об ошибках подписки; в журнале появляется файл `telemetry_logs/telemetry_*.csv`.
- `Статус миссии: IDLE -> RUNNING` при взлёте и `RUNNING -> DONE` после посадки (узел `mission_monitor`; при посадке внутри миссии режим остаётся `MISSION`, `DONE` ставится по высоте, см. решение 14).
- Нет постоянного `LINK_LOST`. Если есть, проверьте параметры `consider_rc_loss` и `consider_gcs_loss`.
- Препятствия: `OBSTACLE_NEAR` и `OBSTACLE_CLOSE` появляются рядом с препятствиями полигона; `LIDAR_LOST` быть не должно.

## После посадки: проверка

Остановить окно 5 (`Ctrl+C`), затем:

```bash
cd ~/drone-software
ros2 run uav_telemetry check_telemetry_log telemetry_logs/<файл>.csv
ros2 run uav_telemetry check_mission_log telemetry_logs/<файл>.csv
```

- `check_telemetry_log` — формат журнала, время, диапазоны (описание: `docs/telemetry_format.md`).
- `check_mission_log` — прошёл ли дрон через WP1–WP4 по порядку (допуск — радиус принятия `ACC_RADIUS` из `simulation/tools/route.py`). Если в журнале есть потеря данных и дрон мог пройти точку в пропуске, она помечается «не проверено из-за потери данных» (код выхода 0); ключ `--strict` считает такие точки ошибкой.
  Маршрут берётся из этого же файла, поэтому при его изменении проверка подстраивается сама.

Для группы зрения положение дрона в мире с метками времени симуляции:

```bash
ros2 run uav_telemetry export_pose_enu telemetry_logs/<файл>.csv --out pose_enu.csv
```

Колонки: `t_s` (время симуляции, секунды), `x_east_m`, `y_north_m`, `z_up_m`, `yaw_enu_deg` (0 — на восток, против часовой стрелки).
Время в журнале — время симуляции только при `use_sim_time:=true`; иначе это настоящее время компьютера.
Положение людей группа моделирования берёт из мира Gazebo; рамки на кадрах группа зрения проецирует по `camera_info`.

## Что прислать нам обратно

1. Файл `telemetry_logs/telemetry_*.csv`.
2. Вывод окна 5 (хотя бы первые 30 строк и последние 30) и вывод обеих команд проверки.
3. Если что-то не работает — вывод `ros2 topic list | grep fmu`, `ros2 topic hz /fmu/out/vehicle_status_v1` и первых 20 строк `/tmp/microxrce_agent.log`.

## Если нет данных

| Симптом | Что проверить |
| --- | --- |
| `autopilot_bridge` не получает данные | `ros2 topic list \| grep fmu` — совпадают ли имена с параметрами `topic_*` (в v1.17 есть `_v1`); запущен ли Agent (`ros_run.sh`) |
| тема есть, данных нет | QoS: мост подписывается как `best effort` (`qos_profile_sensor_data`); `ros2 topic echo --qos-reliability best_effort <тема>` |
| `link_state` всегда 0 | флаги `failsafe_flags`: пульт (`manual_control_signal_lost`) и наземная станция (`gcs_connection_lost`); запуск с `consider_rc_loss:=false consider_gcs_loss:=false` |
| `Failed to import px4_msgs` | не подключён `~/ros2_ws`: `source ~/simulation/tools/ros_env.sh` до `source install/setup.bash` |
| время в журнале 1970 года | так и должно быть при `use_sim_time:=true` (секунды симуляции от нуля) |
| в `events_*.csv` `AUTOPILOT_LOST` | PX4 или Agent перестали присылать данные; см. [errors.md](errors.md) |
| `LIDAR_LOST` | идёт ли `/lidar/scan` (`ros2 topic hz /lidar/scan`), запущен ли `ros_run.sh` |

## Что здесь не проверено

Режим `px4` моста `autopilot_bridge` до сих пор запускался только с заглушкой: настоящего PX4 SITL у нас нет.
Таблица `nav_state` → режим полёта и номера команд сверены по документации, но не по живым данным.
Первый совместный запуск покажет, какие поля нужно поправить.
