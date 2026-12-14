# Результаты запусков (сохранены для сдачи и резервного показа)

| Папка | Что это |
|---|---|
| `run_20261213/` | Сценарий «старт — маршрут — запись — завершение» (`scenario.sh`), версия 0.7.4, с истиной Gazebo: `summary.txt`, `compare.txt` |
| `run_20261213_gpsctrl7/` | Тот же сценарий после `param set EKF2_GPS_CTRL 7` (16:15): `summary.txt`, `compare.txt` (compare_expected.py версии 0.8, высота по истине) |
| `loss_of_link_20261211/` | Совместный запуск с ПО программистов (ветка main, v1.0.0): остановка Micro XRCE-DDS Agent в полёте на 10 с. `events_*.csv` (AUTOPILOT_LOST и восстановление), `telemetry_*.csv`, `bag_run.zip` (rosbag2 запуска) |

Кадры и эталон для группы КЗ (`for_CV.zip`) в архив не входят: лежат в `~/simulation/scenario_out/run_20261213_154430/` (33 МБ) и `run_20261213_161533/` (21 МБ).
Сводка по всем запускам — `docs/results_14_dec.md`.
