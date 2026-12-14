# Пакет сдачи программной части (15 декабря 2026)

Версия **v1.0.2** (тег на `main`). Реальные полёты не выполнялись: проверены стенд с тестовыми данными и PX4 SITL.

## Что передаём

| Артефакт | Где лежит |
| --- | --- |
| Исходный код (5 пакетов ROS 2) | `src/`: `uav_interfaces`, `uav_telemetry`, `uav_autopilot`, `uav_lidar`, `uav_bringup` |
| Инструкции запуска | [README.md](../README.md), [run_demo.md](run_demo.md), [sitl_run.md](sitl_run.md), [demo_scenario.md](demo_scenario.md) |
| Тесты | `src/*/test` (113 автотестов без ROS), CI на GitHub Actions, приёмочный скрипт `scripts/demo_check.sh` |
| Форматы и интерфейсы | [telemetry_format.md](telemetry_format.md), [autopilot_interface.md](autopilot_interface.md), [lidar.md](lidar.md), [errors.md](errors.md), [architecture.md](architecture.md) |
| Цифровая модель и результаты симуляции (группа моделирования, v0.8) | `simulation/`: [HANDOVER.md](../simulation/HANDOVER.md), [results_14_dec.md](../simulation/docs/results_14_dec.md), [demo_14_dec.md](../simulation/docs/demo_14_dec.md), `simulation/results/` |
| Решения | [decisions.md](decisions.md) (решения 1–20) |
| Результаты проверок | запуски PX4 SITL 6 и 11 декабря (раздел «Проверено» в [limitations.md](limitations.md)), `data/test/sitl_run_20261211.csv` |
| Ограничения и план на следующий семестр | [limitations.md](limitations.md), [next_semester.md](next_semester.md), [../CHANGELOG.md](../CHANGELOG.md) |

## Как проверить за 5 минут

В Dev Container из корня репозитория: `bash scripts/demo_check.sh`. Ожидаемо: `ИТОГО: PASS=17, FAIL=0` (сборка, автотесты, четыре демо, проверка журналов, журнал настоящего SITL).

## Ключевые ограничения

Полный список в [limitations.md](limitations.md). Главное: не проверены перезапуск узлов при реальном падении, статус `ABORTED` на PX4, потеря GPS и лидара на PX4, работа на реальном железе; курс PX4 в симуляции смещён на 14–28° (причина не найдена), высота исправлена параметром, проверен один запуск; пороги лидара и правила статуса миссии ждут подтверждения автопилота.
