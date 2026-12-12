#!/usr/bin/env bash
# Приёмочная проверка ПО одной командой: сборка, автотесты, четыре демо и проверка журналов.
# Запускать в Dev Container из корня репозитория:
#   bash scripts/demo_check.sh          # со сборкой (≈ 4–5 минут)
#   bash scripts/demo_check.sh --fast   # без сборки, если уже собрано (≈ 3 минуты)
# На экран выходят только строки PASS/FAIL; весь вывод ROS и тестов пишется в telemetry_logs/demo_check_report.txt.

cd "$(dirname "$0")/.." || exit 1
FAST=0
[ "${1:-}" = "--fast" ] && FAST=1

if ! command -v ros2 > /dev/null 2>&1 || ! command -v colcon > /dev/null 2>&1; then
  echo "Не найдены ros2 и colcon. Скрипт запускается внутри Dev Container (терминал VS Code, приглашение ubuntu@...), а не в терминале Mac."
  exit 1
fi

mkdir -p telemetry_logs
MARK=$(mktemp)
REPORT=telemetry_logs/demo_check_report.txt
: > "$REPORT"
PASS=0
FAIL=0

say() { echo "$@" | tee -a "$REPORT"; }
ok()  { say "  [PASS] $1"; PASS=$((PASS + 1)); }
bad() { say "  [FAIL] $1"; FAIL=$((FAIL + 1)); }
# check "описание" команда ...  — PASS, если команда завершилась с кодом 0
check() { local d="$1"; shift; if "$@" >> "$REPORT" 2>&1; then ok "$d"; else bad "$d"; fi; }
# newest телеметрия|events — самый свежий журнал, созданный после начала текущего демо (старые журналы не берём)
newest() { find telemetry_logs -maxdepth 1 -name "$1_*.csv" -newer "$MARK" 2>/dev/null | sort | tail -1; }
rows() { if [ -f "$1" ]; then echo $(( $(wc -l < "$1") - 1 )); else echo 0; fi; }
has() { grep -q -E "$1" "$2" 2>/dev/null; }
# run_demo секунды launch-файл [аргументы] — запускает демо и останавливает его по таймеру (как Ctrl+C)
run_demo() { local secs="$1"; shift; touch "$MARK"; sleep 1; timeout -s INT -k 10 "$secs" ros2 launch uav_bringup "$@" >> "$REPORT" 2>&1; }

say "Проверка ПО drone-software, $(date '+%Y-%m-%d %H:%M')"

if [ "$FAST" -eq 0 ]; then
  say "== 1. Сборка (подожди 1–2 минуты)"
  check "colcon build" colcon build --symlink-install
fi
if [ -f install/setup.bash ]; then
  # shellcheck disable=SC1091
  source install/setup.bash
else
  say "Нет install/setup.bash: запусти без ключа --fast"
  exit 1
fi

say "== 2. Автотесты"
for p in uav_telemetry uav_autopilot uav_lidar; do
  check "pytest $p" bash -c "cd src/$p && python3 -m pytest test -q -p no:cacheprovider"
done

say "== 3. Демо: тестовые данные → телеметрия → журнал (≈ 15 с)"
run_demo 22 telemetry_demo.launch.py csv_path:=data/test/sample_telemetry.csv
T=$(newest telemetry)
check "записано 12 строк" test "$(rows "$T")" -eq 12
check "журнал совпадает с исходными данными" ros2 run uav_telemetry check_telemetry_log "$T" --source data/test/sample_telemetry.csv

say "== 4. Демо: полёт по маршруту, статус миссии (≈ 35 с)"
run_demo 42 telemetry_demo.launch.py csv_path:=data/test/sample_mission.csv
T=$(newest telemetry)
E=$(newest events)
check "записано 32 строки" test "$(rows "$T")" -eq 32
check "формат, время и диапазоны журнала" ros2 run uav_telemetry check_telemetry_log "$T"
check "статус миссии IDLE -> RUNNING" has "IDLE -> RUNNING" "$E"
check "статус миссии RUNNING -> DONE" has "RUNNING -> DONE" "$E"
check "маршрут WP1–WP4 пройден по порядку" ros2 run uav_telemetry check_mission_log "$T"
check "экспорт положения ENU" bash -c "ros2 run uav_telemetry export_pose_enu '$T' --out telemetry_logs/pose_enu_demo.csv && test \$(wc -l < telemetry_logs/pose_enu_demo.csv) -gt 1"

say "== 5. Демо: данные с ошибками (≈ 10 с)"
run_demo 20 telemetry_demo.launch.py csv_path:=data/test/sample_faults.csv
T=$(newest telemetry)
E=$(newest events)
check "BAD_DATA в журнале телеметрии" has "BAD_DATA" "$T"
check "BAD_DATA в журнале событий" has "BAD_DATA" "$E"

say "== 6. Демо: лидар (≈ 35 с)"
run_demo 42 lidar_demo.launch.py
T=$(newest telemetry)
check "тревога OBSTACLE_* в телеметрии" has "OBSTACLE_" "$T"
check "LIDAR_LOST после пропажи скана" has "LIDAR_LOST" "$T"

say "== 7. Журнал настоящего PX4 SITL (11.12): потеря данных"
check "WP3 и WP4 помечены как не проверенные из-за потери данных" bash -c "ros2 run uav_telemetry check_mission_log data/test/sitl_run_20261211.csv | grep -q 'Не проверено из-за потери данных: WP3, WP4'"

say "=================================="
say "ИТОГО: PASS=$PASS, FAIL=$FAIL"
if [ "$FAIL" -eq 0 ]; then
  say "Все проверки пройдены."
else
  say "Есть замечания. Подробности: $REPORT"
fi
[ "$FAIL" -eq 0 ]
