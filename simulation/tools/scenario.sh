#!/usr/bin/env bash
# Сценарий 30 ноября: старт -> маршрут -> зависание над людьми (10 и 20 м) -> запись -> завершение.
# Одной командой запускает запись, миссию и итоговый отчёт.
#
# Окно 1:  cd ~/simulation && gz sim -r worlds/test_field_cv.sdf
# Окно 2:  bash ~/simulation/tools/px4_run.sh
#          pxh> param set NAV_DLL_ACT 0
#          pxh> param set NAV_MC_ALT_RAD 2.0
#          pxh> param set EKF2_GPS_CTRL 7     (высота GNSS в фильтре; затем подождать 2 минуты)
#          дождаться "Ready for takeoff!"
# Окно 3:  bash ~/simulation/tools/ros_run.sh
# Окно 4:  bash ~/simulation/tools/scenario.sh
#
# Результат: ~/simulation/scenario_out/run_<дата_время>/ (summary.txt, compare.txt, for_CV.zip, bag/, frames/ ...)
# Повторные запуски (проверка воспроизводимости): запустить окно 4 ещё раз, затем
#   python3 ~/simulation/tools/compare_expected.py <папка1> <папка2> <папка3>
set -m   # фоновым процессам нужен нормальный Ctrl+C (SIGINT) для корректной остановки записи
SIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"
source "$SIM_DIR/tools/ros_env.sh" || exit 1

ros2 daemon stop >/dev/null 2>&1
ros2 daemon start >/dev/null 2>&1
# после перезапуска служебного процесса ROS 2 темы появляются не сразу — ждём до 40 с
NEED="/clock /camera/down/image /lidar/scan /fmu/out/vehicle_local_position_v1"
echo "Проверяю темы ROS 2 (до 40 с)..."
for i in $(seq 1 20); do
  TOPICS=$(ros2 topic list 2>/dev/null)
  MISSING=""
  for t in $NEED; do
    echo "$TOPICS" | grep -qx "$t" || MISSING="$MISSING $t"
  done
  [ -z "$MISSING" ] && break
  sleep 2
done
if [ -n "$MISSING" ]; then
  echo "Нет тем:$MISSING"
  echo "Всего тем найдено: $(echo "$TOPICS" | grep -c .). Запущены ли Gazebo (мир test_field_cv.sdf), PX4 и ros_run.sh?"
  echo "Диагностика: bash ~/simulation/tools/check_ros.sh"
  exit 1
fi
echo "$TOPICS" | grep -qx "/sim/pose_info" || echo "ВНИМАНИЕ: нет темы /sim/pose_info (истинное положение из Gazebo). Перезапустите ros_run.sh из версии 0.7.1; сценарий пойдёт без него."
# Мост в ROS 2 теряет имена объектов, поэтому находим номер дрона в списке поз Gazebo по имени (через gz)
TRUTH_IDX=$(timeout 20 gz topic -e -n 1 -t /world/test_field/pose/info 2>/dev/null | awk '/^pose \{/{n++} /^  name: "project_quad"/{print n-1; exit}')
if [ -z "$TRUTH_IDX" ]; then
  echo "ВНИМАНИЕ: не найден номер дрона в /world/test_field/pose/info, истинное положение записываться не будет."
  TRUTH_IDX=-1
else
  echo "Номер дрона в списке поз Gazebo: $TRUTH_IDX"
fi
FMU=$(echo "$TOPICS" | grep '^/fmu/out/' | tr '\n' ' ')

OUT="$SIM_DIR/scenario_out/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
echo "Папка запуска: $OUT"

# запись rosbag2 (кадры камеры в неё не пишем — они сохраняются отдельно, только при зависании)
ros2 bag record -s mcap -o "$OUT/bag" /clock /lidar/scan /lidar/points /camera/down/camera_info $FMU \
  > "$OUT/bag_record.log" 2>&1 &
BAG=$!
python3 "$SIM_DIR/tools/cv_capture.py" --out "$OUT" --truth-index "$TRUTH_IDX" > "$OUT/capture.log" 2>&1 &
CAP=$!

stop_all() {
  kill -INT $CAP 2>/dev/null; wait $CAP 2>/dev/null
  kill -INT $BAG 2>/dev/null; wait $BAG 2>/dev/null
}
trap 'echo; echo "Прервано. Останавливаю запись..."; stop_all; exit 1' INT

echo "Жду данные от симуляции (до 40 с)..."
for i in $(seq 1 40); do
  [ -f "$OUT/.capture_ready" ] && break
  sleep 1
done
if [ ! -f "$OUT/.capture_ready" ]; then
  echo "Данные не пошли. Журнал: $OUT/capture.log"
  stop_all
  exit 1
fi
echo "Данные идут. Запускаю миссию."

python3 "$SIM_DIR/tools/scenario_mission.py"
MISSION_RC=$?

echo "Миссия завершена (код $MISSION_RC). Дописываю запись и останавливаю..."
sleep 4
stop_all
[ $MISSION_RC -ne 0 ] && echo "ВНИМАНИЕ: миссия завершилась с ошибкой, данные могут быть неполными."

python3 "$SIM_DIR/tools/cv_report.py" "$OUT"
python3 "$SIM_DIR/tools/compare_expected.py" "$OUT"
exit $MISSION_RC
