#!/usr/bin/env python3
"""
Миссия сценария 30 ноября: старт -> маршрут WP1-WP4 -> зависание над группой людей на 10 м
и на 20 м -> домой -> посадка. Запускается из scenario.sh (или вручную в третьем окне,
как mission.py).

Маршрут и параметры берутся из route.py; точка и высоты зависания — ниже.
Курс при зависании задан явно (на север), чтобы верх кадра камеры смотрел на север
и расположение людей в кадре не зависело от курса PX4 на земле.
"""
import argparse
import math
import sys
import time
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mission as ms                                           # noqa: E402
from mission import M, command, upload, monitor                # noqa: E402
from route import ROUTE, ALT, SPEED, HOLD, ACC_RADIUS          # noqa: E402
from cv_common import HOVER_XY, HOVER_ALTS                     # noqa: E402

HOVER_HOLD = 14.0     # с зависания в каждой точке (из них ~10 с на установление и запись)
HOVER_YAW = 0.0       # курс при зависании, градусы от севера (0 — нос на север)


def build_items():
    """Пункты миссии: (название, команда, (p1..p4), восток, север, высота)."""
    items = [
        ("взлёт", M.MAV_CMD_NAV_TAKEOFF, (0, 0, 0, math.nan), 0.0, 0.0, ALT),
        (f"скорость {SPEED:g} м/с", M.MAV_CMD_DO_CHANGE_SPEED, (1, SPEED, -1, 0), 0.0, 0.0, 0.0),
    ]
    for name, east, north in ROUTE:
        items.append((name, M.MAV_CMD_NAV_WAYPOINT, (HOLD, ACC_RADIUS, 0, math.nan), east, north, ALT))
    for alt in HOVER_ALTS:
        items.append((f"над людьми {alt:g} м", M.MAV_CMD_NAV_WAYPOINT,
                      (HOVER_HOLD, ACC_RADIUS, 0, HOVER_YAW), HOVER_XY[0], HOVER_XY[1], alt))
    items.append(("домой", M.MAV_CMD_NAV_WAYPOINT, (HOLD, ACC_RADIUS, 0, math.nan), 0.0, 0.0, ALT))
    items.append(("посадка", M.MAV_CMD_NAV_LAND, (0, 0, 0, math.nan), 0.0, 0.0, 0.0))
    return items


def main():
    ap = argparse.ArgumentParser(description="Миссия сценария 30 ноября в PX4 SITL")
    ap.add_argument("--connect", default=ms.CONNECTION, help="адрес MAVLink (по умолчанию %(default)s)")
    ap.add_argument("--no-set-home", action="store_true",
                    help="не обновлять домашнюю точку перед взлётом (по умолчанию обновляется)")
    args = ap.parse_args()

    items = build_items()
    print("Миссия (мир test_field, X — восток, Y — север):")
    for i, (name, _, _, e, n, a) in enumerate(items):
        print(f"  {i}: {name:<18} X={e:6.1f}  Y={n:6.1f}  высота {a:.0f} м")

    print(f"\nПодключение к PX4 ({args.connect})...")
    m = ms.mavutil.mavlink_connection(args.connect, source_system=255, source_component=190)
    if m.wait_heartbeat(timeout=30) is None:
        sys.exit("PX4 не найден. Запущен ли px4_run.sh в другом окне?")
    m.target_component = m.target_component or 1
    print(f"PX4 найден (система {m.target_system}).")

    upload(m, items)
    print(f"Миссия загружена: {len(items)} пунктов.")

    # Высота миссии отсчитывается от домашней точки. В первом запуске после старта PX4 она могла быть
    # взята по неустановившейся оценке (высоты на 5/10/20 м получались ниже на 0,5–1,3 м, в следующих
    # запусках — в допуске). Обновляем домашнюю точку по текущему положению перед взлётом.
    if not args.no_set_home:
        if command(m, M.MAV_CMD_DO_SET_HOME, 1):
            print("Домашняя точка обновлена по текущему положению.")
        else:
            print("Домашнюю точку обновить не удалось, продолжаю без этого.")

    # PX4 помнит, где закончилась прошлая миссия, — явно начинаем с пункта 0
    if not command(m, M.MAV_CMD_DO_SET_MISSION_CURRENT, 0, 1):
        m.mav.mission_set_current_send(m.target_system, m.target_component, 0)
        time.sleep(0.5)
    print("Текущий пункт: 0 (взлёт).")

    if not command(m, M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 4):
        if not command(m, M.MAV_CMD_MISSION_START, 0, len(items) - 1):
            sys.exit("PX4 не включил режим Mission. Сообщения PX4 — в окне 2.")
    print("Режим Mission включён.")
    if not command(m, M.MAV_CMD_COMPONENT_ARM_DISARM, 1):
        sys.exit("PX4 не включил моторы (не готов к взлёту?). Сообщения — в окне 2.\n"
                 "Если там 'No connection to the GCS' — введите в pxh: param set NAV_DLL_ACT 0")
    ok = monitor(m, items, timeout=900)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
