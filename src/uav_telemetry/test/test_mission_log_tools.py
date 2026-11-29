"""Тесты проверки полёта по маршруту. ROS не нужен."""
import csv
import math
from pathlib import Path

from uav_telemetry import mission_log_tools as T

ROOT = Path(__file__).resolve().parents[3]
ROUTE_FILE = ROOT / 'simulation' / 'tools' / 'route.py'
SAMPLE = ROOT / 'data' / 'test' / 'sample_mission.csv'


def route():
    return T.load_route(str(ROUTE_FILE))


def test_latlon_roundtrip():
    r = route()
    lat, lon = r.world_to_latlon(10.0, 10.0)
    x, y = T.latlon_to_enu(lat, lon, r)
    assert abs(x - 10.0) < 1e-6 and abs(y - 10.0) < 1e-6


def test_yaw_conversion():
    assert T.yaw_enu_deg(90.0) == 0.0          # PX4 90° (на восток) = ENU 0°
    assert T.yaw_enu_deg(0.0) == 90.0          # север
    assert abs(T.yaw_enu_deg(180.0)) == 90.0   # юг: -90°
    assert T.yaw_enu_deg(270.0) == 180.0 or T.yaw_enu_deg(270.0) == -180.0   # запад


def test_distance_to_segment():
    assert T.distance_to_segment(1, 1, 0, 0, 2, 0) == (1.0, 0.5)    # над серединой отрезка
    assert T.distance_to_segment(5, 0, 0, 0, 2, 0)[0] == 3.0        # за концом отрезка — до конца
    assert T.distance_to_segment(3, 4, 0, 0, 0, 0)[0] == 5.0        # отрезок-точка


def test_sample_mission_passes():
    r = route()
    track = T.read_track(str(SAMPLE), r)
    summary, problems = T.check_route(track, r)
    assert problems == [] and len(summary) == 4


def test_missing_waypoint_detected(tmp_path):
    # Оставляем только первую половину полёта: до WP3 и WP4 дрон не долетел
    rows = list(csv.reader(open(SAMPLE, encoding='utf-8')))
    short = tmp_path / 'short.csv'
    with open(short, 'w', newline='', encoding='utf-8') as file:
        csv.writer(file).writerows(rows[:len(rows) // 2])
    r = route()
    _, problems = T.check_route(T.read_track(str(short), r), r)
    assert any('WP4' in p for p in problems)


def test_wrong_altitude_detected(tmp_path):
    rows = list(csv.reader(open(SAMPLE, encoding='utf-8')))
    alt_index = rows[0].index('altitude_m')
    low = tmp_path / 'low.csv'
    with open(low, 'w', newline='', encoding='utf-8') as file:
        writer = csv.writer(file)
        writer.writerow(rows[0])
        for row in rows[1:]:
            row[alt_index] = str(min(float(row[alt_index]), 2.0))   # дрон летит на 2 м вместо 5 м
            writer.writerow(row)
    r = route()
    _, problems = T.check_route(T.read_track(str(low), r), r)
    assert any('высота' in p for p in problems)


def test_wrong_order_detected():
    r = route()
    # Трек: сначала WP4, потом WP1 (обратный порядок)
    pts = [(-3.0, 0.0), (-3.0, 0.0), (10.0, 0.0), (10.0, 0.0)]
    track = [{'t': float(i), 'x': x, 'y': y, 'z': r.ALT, 'yaw_enu': 0.0} for i, (x, y) in enumerate(pts)]
    _, problems = T.check_route(track, r)
    assert any('раньше' in p for p in problems)


def test_too_short_log():
    r = route()
    _, problems = T.check_route([], r)
    assert problems


def test_exports_and_main(tmp_path, capsys):
    out = tmp_path / 'pose.csv'
    assert T.export_main([str(SAMPLE), '--out', str(out), '--route', str(ROUTE_FILE)]) == 0
    rows = list(csv.DictReader(open(out, encoding='utf-8')))
    assert len(rows) == 32 and abs(float(rows[0]['x_east_m'])) < 0.2 and abs(float(rows[0]['y_north_m'])) < 0.2
    assert float(rows[0]['yaw_enu_deg']) == 0.0   # старт носом на восток
    assert T.check_main([str(SAMPLE), '--route', str(ROUTE_FILE)]) == 0
    assert 'WP1' in capsys.readouterr().out
