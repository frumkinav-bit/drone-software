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
    summary, problems, _ = T.check_route(track, r)
    assert problems == [] and len(summary) == 4


def test_missing_waypoint_detected(tmp_path):
    # Оставляем только первую половину полёта: до WP3 и WP4 дрон не долетел
    rows = list(csv.reader(open(SAMPLE, encoding='utf-8')))
    short = tmp_path / 'short.csv'
    with open(short, 'w', newline='', encoding='utf-8') as file:
        csv.writer(file).writerows(rows[:len(rows) // 2])
    r = route()
    _, problems, _ = T.check_route(T.read_track(str(short), r), r)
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
    _, problems, _ = T.check_route(T.read_track(str(low), r), r)
    assert any('высота' in p for p in problems)


def test_wrong_order_detected():
    r = route()
    # Трек: сначала WP4, потом WP1 (обратный порядок)
    pts = [(-3.0, 0.0), (-3.0, 0.0), (10.0, 0.0), (10.0, 0.0)]
    track = [{'t': float(i), 'x': x, 'y': y, 'z': r.ALT, 'yaw_enu': 0.0} for i, (x, y) in enumerate(pts)]
    _, problems, _ = T.check_route(track, r)
    assert any('раньше' in p for p in problems)


def test_too_short_log():
    r = route()
    _, problems, _ = T.check_route([], r)
    assert problems


def test_exports_and_main(tmp_path, capsys):
    out = tmp_path / 'pose.csv'
    assert T.export_main([str(SAMPLE), '--out', str(out), '--route', str(ROUTE_FILE)]) == 0
    rows = list(csv.DictReader(open(out, encoding='utf-8')))
    assert len(rows) == 32 and abs(float(rows[0]['x_east_m'])) < 0.2 and abs(float(rows[0]['y_north_m'])) < 0.2
    assert float(rows[0]['yaw_enu_deg']) == 0.0   # старт носом на восток
    assert T.check_main([str(SAMPLE), '--route', str(ROUTE_FILE)]) == 0
    assert 'WP1' in capsys.readouterr().out


# ---- Запуск PX4 SITL 11 декабря: Micro XRCE-DDS Agent остановили на 10 с на пункте WP2 (потеря данных ≈ 17 с) ----
SITL_RUN = ROOT / 'data' / 'test' / 'sitl_run_20261211.csv'


def _track(points, step_s=1.0):
    """Трек из списка (x, y, z) с равным шагом по времени."""
    return [{'t': i * step_s, 'x': x, 'y': y, 'z': z, 'yaw_enu': 0.0} for i, (x, y, z) in enumerate(points)]


def test_gap_waypoints_are_unverified_not_errors():
    r = route()
    track = T.read_track(str(SITL_RUN), r)
    summary, problems, unverified = T.check_route(track, r)
    assert problems == []
    assert unverified == ['WP3', 'WP4']
    assert 'WP1: пролёт на расстоянии' in summary[0] and 'WP2: пролёт на расстоянии' in summary[1]
    assert 'не проверено' in summary[2] and 'не проверено' in summary[3]


def test_strict_mode_fails_on_unverified(capsys):
    args = [str(SITL_RUN), '--route', str(ROUTE_FILE)]
    assert T.check_main(args) == 0
    assert 'Не проверено из-за потери данных: WP3, WP4' in capsys.readouterr().out
    assert T.check_main(args + ['--strict']) == 1


def test_miss_without_gap_is_still_error():
    # Дрон идёт плавно (шаг 1 с, без пропусков) и обходит WP2 на 4 м: это настоящий промах
    r = route()
    pts = [(10.0, float(y), 5.0) for y in range(0, 6)] + [(6.0, 5.0 + k, 5.0) for k in range(1, 6)]
    _, problems, unverified = T.check_route(_track(pts), r)
    assert unverified == []
    assert any('WP2: промах' in text for text in problems)


def test_gap_too_short_for_waypoint_is_error():
    # Пропуск 3 с (дрон успевает ≈ 15 м), а до WP3 и обратно ≈ 26 м: пройти точку в пропуске он не мог
    r = route()
    track = _track([(10.0, 0.0, 5.0), (10.0, 10.0, 5.0)])
    track.append({'t': 4.0, 'x': 10.0, 'y': 10.0, 'z': 5.0, 'yaw_enu': 0.0})
    gaps = T.find_gaps(track, 2.0)
    assert gaps == [1]
    assert not T.could_pass_in_gap(track, 1, -3.0, 10.0, 5.0)
    assert T.could_pass_in_gap(track, 1, 10.0, 10.0, 5.0)
