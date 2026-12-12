"""Инструменты по журналу телеметрии и тестовому маршруту группы моделирования.

check_mission_log — проверяет, что записанный полёт прошёл через точки маршрута WP1...WP4.
export_pose_enu — переводит журнал в положение дрона в мире Gazebo (x — восток, y — север, z — вверх)
                  с метками времени: так группа зрения сможет спроецировать рамки людей по camera_info.

Маршрут берётся из файла simulation/tools/route.py (его ведёт группа моделирования), поэтому числа не копируются.
Здесь нет ROS, поэтому логика проверяется обычными тестами.
"""
import argparse
import csv
import importlib.util
import math
import sys

from uav_telemetry.log_format import parse_iso

DEFAULT_ROUTE = 'simulation/tools/route.py'
GAP_S = 2.0           # пропуск между записями дольше этого считаем потерей данных, с
MAX_SPEED_MPS = 5.0   # быстрее дрон не летит: нужно, чтобы понять, мог ли он пройти точку в пропуске


def load_route(path):
    """Загружает файл route.py группы моделирования как модуль и возвращает его (LAT0, LON0, ROUTE, ALT, ACC_RADIUS)."""
    spec = importlib.util.spec_from_file_location('sim_route', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def latlon_to_enu(lat, lon, route):
    """Широта и долгота (градусы) -> (восток, север) в метрах от начала мира.

    Обратное преобразование к route.world_to_latlon: метры на градус считаются в начале мира.
    """
    m_lat, m_lon = route.meters_per_degree(route.LAT0)
    return (lon - route.LON0) * m_lon, (lat - route.LAT0) * m_lat


def yaw_enu_deg(yaw_px4_deg):
    """Курс PX4 (0 = север, по часовой) -> курс ENU (0 = восток, против часовой), градусы от -180 до 180."""
    return (90.0 - yaw_px4_deg + 180.0) % 360.0 - 180.0


def read_track(path, route):
    """Читает журнал телеметрии. Возвращает список точек {'t': секунды, 'x', 'y', 'z', 'yaw_enu'}."""
    track = []
    with open(path, newline='', encoding='utf-8') as file:
        for row in csv.DictReader(file):
            x, y = latlon_to_enu(float(row['latitude']), float(row['longitude']), route)
            track.append({
                't': parse_iso(row['stamp_iso']).timestamp(),
                'x': x, 'y': y, 'z': float(row['altitude_m']),
                'yaw_enu': yaw_enu_deg(float(row['yaw_deg'])),
            })
    return track


def distance_to_segment(px, py, ax, ay, bx, by):
    """Расстояние от точки (px, py) до отрезка (ax, ay)-(bx, by) и доля пути вдоль отрезка (0…1)."""
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    # Если отрезок вырожден в точку (дрон завис), расстояние считаем до этой точки
    fraction = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    cx, cy = ax + fraction * dx, ay + fraction * dy
    return math.hypot(px - cx, py - cy), fraction


def closest_approach(track, wx, wy):
    """Наименьшее расстояние от трека до точки (wx, wy): (расстояние, номер отрезка, высота в этом месте).

    Считаем по отрезкам между соседними записями, а не по самим записям: при частоте журнала 1 Гц
    и скорости 3 м/с записи стоят на 3 м друг от друга, и пролёт ровно над точкой «между записями»
    иначе выглядел бы промахом на 1,5 м.
    """
    best = (math.inf, 0, 0.0)
    for i in range(len(track) - 1):
        a, b = track[i], track[i + 1]
        distance, fraction = distance_to_segment(wx, wy, a['x'], a['y'], b['x'], b['y'])
        if distance < best[0]:
            best = (distance, i, a['z'] + fraction * (b['z'] - a['z']))
    return best


def find_gaps(track, gap_s=GAP_S):
    """Номера отрезков трека, где между записями прошло больше gap_s секунд (потеря данных)."""
    return [i for i in range(len(track) - 1) if track[i + 1]['t'] - track[i]['t'] > gap_s]


def could_pass_in_gap(track, segment, wx, wy, max_speed_mps=MAX_SPEED_MPS):
    """Мог ли дрон пройти точку (wx, wy) за пропуск данных на отрезке segment.

    Да, если путь от последней записи до точки и дальше до первой записи после пропуска
    не длиннее, чем дрон успевает пролететь за время пропуска на скорости max_speed_mps.
    Это «мог», а не доказательство: поэтому точка помечается как не проверенная, а не как пройденная.
    """
    a, b = track[segment], track[segment + 1]
    detour = math.hypot(wx - a['x'], wy - a['y']) + math.hypot(b['x'] - wx, b['y'] - wy)
    return detour <= max_speed_mps * (b['t'] - a['t'])


def check_route(track, route, tolerance_m=None, alt_tolerance_m=1.0, gap_s=GAP_S, max_speed_mps=MAX_SPEED_MPS):
    """Проверяет пролёт через точки маршрута. Возвращает (список строк-итогов, список проблем, не проверенные точки).

    Для каждой точки: расстояние пролёта не больше tolerance_m (по умолчанию радиус принятия ACC_RADIUS из route.py),
    высота в этот момент отличается от ALT не больше чем на alt_tolerance_m; точки пройдены по порядку.
    Если точка не засчитана, а в журнале есть пропуск данных, в котором дрон мог её пройти, это не проблема,
    а «не проверено из-за потери данных»: такая точка не участвует в проверках высоты и порядка.
    """
    if tolerance_m is None:
        tolerance_m = route.ACC_RADIUS
    summary, problems, unverified = [], [], []
    if len(track) < 2:
        return summary, ['В журнале меньше двух записей: проверять нечего'], unverified
    gaps = find_gaps(track, gap_s)
    previous_segment = -1
    for name, east, north in route.ROUTE:
        distance, segment, altitude = closest_approach(track, east, north)
        reached = distance <= tolerance_m
        in_gap = [g for g in gaps if could_pass_in_gap(track, g, east, north, max_speed_mps)]
        if not reached and in_gap:
            lost = sum(track[g + 1]['t'] - track[g]['t'] for g in in_gap)
            summary.append(f'{name}: не проверено: потеря данных {lost:.1f} с, дрон мог пройти точку в пропуске '
                           f'(ближайшая запись в {distance:.2f} м)')
            unverified.append(name)
            continue
        summary.append(f'{name}: пролёт на расстоянии {distance:.2f} м, высота {altitude:.1f} м')
        if distance > tolerance_m:
            problems.append(f'{name}: промах {distance:.2f} м (допустимо {tolerance_m:.2f} м)')
        if abs(altitude - route.ALT) > alt_tolerance_m:
            problems.append(f'{name}: высота {altitude:.1f} м, по маршруту {route.ALT:.1f} м (допуск {alt_tolerance_m:.1f} м)')
        if segment < previous_segment:
            problems.append(f'{name}: пройдена раньше предыдущей точки маршрута')
        previous_segment = max(previous_segment, segment)
    return summary, problems, unverified


def check_main(argv=None):
    parser = argparse.ArgumentParser(description='Проверка пролёта по точкам тестового маршрута')
    parser.add_argument('log', help='журнал телеметрии telemetry_*.csv')
    parser.add_argument('--route', default=DEFAULT_ROUTE, help='файл route.py группы моделирования')
    parser.add_argument('--tolerance', type=float, help='допустимый промах, м (по умолчанию ACC_RADIUS из route.py)')
    parser.add_argument('--gap', type=float, default=GAP_S, help='пропуск между записями, с, считаемый потерей данных')
    parser.add_argument('--strict', action='store_true', help='не проверенные из-за пропуска точки считать ошибкой')
    args = parser.parse_args(argv)
    route = load_route(args.route)
    track = read_track(args.log, route)
    summary, problems, unverified = check_route(track, route, args.tolerance, gap_s=args.gap)
    if args.strict and unverified:
        problems.append('Не проверены из-за потери данных: ' + ', '.join(unverified) + ' (режим --strict)')
    print(f'Записей в журнале: {len(track)}')
    for line in summary:
        print(' ', line)
    if problems:
        print(f'НАЙДЕНО ПРОБЛЕМ: {len(problems)}')
        for text in problems:
            print('  -', text)
        return 1
    if unverified:
        checked = len(route.ROUTE) - len(unverified)
        print(f'Проверено точек: {checked} из {len(route.ROUTE)}, пройдены по порядку. '
              f'Не проверено из-за потери данных: {", ".join(unverified)}')
        return 0
    print('Полёт прошёл через все точки маршрута по порядку')
    return 0


def export_main(argv=None):
    parser = argparse.ArgumentParser(description='Положение дрона в мире Gazebo (ENU) по журналу телеметрии')
    parser.add_argument('log', help='журнал телеметрии telemetry_*.csv')
    parser.add_argument('--out', default='pose_enu.csv', help='куда записать результат')
    parser.add_argument('--route', default=DEFAULT_ROUTE, help='файл route.py группы моделирования')
    args = parser.parse_args(argv)
    route = load_route(args.route)
    track = read_track(args.log, route)
    with open(args.out, 'w', newline='', encoding='utf-8') as file:
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(['t_s', 'x_east_m', 'y_north_m', 'z_up_m', 'yaw_enu_deg'])
        for p in track:
            writer.writerow([f'{p["t"]:.3f}', f'{p["x"]:.3f}', f'{p["y"]:.3f}', f'{p["z"]:.2f}', f'{p["yaw_enu"]:.1f}'])
    print(f'Записано строк: {len(track)} -> {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(check_main())
