"""Проверка значений телеметрии на правдоподобие. Здесь нет ROS, поэтому всё проверяется обычными тестами.

Узел telemetry_node вызывает find_problems для каждого сообщения от автопилота. Если проблемы есть,
в alerts добавляется код BAD_DATA, а список причин пишется в журнал событий. Сами значения не меняются:
подставлять «похожие» числа вместо битых нельзя, это скрыло бы ошибку (например, широта 0 вместо NaN).
"""
import math

# Допустимые диапазоны: поле -> (минимум, максимум)
RANGES = {
    'latitude': (-90.0, 90.0),
    'longitude': (-180.0, 180.0),
    'speed_mps': (0.0, 100.0),
    'battery_voltage_v': (0.0, 60.0),
}
# Поля, которые должны быть конечными числами (не NaN и не бесконечность)
FINITE_FIELDS = ['latitude', 'longitude', 'altitude_m', 'speed_mps', 'roll_deg', 'pitch_deg',
                 'yaw_deg', 'battery_voltage_v']


def find_problems(values):
    """values — словарь {поле: значение} (поля как в RawState). Возвращает список текстов проблем (пустой — всё хорошо)."""
    problems = []
    for name in FINITE_FIELDS:
        value = values.get(name)
        if value is None or not math.isfinite(value):
            problems.append(f'{name}: нет числа ({value})')
            continue
        if name in RANGES:
            low, high = RANGES[name]
            if not low <= value <= high:
                problems.append(f'{name}: {value} вне диапазона {low}…{high}')
    percent = values.get('battery_percent')
    # -1 означает «заряд неизвестен» (так обозначает автопилот), это не ошибка
    if percent is None or not (percent == -1 or 0 <= percent <= 100):
        problems.append(f'battery_percent: {percent} (допустимо -1 или 0…100)')
    link = values.get('link_state')
    if link is None or link not in (0, 1, 2):
        problems.append(f'link_state: {link} (допустимо 0, 1, 2)')
    return problems
