"""Правила диагностики: какие проблемы видны по данным телеметрии.

Здесь нет ROS, поэтому правила можно проверить обычными тестами.
"""

# Уровни серьёзности проблемы
OK = 0     # всё в порядке
WARN = 1   # предупреждение
ERROR = 2  # серьёзная проблема

# Пороги по умолчанию взяты из значений PX4: BAT_LOW_THR = 15%, BAT_CRIT_THR = 7%.
# После выбора аккумулятора инженер по автопилоту их уточнит, поэтому узел
# diagnostics_node принимает пороги параметрами.
LOW_BATTERY_WARN = 15   # ниже этого заряда (%) — предупреждение
LOW_BATTERY_ERROR = 7   # ниже этого заряда (%) — серьёзная проблема


# Известные аварийные коды от других узлов: код -> (уровень, текст для оператора)
ALERT_INFO = {
    'OBSTACLE_NEAR': (WARN, 'Препятствие рядом (по данным лидара)'),
    'OBSTACLE_CLOSE': (ERROR, 'Препятствие очень близко (по данным лидара)'),
    'LIDAR_LOST': (ERROR, 'Нет данных лидара'),
    'MISSION_ABORT': (WARN, 'Миссия прервана'),
    'BAD_DATA': (WARN, 'Некорректные данные от автопилота'),
}


def evaluate(battery_percent, link_state, flight_mode, alerts,
             battery_warn=LOW_BATTERY_WARN, battery_error=LOW_BATTERY_ERROR):
    """Проверяет один набор данных телеметрии.

    battery_warn и battery_error — пороги заряда в процентах (по умолчанию 15 и 7).
    Возвращает словарь {код_проблемы: (уровень, текст)}.
    Пустой словарь означает, что проблем нет.
    """
    problems = {}  # сюда складываем найденные проблемы

    # Заряд аккумулятора. -1 значит «неизвестен», такой случай пропускаем
    if 0 <= battery_percent < battery_error:
        problems['LOW_BATTERY'] = (ERROR, f'Критический заряд аккумулятора: {battery_percent}%')
    elif 0 <= battery_percent < battery_warn:
        problems['LOW_BATTERY'] = (WARN, f'Низкий заряд аккумулятора: {battery_percent}%')

    # Связь: 0 — нет связи, 1 — слабая, 2 — нормальная
    if link_state == 0:
        problems['LINK_LOST'] = (ERROR, 'Потеряна связь с наземной системой')
    elif link_state == 1:
        problems['LINK_WEAK'] = (WARN, 'Слабый сигнал связи')

    # Режимы, о которых оператору важно знать: возврат, посадка и неизвестный режим
    if flight_mode == 'RTL':
        problems['MODE_RTL'] = (WARN, 'Режим возврата на точку взлёта (RTL)')
    elif flight_mode == 'LAND':
        problems['MODE_LAND'] = (WARN, 'Режим посадки (LAND)')
    elif flight_mode == 'UNKNOWN':
        problems['MODE_UNKNOWN'] = (WARN, 'Неизвестный режим полёта')

    # Аварийные события из самого сообщения; повторы уже найденных не добавляем
    for code in alerts:
        if code not in problems:
            # Известные коды берём из таблицы ALERT_INFO, неизвестные — общее предупреждение
            problems[code] = ALERT_INFO.get(code, (WARN, f'Аварийное событие: {code}'))

    return problems


# Код -> более серьёзный код той же проблемы: при переходе на него исходный код не «устранён», а усилился
ESCALATION = {'OBSTACLE_NEAR': 'OBSTACLE_CLOSE'}


def is_resolved(code, problems):
    """True, если код пропал из проблем на самом деле, а не заменён более серьёзным (NEAR -> CLOSE)."""
    return code not in problems and ESCALATION.get(code) not in problems


def worst_level(problems):
    """Самый высокий уровень среди проблем; если проблем нет — OK."""
    levels = [level for level, _text in problems.values()]
    return max(levels) if levels else OK


# Через сколько секунд молчания темы /uav/telemetry считаем, что телеметрия пропала
TELEMETRY_TIMEOUT_S = 3.0


def telemetry_silent(last_received_s, now_s, timeout_s=TELEMETRY_TIMEOUT_S):
    """True, если телеметрия молчит дольше timeout_s секунд.

    last_received_s — когда пришло последнее сообщение (None, если не приходило ни разу),
    now_s — текущее время. Оба в секундах по одним и тем же часам.
    Пока сообщений не было вообще, молчанием не считаем: узел просто ещё ждёт первых данных.
    """
    if last_received_s is None:
        return False
    return now_s - last_received_s > timeout_s
