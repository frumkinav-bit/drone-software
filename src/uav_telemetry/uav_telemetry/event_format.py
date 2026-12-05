"""Формат журнала событий. Здесь нет ROS, поэтому всё проверяется обычными тестами.

В журнал событий узел event_logger собирает сообщения всех узлов (тема /rosout): запуск, предупреждения, ошибки.
Это тот же текст, который виден в терминале, но в одном файле, с временем и именем узла.
"""
from uav_telemetry.log_format import stamp_to_iso

# Заголовки колонок журнала событий
EVENT_COLUMNS = ['stamp_iso', 'level', 'node', 'message']

# Уровни сообщений ROS 2 (rcl_interfaces/msg/Log)
LEVEL_NAMES = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
LEVEL_NUMBERS = {name: number for number, name in LEVEL_NAMES.items()}


def level_name(level):
    """Число уровня -> имя: 30 -> 'WARN'. Неизвестное число возвращается как «LEVEL_число»."""
    return LEVEL_NAMES.get(level, f'LEVEL_{level}')


def level_number(name):
    """Имя уровня -> число: 'warn' -> 30. Неизвестное имя — ValueError с понятным текстом."""
    key = name.strip().upper()
    if key == 'WARNING':
        key = 'WARN'
    if key not in LEVEL_NUMBERS:
        raise ValueError(f'Неизвестный уровень «{name}», допустимо: {", ".join(LEVEL_NUMBERS)}')
    return LEVEL_NUMBERS[key]


def should_log(level, min_level):
    """True, если сообщение этого уровня нужно записать (не ниже минимального)."""
    return level >= min_level


def event_row(stamp, level, node, message):
    """Строка журнала событий: время, уровень, узел, текст (в одну строку, без переводов строки)."""
    one_line = ' '.join(message.split())
    return [stamp_to_iso(stamp), level_name(level), node, one_line]
