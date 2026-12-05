"""Контроль «свежести» данных от PX4. Здесь нет ROS, поэтому всё проверяется обычными тестами.

autopilot_bridge запоминает последнее сообщение каждой темы PX4. Если PX4 перестал присылать данные
(упал симулятор, оборвалась связь), старые значения нельзя выдавать за текущие: мост должен это заметить.
"""

# Темы, без которых RawState собрать нельзя (ключи в autopilot_bridge)
REQUIRED = ('status', 'global', 'local', 'attitude')
# Необязательные темы: без них RawState собирается, но заряд и флаги связи неизвестны
OPTIONAL = ('battery', 'failsafe')


def stale_keys(last_received_s, now_s, timeout_s, keys):
    """Какие из keys получали раньше, но молчат дольше timeout_s секунд. Ни разу не полученные не считаются (это «ожидание»)."""
    return [key for key in keys if key in last_received_s and now_s - last_received_s[key] > timeout_s]


def missing_keys(last_received_s, keys):
    """Какие из keys не получены ни разу."""
    return [key for key in keys if key not in last_received_s]


def classify(last_received_s, now_s, required_timeout_s, optional_timeout_s):
    """Итог проверки: (ждём, потеряны_обязательные, потеряны_необязательные).

    ждём — обязательные темы, которых ещё не было (идёт запуск);
    потеряны_обязательные — были, но замолчали (публиковать RawState нельзя);
    потеряны_необязательные — были, но замолчали (их значения не используем).
    """
    waiting = missing_keys(last_received_s, REQUIRED)
    lost_required = stale_keys(last_received_s, now_s, required_timeout_s, REQUIRED)
    lost_optional = stale_keys(last_received_s, now_s, optional_timeout_s, OPTIONAL)
    return waiting, lost_required, lost_optional
