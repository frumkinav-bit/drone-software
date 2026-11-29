"""Статус миссии по режиму полёта и высоте. Здесь нет ROS, поэтому правила проверяются обычными тестами.

Маршрут в PX4 загружает не наша программа, а группа моделирования (скрипт mission.py) или QGroundControl:
по uXRCE-DDS маршрут не передаётся. Поэтому мы только следим за ходом миссии по данным автопилота.
"""

# Статусы (те же, что в поле mission_status сообщения Telemetry)
IDLE = 'IDLE'          # миссии нет
RUNNING = 'RUNNING'    # миссия выполняется
DONE = 'DONE'          # миссия закончилась посадкой
ABORTED = 'ABORTED'    # миссия прервана

LANDED_ALT_M = 0.3     # ниже этой высоты считаем, что дрон сел

# Режимы, в которых миссия идёт; также ими начинается новая миссия
ACTIVE_MODES = ('TAKEOFF', 'MISSION')
# Режимы, в которые пилот переключается вручную: это перехват управления
MANUAL_MODES = ('STABILIZED', 'ALTITUDE', 'POSITION', 'OFFBOARD', 'UNKNOWN')


def next_status(status, flight_mode, altitude_m, landed_alt_m=LANDED_ALT_M):
    """Новый статус миссии по прежнему статусу, режиму полёта и высоте над точкой взлёта.

    Правила (предложение, их должен подтвердить автопилот):
      TAKEOFF или MISSION        -> RUNNING (в том числе начало новой миссии после DONE или ABORTED);
      RUNNING и LAND внизу       -> DONE (высота меньше landed_alt_m), в воздухе остаётся RUNNING;
      RUNNING и RTL              -> ABORTED (возврат домой посреди миссии);
      RUNNING и ручной режим     -> ABORTED (пилот перехватил управление);
      остальные случаи           -> статус не меняется (HOLD посреди миссии — это пауза, а не конец).
    """
    if flight_mode in ACTIVE_MODES:
        return RUNNING
    if status == RUNNING:
        if flight_mode == 'LAND':
            return DONE if altitude_m < landed_alt_m else RUNNING
        if flight_mode == 'RTL' or flight_mode in MANUAL_MODES:
            return ABORTED
    return status
