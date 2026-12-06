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
AIRBORNE_ALT_M = 1.0   # выше этой высоты дрон считается взлетевшим (без этого DONE не ставим)

# Режимы, в которых миссия идёт; также ими начинается новая миссия
ACTIVE_MODES = ('TAKEOFF', 'MISSION')
# Режимы, в которые пилот переключается вручную: это перехват управления
MANUAL_MODES = ('STABILIZED', 'ALTITUDE', 'POSITION', 'OFFBOARD', 'UNKNOWN')


def update_airborne(airborne, status, altitude_m, airborne_alt_m=AIRBORNE_ALT_M):
    """Взлетел ли дрон в ходе текущей миссии: True после подъёма выше airborne_alt_m, сбрасывается вне RUNNING."""
    if status != RUNNING:
        return False
    return airborne or altitude_m >= airborne_alt_m


def next_status(status, flight_mode, altitude_m, landed_alt_m=LANDED_ALT_M, airborne=False, prev_mode=None):
    """Новый статус миссии по прежнему статусу, режиму полёта и высоте над точкой взлёта.

    airborne — дрон уже поднимался выше AIRBORNE_ALT_M в этой миссии; prev_mode — режим в прошлом сообщении.
    Правила (предложение, их должен подтвердить автопилот):
      TAKEOFF или MISSION        -> RUNNING (в том числе начало новой миссии после DONE или ABORTED);
      RUNNING, MISSION/TAKEOFF внизу после подъёма -> DONE: посадка последним пунктом миссии (MAV_CMD_NAV_LAND,
                                    так сажает mission.py) идёт в режиме MISSION, режим LAND не включается;
      DONE и режим MISSION внизу -> DONE (PX4 остаётся в MISSION до disarm), новая миссия начнётся
                                    с подъёма выше landed_alt_m или со смены режима;
      RUNNING и LAND внизу       -> DONE (высота меньше landed_alt_m), в воздухе остаётся RUNNING;
      RUNNING и RTL              -> ABORTED (возврат домой посреди миссии);
      RUNNING и ручной режим     -> ABORTED (пилот перехватил управление);
      остальные случаи           -> статус не меняется (HOLD посреди миссии — это пауза, а не конец).
    """
    if flight_mode in ACTIVE_MODES:
        if status == RUNNING:
            return DONE if airborne and altitude_m < landed_alt_m else RUNNING
        if status == DONE and prev_mode in ACTIVE_MODES and altitude_m < landed_alt_m:
            return DONE
        return RUNNING
    if status == RUNNING:
        if flight_mode == 'LAND':
            return DONE if altitude_m < landed_alt_m else RUNNING
        if flight_mode == 'RTL' or flight_mode in MANUAL_MODES:
            return ABORTED
    return status
