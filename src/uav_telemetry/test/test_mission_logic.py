"""Тесты статуса миссии. ROS не нужен."""
from uav_telemetry.mission_logic import ABORTED, DONE, IDLE, RUNNING, next_status


def test_start_by_takeoff_or_mission():
    assert next_status(IDLE, 'TAKEOFF', 0.0) == RUNNING
    assert next_status(IDLE, 'MISSION', 5.0) == RUNNING


def test_idle_stays_idle_in_other_modes():
    for mode in ('POSITION', 'HOLD', 'LAND', 'RTL', 'STABILIZED'):
        assert next_status(IDLE, mode, 0.0) == IDLE


def test_hold_is_pause_not_end():
    assert next_status(RUNNING, 'HOLD', 5.0) == RUNNING


def test_land_in_air_keeps_running_then_done():
    assert next_status(RUNNING, 'LAND', 3.0) == RUNNING
    assert next_status(RUNNING, 'LAND', 0.1) == DONE


def test_rtl_aborts():
    assert next_status(RUNNING, 'RTL', 5.0) == ABORTED


def test_manual_takeover_aborts():
    for mode in ('STABILIZED', 'ALTITUDE', 'POSITION', 'OFFBOARD', 'UNKNOWN'):
        assert next_status(RUNNING, mode, 5.0) == ABORTED


def test_final_statuses_are_kept_and_new_mission_restarts():
    assert next_status(DONE, 'POSITION', 0.0) == DONE
    assert next_status(ABORTED, 'LAND', 0.0) == ABORTED
    assert next_status(DONE, 'TAKEOFF', 0.0) == RUNNING
    assert next_status(ABORTED, 'MISSION', 4.0) == RUNNING


def test_sample_mission_flow():
    # Режимы и высоты из data/test/sample_mission.csv: TAKEOFF -> MISSION -> LAND вниз
    status = IDLE
    seen = []
    for mode, alt in [('TAKEOFF', 0.0), ('TAKEOFF', 3.0), ('MISSION', 5.0), ('MISSION', 5.0),
                      ('LAND', 3.0), ('LAND', 1.0), ('LAND', 0.0)]:
        status = next_status(status, mode, alt)
        seen.append(status)
    assert seen == [RUNNING, RUNNING, RUNNING, RUNNING, RUNNING, RUNNING, DONE]


def _replay(steps):
    """Прогоняет (режим, высота) через правила так же, как узел mission_monitor; возвращает статусы."""
    from uav_telemetry.mission_logic import update_airborne
    status, airborne, prev, seen = IDLE, False, None, []
    for mode, alt in steps:
        status = next_status(status, mode, alt, airborne=airborne, prev_mode=prev)
        airborne = update_airborne(airborne, status, alt)
        prev = mode
        seen.append(status)
    return seen


def test_landing_inside_mission_gives_done():
    # Как в запуске SITL 6 декабря: посадка — последний пункт миссии, режим всё время MISSION
    steps = [('HOLD', 0.1), ('MISSION', 0.0), ('MISSION', 2.0), ('MISSION', 5.4),
             ('MISSION', 3.0), ('MISSION', 0.8), ('MISSION', 0.1), ('MISSION', -0.04), ('MISSION', -0.04)]
    assert _replay(steps) == [IDLE, RUNNING, RUNNING, RUNNING, RUNNING, RUNNING, DONE, DONE, DONE]


def test_no_done_before_takeoff():
    # На земле до взлёта в режиме MISSION миссия идёт, но DONE ставить рано
    assert _replay([('MISSION', 0.0), ('MISSION', 0.2), ('MISSION', 0.5)]) == [RUNNING] * 3


def test_new_mission_after_done_in_mission_mode():
    steps = [('MISSION', 0.0), ('MISSION', 5.0), ('MISSION', 0.1), ('MISSION', 0.0),
             ('HOLD', 0.0), ('TAKEOFF', 0.0), ('TAKEOFF', 2.0)]
    assert _replay(steps) == [RUNNING, RUNNING, DONE, DONE, DONE, RUNNING, RUNNING]


def test_done_not_lost_when_climbing_again_in_mission_mode():
    # Без смены режима новая миссия начинается с подъёма выше порога посадки
    assert _replay([('MISSION', 0.0), ('MISSION', 5.0), ('MISSION', 0.1), ('MISSION', 1.5)]) == \
        [RUNNING, RUNNING, DONE, RUNNING]


def test_real_sitl_run_gives_done_on_landing_in_mission_mode():
    # Запуск 11 декабря: PX4 SITL, посадка последним пунктом миссии, потеря данных на 17 с посередине
    import csv
    from pathlib import Path
    src = Path(__file__).resolve().parents[3] / 'data' / 'test' / 'sitl_run_20261211.csv'
    rows = list(csv.DictReader(open(src, encoding='utf-8')))
    seen = _replay([(r['flight_mode'], float(r['altitude_m'])) for r in rows])
    changes = [(a, b) for a, b in zip([IDLE] + seen, seen) if a != b]
    assert changes == [(IDLE, RUNNING), (RUNNING, DONE)]
    assert seen[-1] == DONE
