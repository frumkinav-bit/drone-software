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
