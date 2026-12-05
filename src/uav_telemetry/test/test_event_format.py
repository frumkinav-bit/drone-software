import pytest

from uav_telemetry.event_format import EVENT_COLUMNS, event_row, level_name, level_number, should_log


def test_level_names():
    assert level_name(20) == 'INFO' and level_name(40) == 'ERROR'
    assert level_name(99) == 'LEVEL_99'


def test_level_number_accepts_case_and_warning():
    assert level_number('warn') == 30
    assert level_number(' WARNING ') == 30


def test_unknown_level_is_clear_error():
    with pytest.raises(ValueError, match='Неизвестный уровень'):
        level_number('LOUD')


def test_should_log():
    assert should_log(30, 20) and should_log(20, 20)
    assert not should_log(10, 20)


def test_event_row_is_one_line():
    class Stamp:
        sec = 0
        nanosec = 0
    row = event_row(Stamp, 30, 'telemetry_node', 'строка 1\nстрока 2')
    assert len(row) == len(EVENT_COLUMNS)
    assert row[1:] == ['WARN', 'telemetry_node', 'строка 1 строка 2']
