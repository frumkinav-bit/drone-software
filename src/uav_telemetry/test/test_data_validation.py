import math

from uav_telemetry.alerts_logic import add_data_alert
from uav_telemetry.data_validation import find_problems
from uav_telemetry.diagnostics_logic import ALERT_INFO

GOOD = {'latitude': 55.7, 'longitude': 37.6, 'altitude_m': 10.0, 'speed_mps': 3.0, 'roll_deg': 0.0,
        'pitch_deg': 0.0, 'yaw_deg': 90.0, 'battery_voltage_v': 15.2, 'battery_percent': 50, 'link_state': 2}


def test_good_values():
    assert find_problems(GOOD) == []


def test_unknown_battery_is_not_a_problem():
    assert find_problems(dict(GOOD, battery_percent=-1)) == []


def test_nan_and_inf_found():
    assert len(find_problems(dict(GOOD, latitude=math.nan))) == 1
    assert len(find_problems(dict(GOOD, speed_mps=math.inf))) == 1


def test_ranges():
    assert find_problems(dict(GOOD, battery_percent=150))
    assert find_problems(dict(GOOD, link_state=7))
    assert find_problems(dict(GOOD, longitude=200.0))
    assert find_problems(dict(GOOD, speed_mps=-1.0))


def test_missing_field_is_problem():
    values = dict(GOOD)
    del values['latitude']
    assert find_problems(values)


def test_values_not_modified():
    values = dict(GOOD, latitude=math.nan)
    find_problems(values)
    assert math.isnan(values['latitude'])


def test_add_data_alert_no_duplicates():
    assert add_data_alert(['LINK_WEAK'], []) == ['LINK_WEAK']
    once = add_data_alert(['LINK_WEAK'], ['x'])
    assert once == ['LINK_WEAK', 'BAD_DATA']
    assert add_data_alert(once, ['x']) == once


def test_bad_data_has_description():
    assert 'BAD_DATA' in ALERT_INFO
