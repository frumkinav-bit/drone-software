from uav_autopilot.px4_health import classify


def full(t):
    return {key: t for key in ('status', 'global', 'local', 'attitude', 'battery', 'failsafe')}


def test_waiting_at_start():
    waiting, lost_required, lost_optional = classify({'status': 0.0}, 1.0, 3.0, 10.0)
    assert set(waiting) == {'global', 'local', 'attitude'}
    assert lost_required == [] and lost_optional == []


def test_all_fresh():
    assert classify(full(5.0), 6.0, 3.0, 10.0) == ([], [], [])


def test_required_lost():
    seen = full(5.0)
    seen['local'] = 1.0
    assert classify(seen, 6.0, 3.0, 10.0) == ([], ['local'], [])


def test_optional_lost_later_than_required():
    seen = full(0.0)
    # 5 с тишины: обязательные уже потеряны, необязательные ещё нет
    assert classify(seen, 5.0, 3.0, 10.0)[2] == []
    assert classify(seen, 11.0, 3.0, 10.0)[2] == ['battery', 'failsafe']


def test_boundary_is_not_lost():
    assert classify(full(0.0), 3.0, 3.0, 10.0)[1] == []


def test_never_received_optional_is_not_lost():
    seen = {key: 5.0 for key in ('status', 'global', 'local', 'attitude')}
    assert classify(seen, 6.0, 3.0, 10.0) == ([], [], [])
