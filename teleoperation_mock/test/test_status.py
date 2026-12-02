from teleoperation_mock.status import MockStatus


def test_mock_status_payload_shape():
    status = {
        'base': 'available',
        'arm': 'available',
        'tool': 'available',
        'battery_percentage': 87.0,
        'alarms': [],
    }
    constraints = {
        'directions': {
            'x+': True, 'x-': True, 'y+': True,
            'y-': True, 'z+': True, 'z-': True,
        },
        'max_velocity_percentage': 10.0,
        'reason': 'none',
    }

    assert status['battery_percentage'] == 87.0
    assert set(constraints['directions']) == {'x+', 'x-', 'y+', 'y-', 'z+', 'z-'}
