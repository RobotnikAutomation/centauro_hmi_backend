import math
from unittest.mock import Mock

from geometry_msgs.msg import Twist
import pytest

from teleoperation_mock.base import MockBase


def make_base():
    base = MockBase.__new__(MockBase)
    base._timeout = 0.5
    base._pose = [0.0, 0.0, 0.0]
    base._velocity = [0.0, 0.0, 0.0]
    base._last_tick = 100.0
    base._last_command = 100.0
    base._tf_publisher = None
    base.get_logger = Mock(return_value=Mock())
    return base


def test_base_integrates_real_twist_and_stops_on_timeout(monkeypatch):
    now = [100.0]
    monkeypatch.setattr('teleoperation_mock.base.time.monotonic', lambda: now[0])
    base = make_base()
    command = Twist()
    command.linear.x = 1.0
    command.angular.z = math.pi
    base._on_velocity(command)
    now[0] += 0.5
    base._tick()
    assert base._pose == pytest.approx([1.0 / math.pi, 1.0 / math.pi, math.pi / 2])
    pose = list(base._pose)
    now[0] += 0.1
    base._tick()
    assert base._pose == pose
    assert base._velocity == [0.0, 0.0, 0.0]


def test_invalid_base_command_does_not_refresh_watchdog(monkeypatch):
    now = [100.0]
    monkeypatch.setattr('teleoperation_mock.base.time.monotonic', lambda: now[0])
    base = make_base()
    valid = Twist()
    valid.linear.x = 0.5
    base._on_velocity(valid)
    now[0] += 0.4
    invalid = Twist()
    invalid.linear.z = 1.0
    base._on_velocity(invalid)
    assert base._last_command == 100.0
    base.get_logger.return_value.warning.assert_called_once()
    now[0] += 0.2
    base._tick()
    assert base._velocity == [0.0, 0.0, 0.0]
