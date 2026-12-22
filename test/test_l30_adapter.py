"""Hardware-free checks for L30-specific ROS adapter routing."""

from __future__ import annotations

import threading

import pytest

from realhand_ros2.hand.adapter import HandAdapter
from realhand_ros2.hand.model import get_hand_model_spec


class _Recorder:
    def __init__(self) -> None:
        self.values = None

    def set(self, values):
        self.values = values

    def set_commanded(self, values):
        self.values = values


class _FakeL30:
    def __init__(self) -> None:
        self.position = _Recorder()
        self.speed = _Recorder()
        self.torque = _Recorder()


def _adapter() -> HandAdapter:
    adapter = object.__new__(HandAdapter)
    adapter.spec = get_hand_model_spec("L30")
    adapter._o30 = None
    adapter._hand = _FakeL30()
    adapter._control_lock = threading.RLock()
    return adapter


def test_l30_routes_native_commands_to_correct_python_api():
    adapter = _adapter()
    values = [10.0] * 17

    adapter.set_angles(values)
    assert adapter._hand.position.values == [10] * 17

    adapter.set_speeds(values)
    assert adapter._hand.speed.values == [10] * 17

    adapter.set_torques(values)
    assert adapter._hand.torque.values == [10] * 17


def test_l30_rejects_non_native_or_wrong_length_vectors():
    adapter = _adapter()
    with pytest.raises(ValueError, match="integer native"):
        adapter.set_angles([0.5] * 17)
    with pytest.raises(ValueError, match="exactly 17"):
        adapter.set_angles([0.0] * 16)
