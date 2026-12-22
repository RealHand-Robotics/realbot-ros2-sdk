"""Regression checks for exact O30 command conversion at the ROS boundary."""

import pytest

from realhand_ros2.hand.o30 import O30_JOINTS, raw_values


def test_o30_ros_state_values_round_trip_to_integer_commands():
    assert len(O30_JOINTS) == len(set(O30_JOINTS)) == 20
    assert raw_values([float(value) for value in range(20)]) == tuple(range(20))


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 0.5, 256, -1, True])
def test_o30_rejects_invalid_ros_command_before_writing(bad):
    with pytest.raises(ValueError, match="integers in 0..255"):
        raw_values([0] * 19 + [bad])


def test_o30_rejects_partial_joint_vectors():
    with pytest.raises(ValueError, match="exactly 20"):
        raw_values([0] * 19)
