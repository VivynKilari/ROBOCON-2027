"""Check that the controls move the robot in the expected direction."""

import math

import pytest
from symbiote_teleop.driving import combine, DEADBAND, from_keys, shape
from symbiote_teleop.driving import shape_stick, SPEED_MODES, Sticks
from symbiote_teleop.driving import to_velocity

FAST = SPEED_MODES[-1]
TOP = FAST.move


@pytest.mark.parametrize('sticks, heading, expected', [
    # Robot directions: up is forward, right is the robot's right.
    (Sticks(up=1), None, (TOP, 0)),
    (Sticks(right=1), None, (0, -TOP)),
    # Facing up the map, both kinds of directions agree.
    (Sticks(up=1), math.pi / 2, (TOP, 0)),
    (Sticks(right=1), math.pi / 2, (0, -TOP)),
    # Facing right on the map: map up is the robot's left.
    (Sticks(up=1), 0, (0, TOP)),
    (Sticks(right=1), 0, (TOP, 0)),
    # Facing down the map: map up is backwards.
    (Sticks(up=1), -math.pi / 2, (-TOP, 0)),
])
def test_directions(sticks, heading, expected):
    """Stick directions follow the robot or the map."""
    assert to_velocity(sticks, FAST, heading)[:2] == pytest.approx(expected)


def test_turn_left_is_positive():
    """ROS counts turning left as positive."""
    assert to_velocity(from_keys({'turn_left'}), FAST)[2] == FAST.turn


def test_keys():
    """Opposite keys cancel, and diagonals are not faster."""
    assert from_keys({'up', 'down'}).idle
    diagonal = from_keys({'up', 'right'})
    assert math.hypot(diagonal.right, diagonal.up) == pytest.approx(1)


def test_shape():
    """Small movements are ignored, full movement gives full speed."""
    assert shape(DEADBAND / 2) == 0
    assert shape(1) == pytest.approx(1)
    assert shape(-1) == pytest.approx(-1)
    assert shape_stick(0, 0, 0).idle


def test_combine():
    """Moving and turning may come from different devices."""
    assert combine(Sticks(up=1), Sticks(up=0.2, turn=-1)) == Sticks(0, 1, -1)
