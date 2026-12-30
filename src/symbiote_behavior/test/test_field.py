"""Check what the planner believes about the field."""

import math

import pytest
from symbiote_behavior import field


@pytest.mark.parametrize('place, level, expected', [
    ((-2.2, 0.0, 0.0), 1, True),
    ((-2.8, -1.3, 0.0), 1, True),            # partly on the Transfer Area
    ((-2.8, 0.5, 0.0), 1, False),            # through the barrier
    ((2.2, 0.0, 0.0), 1, False),             # the opponent's side
    ((-1.5, 0.0, 0.0), 1, False),            # on the edge of Level 2
    ((-0.8, -0.8, math.pi / 4), 2, True),
    ((-0.3, 0.0, 0.0), 2, False),            # on the pillar
])
def test_free(place, level, expected):
    """The robot may stand on its own side, clear of edges and the pillar."""
    assert field.free(*place, level) is expected


def test_obstacle():
    """A block in the way makes a place unusable."""
    assert not field.free(-2.2, 0.0, 0.0, 1, [(-2.2, 0.3, 0.35)])


def test_route_goes_around():
    """A way is found around the pillar, and each part of it is free."""
    start, goal = (-0.7, -0.7, 0.0), (0.7, 0.7, 0.0)
    assert not field.way_is_free(start, goal, 2)
    way = field.route(start, goal, 2)
    assert way[-1] == goal
    for a, b in zip([start, *way], way):
        assert field.way_is_free(a, b, 2)


@pytest.mark.parametrize('side', [-1, 1])
def test_route_from_l1_retry_zone(side):
    """Both shared Building Spots can be reached from the L1 Retry Zone."""
    start = (-1.85, 2.623, -math.pi / 2)
    goal = (-1.175, side * 2.292, side * math.radians(20))
    way = field.route(start, goal, 1, longest=9.0)
    assert way and way[-1] == goal
