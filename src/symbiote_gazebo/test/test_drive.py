"""Drive the robot into the arena's obstacles and check that it stays sane."""

import math

import pytest
from symbiote_gazebo.headless import HeadlessRobot, isolate

isolate()
NORTH, SOUTH, WEST = math.pi / 2, -math.pi / 2, math.pi
STEP = 0.1  # seconds between commands


class Robot(HeadlessRobot):
    """The robot, driven by speed."""

    def __init__(self, x, y, yaw):
        """Start on the ground."""
        super().__init__(x, y, 0, yaw)

    def coast(self, seconds):
        """Run the simulation without sending a command."""
        return self.run(seconds)

    def drive(self, speed, seconds):
        """Drive forward (or back) and return the track."""
        track = []
        for _ in range(round(seconds / STEP)):
            self.velocity(speed, 0, 0)
            track += self.run(STEP)
        return track


@pytest.mark.parametrize('speed', [0.5, 2.0])
@pytest.mark.parametrize('place', [
    pytest.param((-5.0, -4.0, WEST), id='boundary'),
    pytest.param((-3.5, -3.6, NORTH), id='stairs'),
    pytest.param((-1.5, -3.9, NORTH), id='level_1'),
])
def test_hit_and_reverse(place, speed):
    """Pushing against an obstacle must not tip the robot, nor reversing lift it."""
    robot = Robot(*place)
    track = robot.drive(speed, 2)
    stuck = track[-1]
    track += robot.drive(-speed, 1.0)
    # A hard hit may jolt the robot for a moment, but it has to settle flat.
    assert max(point[2] for point in track) < 0.08
    assert max(abs(point[3]) for point in track) < 0.3
    for _, _, height, pitch, _ in (stuck, track[-1]):
        assert abs(height) < 0.005
        assert abs(pitch) < 0.01
    assert math.dist(stuck[:2], track[-1][:2]) > 0.2


def test_climbs_ramp():
    """The ramp leads up to the Transfer Area, 0.6 m high."""
    robot = Robot(-3.5, 3.6, SOUTH)
    assert robot.drive(0.7, 7)[-1][2] == pytest.approx(0.6, abs=0.03)


def test_holds_on_ramp():
    """Without a command the robot brakes, even on the slope."""
    robot = Robot(-3.5, 3.6, SOUTH)
    robot.drive(0.7, 4)
    robot.coast(1.5)
    track = robot.coast(2)
    assert track[0][2] > 0.1
    assert math.dist(track[0][:3], track[-1][:3]) < 0.02


def test_stops_without_commands():
    """A lost controller must not leave the robot driving."""
    robot = Robot(-4.35, -4.0, NORTH)
    robot.drive(0.5, 1)
    robot.coast(1)
    track = robot.coast(0.5)
    assert math.dist(track[0][:2], track[-1][:2]) < 0.005
