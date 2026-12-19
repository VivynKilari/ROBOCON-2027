"""Run the Builder Robot's skills in the simulated arena."""

import math

import pytest
from symbiote_behavior import field
from symbiote_behavior.skills import SkillError, Skills
from symbiote_gazebo.headless import HeadlessRobot, isolate

isolate()
LOWER, UPPER, SKY = 'earth_block_red_01', 'earth_block_red_02', 'sky_block_01'
QUARTER = math.pi / 4


def robot_at(*pose):
    """Return a robot standing somewhere, and its skills."""
    robot = HeadlessRobot(*pose)
    return robot, Skills(robot)


def build(robot, x, y, floor, sky=None, yaw=0.0):
    """Put a tower on the field; sky is the Sky Block's pitch."""
    for name, height in ((LOWER, 0.176), (UPPER, 0.527)):
        robot.put(name, x, y, floor + height, 0.0, yaw)
    if sky is not None:
        robot.put(SKY, x, y, floor + 0.803, sky, yaw)
    robot.run(0.5)


def assert_at(thing, x, y, bottom, within=0.03):
    """Check that an object stands level where it should."""
    assert math.dist((thing.x, thing.y), (x, y)) < within
    assert thing.bottom == pytest.approx(bottom, abs=0.01)


def assert_flat(track, limit=0.03):
    """Check that the robot never leaned noticeably."""
    assert max(max(abs(p[3]), abs(p[4])) for p in track) < limit


def test_climbs_up_and_down():
    """The robot stays level on its way up to Level 2 and down again."""
    robot, skills = robot_at(-2.2, 0.0, 0.6, 0.0)
    assert_flat(robot.do(skills.climb()))
    assert skills.level() == 2
    assert_flat(robot.do(skills.climb()))
    assert skills.level() == 1
    assert robot.pose[2] == pytest.approx(0.6, abs=0.005)


@pytest.mark.parametrize('start, spot', [
    ((-2.15, -1.25, 0.6, 0.0), (-1.25, -1.25, field.L2_Z)),
    ((-2.15, -2.0, 0.6, -math.pi / 2), (-field.BY_BARRIER, -field.BY_BARRIER, field.L1_Z)),
    ((-0.8, -2.3, 0.6, 0.0), (0.0, -field.BY_BARRIER, field.L1_Z)),
], ids=['level_2', 'level_1', 'centre_line'])
def test_pair(start, spot):
    """Two stacked Earth Blocks are fetched and stand upright on the spot."""
    robot, skills = robot_at(-2.3, -1.3, 0.6, math.pi)
    robot.do(skills.deliver('pair'))
    robot.do(skills.grab())
    assert len(skills.held) == 2
    names = list(skills.held)
    robot.do(skills.drive(-2.2, robot.pose[1], robot.pose[3]))
    robot.do(skills.drive(-2.15, -2.15, start[3]))
    robot.do(skills.drive(*start[:2], start[3]))
    robot.do(skills.place())
    robot.run(0.5)
    x, y, floor = spot
    assert_at(robot.things[names[0]], x, y, floor)
    assert_at(robot.things[names[1]], x, y, floor + field.EARTH)


def test_sky_block_tops_tower():
    """The Sky Block is carried up to Level 2 and lands with red on top."""
    robot, skills = robot_at(-2.3, -1.3, 0.6, math.pi)
    build(robot, -1.25, -1.25, field.L2_Z)
    robot.do(skills.deliver('sky'))
    robot.do(skills.grab())
    name = skills.held[0]
    robot.do(skills.drive(-2.2, 0.0, 0.0))
    robot.do(skills.climb())
    robot.do(skills.place())
    robot.run(0.5)
    assert_at(robot.things[name], -1.25, -1.25, field.L2_Z + 2 * field.EARTH)
    assert robot.things[name].axis(2)[2] > 0.99


def test_flip():
    """A Sky Block showing blue is turned to show red, on the same tower."""
    robot, skills = robot_at(-0.9, 0.0, 0.9, 0.0)
    build(robot, -1.25, -1.25, field.L2_Z, sky=math.pi, yaw=QUARTER)
    assert robot.things[SKY].axis(2)[2] < -0.99
    robot.do(skills.flip())
    robot.run(0.5)
    assert_at(robot.things[SKY], -1.25, -1.25, field.L2_Z + 2 * field.EARTH)
    assert robot.things[SKY].axis(2)[2] > 0.99


def test_mustika():
    """The Mustika is received, carried up and left on the Central Pillar."""
    robot, skills = robot_at(-2.3, -1.0, 0.6, math.pi)
    robot.do(skills.deliver('mustika'))
    assert skills.held == ['mustika']
    robot.do(skills.drive(-2.2, 0.0, 0.0))
    robot.do(skills.climb())
    robot.do(skills.place())
    robot.run(1.0)
    ball = robot.things['mustika']
    assert math.hypot(ball.x, ball.y) < 0.01
    assert ball.z == pytest.approx(field.BALL_ON_PILLAR, abs=0.005)


def test_refuses():
    """What cannot be done is refused with a reason, and nothing moves."""
    robot, skills = robot_at(-4.35, -5.15, 0.0, 0.0)
    for skill in (skills.grab, skills.place, skills.climb, skills.flip):
        with pytest.raises(SkillError):
            robot.do(skill())
    assert math.dist(robot.pose[:2], (-4.35, -5.15)) < 0.01
