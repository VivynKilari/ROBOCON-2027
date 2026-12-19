"""Drive the robot into the arena's obstacles and check that it stays sane."""

import math
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import gz.math  # noqa: F401, the pose type returned by gz.sim needs it
from gz.msgs.twist_pb2 import Twist
from gz.sim import Link, Model, TestFixture, World, world_entity
from gz.transport import Node
import pytest
from symbiote_gazebo.robot_world import world_with_robot

# Keeps the test apart from a simulation that is already open on this computer.
os.environ['GZ_PARTITION'] = f'test_drive_{os.getpid()}'

NORTH, SOUTH, WEST = math.pi / 2, -math.pi / 2, math.pi
WORLD = Path(__file__).parents[1] / 'worlds' / 'robocon2027.sdf'
STEP = 0.1  # seconds between commands


class Robot:
    """The robot in a headless simulation that runs only when told to."""

    def __init__(self, folder, x, y, yaw):
        """Load the arena with the robot at the given place."""
        xacro = Path(get_package_share_directory('symbiote_description'))
        urdf = subprocess.run(
            ['xacro', str(xacro / 'urdf' / 'br.urdf.xacro')],
            capture_output=True, text=True, check=True).stdout
        path = folder / 'world.sdf'
        tree = ElementTree.fromstring(
            world_with_robot(WORLD, urdf, 'br', (x, y, 0, 0, 0, yaw)))
        # Camera rendering needs a graphics card and does not matter here.
        world = tree.find('world')
        world.remove(world.find('plugin[@name="gz::sim::systems::Sensors"]'))
        path.write_text(ElementTree.tostring(tree, encoding='unicode'))
        self.track = []
        self.fixture = TestFixture(str(path))
        self.fixture.on_post_update(self._record)
        self.fixture.finalize()
        self.node = Node()
        self.publisher = self.node.advertise('/br/cmd_vel', Twist)
        time.sleep(0.5)
        self.drive(0, 0.3)

    def _record(self, _info, ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, 'br'))
        pose = Link(model.link_by_name(ecm, 'base_link')).world_pose(ecm)
        if pose is not None:
            self.track.append((pose.x(), pose.y(), pose.z(), pose.pitch()))

    def coast(self, seconds):
        """Run the simulation without sending a command."""
        self.track = []
        self.fixture.server().run(True, round(seconds / 0.002), False)
        return self.track

    def drive(self, speed, seconds):
        """Drive forward (or back) and return the track: x, y, z, pitch."""
        message = Twist()
        message.linear.x = float(speed)
        track = []
        for _ in range(round(seconds / STEP)):
            self.publisher.publish(message)
            time.sleep(0.01)
            track += self.coast(STEP)
        return track


@pytest.mark.parametrize('speed', [0.5, 2.0])
@pytest.mark.parametrize('place', [
    pytest.param((-5.0, -4.0, WEST), id='boundary'),
    pytest.param((-3.5, -3.6, NORTH), id='stairs'),
    pytest.param((-1.5, -3.9, NORTH), id='level_1'),
])
def test_hit_and_reverse(tmp_path, place, speed):
    """Pushing against an obstacle must not tip the robot, nor reversing lift it."""
    robot = Robot(tmp_path, *place)
    track = robot.drive(speed, 2)
    stuck = track[-1]
    track += robot.drive(-speed, 0.8)
    # A hard hit may jolt the robot for a moment, but it has to settle flat.
    assert max(point[2] for point in track) < 0.08
    assert max(abs(point[3]) for point in track) < 0.3
    for _, _, height, pitch in (stuck, track[-1]):
        assert abs(height) < 0.005
        assert abs(pitch) < 0.01
    assert math.dist(stuck[:2], track[-1][:2]) > 0.2


def test_climbs_ramp(tmp_path):
    """The ramp leads up to the Transfer Area, 0.6 m high."""
    robot = Robot(tmp_path, -3.5, 3.6, SOUTH)
    assert robot.drive(0.7, 7)[-1][2] == pytest.approx(0.6, abs=0.03)


def test_holds_on_ramp(tmp_path):
    """Without a command the robot brakes, even on the slope."""
    robot = Robot(tmp_path, -3.5, 3.6, SOUTH)
    robot.drive(0.7, 4)
    robot.coast(1.5)
    track = robot.coast(2)
    assert track[0][2] > 0.1
    assert math.dist(track[0][:3], track[-1][:3]) < 0.02


def test_stops_without_commands(tmp_path):
    """A lost controller must not leave the robot driving."""
    robot = Robot(tmp_path, -4.35, -4.0, NORTH)
    robot.drive(0.5, 1)
    robot.coast(1)
    track = robot.coast(0.5)
    assert math.dist(track[0][:2], track[-1][:2]) < 0.005
