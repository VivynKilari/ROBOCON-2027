"""Run the arena and robot without windows, one step at a time, for tests."""

import os
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import gz.math  # noqa: F401, the poses returned by gz.sim need it
from gz.msgs.double_pb2 import Double
from gz.msgs.model_pb2 import Model as JointStates
from gz.msgs.stringmsg_pb2 import StringMsg
from gz.msgs.twist_pb2 import Twist
from gz.sim import Link, Model, TestFixture, World, world_entity
from gz.transport import Node
from symbiote_behavior import field
from symbiote_behavior.skills import Body, Thing
from symbiote_gazebo.robot_world import world_with_robot

STEP = 0.004  # seconds, as in the world file


def robot_urdf():
    """Return the robot as URDF text."""
    share = Path(get_package_share_directory('symbiote_description'))
    return subprocess.run(['xacro', str(share / 'urdf' / 'br.urdf.xacro')],
                          capture_output=True, text=True, check=True).stdout


def isolate():
    """Keep this process apart from simulations open on the same computer."""
    os.environ['GZ_PARTITION'] = f'headless_{os.getpid()}'


class HeadlessRobot(Body):
    """The robot in a simulation that runs only when told to."""

    def __init__(self, x, y, z, yaw, urdf=None, rendering=False, extra=()):
        """Load the arena with the robot at a place."""
        super().__init__(pose=(x, y, z, yaw))
        world = Path(get_package_share_directory('symbiote_gazebo')) / 'worlds'
        tree = ElementTree.fromstring(world_with_robot(
            world / 'robocon2027.sdf', urdf or robot_urdf(), 'br',
            (x, y, z, 0, 0, yaw)))
        for model in extra:
            tree.find('world').append(ElementTree.fromstring(model))
        if not rendering:
            sensors = 'plugin[@name="gz::sim::systems::Sensors"]'
            tree.find('world').remove(tree.find('world').find(sensors))
        self._file = tempfile.NamedTemporaryFile('w', suffix='.sdf')
        self._file.write(ElementTree.tostring(tree, encoding='unicode'))
        self._file.flush()
        self.track = []          # x, y, z, pitch, roll of the robot
        self._puts = {}
        self.fixture = TestFixture(self._file.name)
        self.fixture.on_pre_update(self._before)
        self.fixture.on_post_update(self._after)
        self.fixture.finalize()
        self.node = Node()
        self._velocity = self.node.advertise('/br/cmd_vel', Twist)
        self._grip = self.node.advertise('/br/grip', StringMsg)
        self._joints = {}
        self.node.subscribe(JointStates, '/br/joint_states', self._joint_states)
        self.commanded = (0.0, 0.0, 0.0)
        self.run(0.3)

    def _before(self, _info, ecm):
        puts, self._puts = self._puts, {}
        for name, pose in puts.items():
            Model(World(world_entity(ecm)).model_by_name(ecm, name)).set_world_pose_cmd(
                ecm, gz.math.Pose3d(*pose))

    def _after(self, info, ecm):
        self.now = info.sim_time.total_seconds()
        world = World(world_entity(ecm))
        base = Link(Model(world.model_by_name(ecm, 'br')).link_by_name(ecm, 'base_link'))
        pose = base.world_pose(ecm)
        if pose is None:
            return
        self.pose = (pose.x(), pose.y(), pose.z(), pose.yaw())
        self.track.append((pose.x(), pose.y(), pose.z(), pose.pitch(), pose.roll()))
        if info.iterations % 5:
            return
        for entity in world.models(ecm):
            model = Model(entity)
            name = model.name(ecm)
            if field.kind(name or ''):
                p = Link(model.link_by_name(ecm, 'link')).world_pose(ecm)
                q = p.rot()
                axes = [q.rotate_vector(gz.math.Vector3d(*axis)) for axis in
                        ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
                self.things[name] = Thing(name, p.x(), p.y(), p.z(), tuple(
                    tuple(getattr(a, c)() for a in axes) for c in 'xyz'))

    def _joint_states(self, msg):
        for joint in msg.joint:
            self.joints[joint.name] = joint.axis1.position

    def joint(self, name, position):
        """Move a joint to a position."""
        if name not in self._joints:
            self._joints[name] = self.node.advertise(f'/br/joint/{name}', Double)
            time.sleep(0.05)
        msg = Double()
        msg.data = float(position)
        self._joints[name].publish(msg)

    def velocity(self, forward, left, turn):
        """Drive."""
        self.commanded = (forward, left, turn)
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, self.commanded)
        self._velocity.publish(msg)

    def grip(self, names):
        """Hold objects to the clamp, or let go."""
        msg = StringMsg()
        msg.data = ' '.join(names)
        self._grip.publish(msg)

    def put(self, name, x, y, z, pitch, yaw=0.0):
        """Move an object."""
        self._puts[name] = (x, y, z, 0, pitch, yaw)

    def run(self, seconds):
        """Run for a while and return the track."""
        self.track = []
        time.sleep(0.004)        # lets messages arrive
        self.fixture.server().run(True, max(1, round(seconds / STEP)), False)
        return self.track

    def do(self, skill, each=None, tick=0.04):
        """Run a skill to its end and return the track of the whole run."""
        track = []
        for _ in skill:
            track += self.run(tick)
            if each:
                each()
        self.run(0.2)
        return track + self.track
