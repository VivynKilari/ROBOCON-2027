"""Play the first version of the match in the simulator, with interruptions."""

import csv
from importlib.util import find_spec
import math
import os
import signal
import subprocess
import time

import pytest

# Not importorskip: ROS's pytest plugin imports every file in this folder, and a skip during
# the import would stop the other tests as well.
pytestmark = pytest.mark.skipif(
    find_spec('nav2_msgs') is None, reason='Nav2 is not installed, see the README')
# Keeps the test apart from a simulation that is already open on this computer.
os.environ['GZ_PARTITION'] = f'test_match_{os.getpid()}'
os.environ['ROS_DOMAIN_ID'] = '78'

from gz.msgs.pose_v_pb2 import Pose_V  # noqa: E402, I100
from gz.transport import Node as GzNode  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
import rclpy  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from symbiote_interfaces.srv import Retry  # noqa: E402


class Simulation:
    """The running match, seen from outside."""

    def __init__(self, folder, *arguments):
        """Launch everything and wait until it is ready."""
        self.folder = folder
        self.output = (folder / 'launch.log').open('w')
        # An interrupt must reach the launch even if this process ignores it.
        signal.signal(signal.SIGINT, signal.default_int_handler)
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'symbiote_gazebo', 'match_sim.launch.py',
             'controller:=false', 'gz_options:=-r -s --headless-rendering',
             f'log_folder:={folder}', *arguments],
            stdout=self.output, stderr=subprocess.STDOUT, start_new_session=True)
        self.poses = {}
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, '/world/robocon2027/dynamic_pose/info', self._update)
        rclpy.init()
        self.node = rclpy.create_node('test_match')

    def _update(self, msg):
        self.poses.update({p.name: p.position for p in msg.pose})

    def call(self, kind, name, request):
        """Call a service."""
        client = self.node.create_client(kind, name)
        assert client.wait_for_service(60), name
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        return future.result()

    def command(self, name):
        """Start, freeze or resume."""
        return self.call(Trigger, f'/match/{name}', Trigger.Request()).success

    def retry(self, zone):
        """Call a Retry."""
        return self.call(Retry, '/match/retry', Retry.Request(zone=zone)).success

    def start(self):
        """Start as soon as all parts are there."""
        self.wait(lambda: self.command('start'), 60)

    def fail_next(self, times):
        """Let the gripper fail on purpose."""
        self.call(SetParameters, '/fake_gripper/set_parameters', SetParameters.Request(
            parameters=[Parameter('fail', value=times).to_parameter_msg()]))

    def log(self):
        """Return the state log: from, event, to."""
        files = list(self.folder.glob('match_*.csv'))
        if not files:
            return []
        with files[0].open() as file:
            return [tuple(row[2:5]) for row in csv.reader(file)][1:]

    def wait(self, condition, seconds=120):
        """Wait for something."""
        end = time.monotonic() + seconds
        while not condition():
            assert time.monotonic() < end, f'Too late. Log: {self.log()}'
            assert self.process.poll() is None, 'The launch ended'
            time.sleep(0.1)

    def wait_for(self, state, times=1):
        """Wait until a state has been entered."""
        self.wait(lambda: [row[2] for row in self.log()].count(state) >= times)

    def robot(self):
        """Return the robot's x, y, z."""
        p = self.poses['br']
        return p.x, p.y, p.z

    def close(self):
        """Stop everything."""
        self.process.send_signal(signal.SIGINT)
        self.process.wait(40)
        self.gz.unsubscribe('/world/robocon2027/dynamic_pose/info')
        self.node.destroy_node()
        rclpy.shutdown()
        self.output.close()


@pytest.fixture
def simulate(tmp_path):
    """Launch a simulation that is closed after the test."""
    running = []

    def launch(*arguments):
        running.append(Simulation(tmp_path, *arguments))
        return running[-1]
    yield launch
    for simulation in running:
        simulation.close()


def test_tower_with_interruptions(simulate):
    """A whole tower, in spite of a Freeze, a failing gripper and a Retry."""
    sim = simulate()
    assert not sim.command('resume')
    sim.start()
    assert not sim.retry('l1')                  # it has not been on Level 1 yet

    time.sleep(3)
    assert sim.command('freeze')                # while driving
    time.sleep(1)
    before = sim.robot()
    time.sleep(2)
    assert math.dist(before, sim.robot()) < 0.01
    assert sim.command('resume')

    sim.fail_next(1)
    sim.wait_for('PICK')
    assert sim.command('freeze')                # while the gripper works
    time.sleep(3)
    assert sim.log()[-1][2] == 'FROZEN'
    assert sim.command('resume')
    sim.wait_for('GO_TO_SPOT')
    assert ('PICK', 'FAILED', 'DETECT_BLOCK') in sim.log()

    assert sim.retry('l1')                      # while carrying the block
    sim.wait(lambda: sim.log()[-1][2] == 'WAIT_FOR_START')
    assert math.dist(sim.robot(), (-1.85, 2.62, 0.6)) < 0.05
    time.sleep(3)
    sim.start()
    assert sim.log()[-1] == ('WAIT_FOR_START', 'START', 'GO_TO_SPOT')

    sim.wait_for('DONE', 1)
    time.sleep(1)
    tower = sorted((p for name, p in sim.poses.items() if p.z > 0.65 and
                    name.startswith(('earth', 'sky'))), key=lambda p: p.z)
    assert [round(p.z, 2) for p in tower] == pytest.approx([0.775, 1.125, 1.4], abs=0.01)
    for block in tower:
        # A 0.35 m block that is turned by 20 degrees may be 26 mm off the centre.
        assert math.dist((block.x, block.y), (0.0, -2.72)) < 0.026


def test_wrong_order_and_retry_to_start(simulate):
    """A Sky Block is not picked first; the start zone is always possible."""
    sim = simulate('tr_order:=sky,earth', 'auto_start:=true')
    sim.wait_for('DETECT_BLOCK')
    time.sleep(6)
    assert sim.log()[-1][2] == 'DETECT_BLOCK'
    assert 'Rejected: sky' in (sim.folder / 'launch.log').read_text()
    assert sim.retry('start')
    sim.wait(lambda: sim.log()[-1][2] == 'WAIT_FOR_START')
    assert math.dist(sim.robot(), (-4.35, -5.15, 0.0)) < 0.05


def test_gives_up(simulate):
    """After three failures it stops and waits for a Retry."""
    sim = simulate('gripper_fail:=-1', 'auto_start:=true')
    sim.wait_for('STOPPED')
    assert [row[:2] for row in sim.log()].count(('PICK', 'FAILED')) == 3
    assert not sim.command('start')
