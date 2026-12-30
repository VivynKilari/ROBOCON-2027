"""Runs the skills when asked to on the skill topic."""

import math

from geometry_msgs.msg import Twist
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from symbiote_behavior import field
from symbiote_behavior.skills import Body, JOINTS, SkillError, Skills, Thing

LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class RosBody(Body):
    """The robot, reached over ROS topics."""

    def __init__(self, node):
        """Connect to the topics."""
        super().__init__()
        self._velocity = node.create_publisher(Twist, 'cmd_vel', 10)
        self._grip = node.create_publisher(String, 'grip', 10)
        self._joints = {
            name: node.create_publisher(Float64, f'joint_command/{name}', 10)
            for name in JOINTS}
        world = '/world/' + node.declare_parameter('world', 'robocon2027').value
        self._set_pose = node.create_client(SetEntityPose, world + '/set_pose')
        node.create_subscription(JointState, 'joint_states', self._joint_states, LATEST)
        # Object positions come straight from the simulator until the robot can find
        # them with its camera. Not over the ROS bridge, because it drops the names.
        self._latest = None
        self._things = {}
        self._gz = GzNode()
        self._topic = world + '/dynamic_pose/info'
        self._gz.subscribe(Pose_V, self._topic, self._objects)

    def close(self):
        """Stop listening to Gazebo, which would crash the program at its end."""
        self._gz.unsubscribe(self._topic)

    @property
    def things(self):
        """Where every game object is."""
        # There are many, so they are only unpacked when somebody looks.
        latest, self._latest = self._latest, None
        if latest is not None:
            for item in latest.pose:
                if field.kind(item.name):
                    self._things[item.name] = self._thing(item)
        return self._things

    @things.setter
    def things(self, value):
        self._things = value

    @staticmethod
    def _thing(item):
        p, q = item.position, item.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        return Thing(item.name, p.x, p.y, p.z, (
            (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y))))

    def _objects(self, msg):
        self._latest = msg

    def odometry(self, msg):
        """Take over the robot's pose and the time."""
        p, q, stamp = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
        self.now = stamp.sec + stamp.nanosec * 1e-9
        self.pose = (p.x, p.y, p.z, math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def _joint_states(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def joint(self, name, position):
        """Move a joint to a position."""
        self._joints[name].publish(Float64(data=float(position)))

    def velocity(self, forward, left, turn):
        """Drive."""
        msg = Twist()
        msg.linear.x, msg.linear.y = float(forward), float(left)
        msg.angular.z = float(turn)
        self._velocity.publish(msg)

    def grip(self, names):
        """Hold objects to the clamp, or let go."""
        self._grip.publish(String(data=' '.join(names)))

    def put(self, name, x, y, z, pitch, yaw=0.0):
        """Move an object in the simulator."""
        request = SetEntityPose.Request()
        request.entity.name, request.entity.type = name, Entity.MODEL
        position = request.pose.position
        position.x, position.y, position.z = float(x), float(y), float(z)
        turn = request.pose.orientation                 # first pitch, then yaw
        turn.x = -math.sin(pitch / 2) * math.sin(yaw / 2)
        turn.y = math.sin(pitch / 2) * math.cos(yaw / 2)
        turn.z = math.cos(pitch / 2) * math.sin(yaw / 2)
        turn.w = math.cos(pitch / 2) * math.cos(yaw / 2)
        self._set_pose.call_async(request)


class SkillsNode(Node):
    """
    Runs one skill at a time.

    Topic skill takes: grab, place, flip, climb, deliver pair, deliver sky,
    deliver mustika, cancel, reset. Topic skill_status answers with a state (busy,
    done, failed, cancelled or idle), a space, and a text to show.
    """

    def __init__(self):
        """Wait for commands."""
        super().__init__('skills')
        self.body = RosBody(self)
        self.skills = Skills(self.body)
        self._running = None
        self._name = ''
        self._status = self.create_publisher(String, 'skill_status', 10)
        self.create_subscription(String, 'skill', self._command, 10)
        self.create_subscription(Odometry, 'odom', self._odometry, LATEST)

    def _command(self, msg):
        name, _, what = msg.data.partition(' ')
        if name in ('cancel', 'reset'):
            self._cancel()
            if name == 'reset':
                self.skills.reset()
                self._say('idle')
            return
        if self._running:
            self._say('busy', f'{self._name} (cancel it first)')
            return
        choices = {'grab': self.skills.grab, 'place': self.skills.place,
                   'flip': self.skills.flip, 'climb': self.skills.climb}
        if name == 'deliver' and what in ('pair', 'sky', 'mustika'):
            self._running = self.skills.deliver(what)
        elif name in choices:
            self._running = choices[name]()
        else:
            self.get_logger().warning(f'Unknown skill: {msg.data}')
            return
        self._name = msg.data.capitalize()
        self._say('busy', self._name)

    def _cancel(self):
        if self._running:
            self._running.close()
            self._running = None
            self.body.velocity(0.0, 0.0, 0.0)
            self._say('cancelled', self._name)

    def _say(self, state, text=''):
        self._status.publish(String(data=f'{state} {text}'))

    def _odometry(self, msg):
        # Each new position moves the skill on by one step, so it follows the
        # simulator's time and waits while the simulation is paused.
        before = self.body.now
        self.body.odometry(msg)
        restarted = self.body.now < before - 0.5
        if restarted:
            self._cancel()
            self.skills.reset()
            self._say('idle')
        if self._running is None:
            return
        try:
            next(self._running)
        except StopIteration:
            self._running = None
            self._say('done', self._name)
        except SkillError as error:
            self._running = None
            self.body.velocity(0.0, 0.0, 0.0)
            self._say('failed', f'{self._name}: {error}')


def main(args=None):
    """Run until stopped."""
    rclpy.init(args=args)
    node = SkillsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.body.close()
    rclpy.try_shutdown()
