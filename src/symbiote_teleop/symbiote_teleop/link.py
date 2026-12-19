"""The controller's connection to the simulation."""

import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import ControlWorld, SetEntityPose
from sensor_msgs.msg import Image, JointState, Joy, Range
from std_msgs.msg import String

# Only the newest message matters.
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
SIDES = ('front', 'left', 'right')


class RobotLink(Node):
    """Sends commands and keeps the latest state of the robot."""

    def __init__(self):
        """Connect to the robot's topics and the simulator's services."""
        super().__init__('controller')
        self.start = [
            self.declare_parameter(name, value).value for name, value in
            (('start_x', -4.35), ('start_y', -5.15), ('start_yaw', math.pi / 2))]
        self.robot = self.declare_parameter('robot', 'br').value
        world = '/world/' + self.declare_parameter('world', 'robocon2027').value

        self.pose = None             # x, y, heading
        self.speed = 0.0             # m/s
        self.tipped = False
        self.sim_rate = None         # simulated seconds per real second
        self.ranges = {}             # side: metres, or None when out of range
        self.gamepad = None          # latest Joy message
        self.on_restart = lambda: None
        self.on_image = lambda image: None
        self.legs_out = False        # whether the robot stands raised
        self.skill = ('idle', '')    # state and text from the skills node
        self.on_skill = lambda state, text: None
        self._stamp = None
        self._heard = 0.0
        self._rate_mark = None
        self._camera = None

        self._command = self.create_publisher(Twist, 'cmd_vel', 10)
        self._skill = self.create_publisher(String, 'skill', 10)
        self.create_subscription(String, 'skill_status', self._skill_status, 10)
        self._world = self.create_client(ControlWorld, world + '/control')
        self._set_pose = self.create_client(SetEntityPose, world + '/set_pose')
        self.create_subscription(Odometry, 'odom', self._odometry, LATEST)
        self.create_subscription(Joy, 'joy', self._joy, LATEST)
        self.create_subscription(JointState, 'joint_states', self._joints, LATEST)
        for side in SIDES:
            self.create_subscription(
                Range, f'range/{side}',
                lambda msg, side=side: self._range(side, msg), LATEST)

    @property
    def live(self):
        """Whether the robot's position is arriving."""
        return time.monotonic() - self._heard < 1.0

    @property
    def paused(self):
        """Whether the simulator is there but not running."""
        return not self.live and self._world.service_is_ready()

    def send(self, forward, left, turn):
        """Send a velocity command."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = forward, left, turn
        self._command.publish(msg)

    @property
    def busy(self):
        """Whether the robot is doing something by itself."""
        return self.skill[0] == 'busy'

    def run_skill(self, name):
        """Ask the robot to do something by itself."""
        if not self._skill.get_subscription_count():
            return False
        self._skill.publish(String(data=name))
        return True

    def show_camera(self, on):
        """Receive camera images only while they are shown; they cost speed."""
        if on and self._camera is None:
            self._camera = self.create_subscription(
                Image, 'camera/color/image_raw',
                lambda image: self.on_image(image), LATEST)
        elif not on and self._camera is not None:
            self.destroy_subscription(self._camera)
            self._camera = None

    def resume(self):
        """Let a paused simulation run."""
        return self._control(reset=False)

    def reset_match(self):
        """Put the robot and every block back, and run."""
        return self._control(reset=True)

    def robot_to_start(self):
        """Put only the robot back in its start zone."""
        if not self._set_pose.service_is_ready():
            return False
        request = SetEntityPose.Request()
        request.entity.name = self.robot
        request.entity.type = Entity.MODEL
        x, y, yaw = self.start
        request.pose.position.x, request.pose.position.y = x, y
        request.pose.position.z = 0.01
        request.pose.orientation.z = math.sin(yaw / 2)
        request.pose.orientation.w = math.cos(yaw / 2)
        self._set_pose.call_async(request)
        return True

    def _control(self, reset):
        if not self._world.service_is_ready():
            return False
        request = ControlWorld.Request()
        request.world_control.pause = False
        request.world_control.reset.all = reset
        self._world.call_async(request)
        return True

    def _odometry(self, msg):
        now = time.monotonic()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._stamp is not None and stamp < self._stamp - 0.5:
            self._rate_mark = None
            self.on_restart()
        if self._rate_mark is None or now - self._heard > 1.0:
            self._rate_mark = (now, stamp)
        elif now - self._rate_mark[0] > 1.0:
            self.sim_rate = (
                (stamp - self._rate_mark[1]) / (now - self._rate_mark[0]))
            self._rate_mark = (now, stamp)
        self._stamp, self._heard = stamp, now

        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y ** 2 + q.z ** 2))
        self.pose = (p.x, p.y, heading)
        self.tipped = 1 - 2 * (q.x ** 2 + q.y ** 2) < 0.7
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def _skill_status(self, msg):
        state, _, text = msg.data.partition(' ')
        self.skill = (state, text)
        self.on_skill(state, text)

    def _range(self, side, msg):
        self.ranges[side] = (
            msg.range if msg.min_range <= msg.range <= msg.max_range else None)

    def _joints(self, msg):
        self.legs_out = any(
            position > 0.02 for name, position in zip(msg.name, msg.position)
            if name.startswith('leg_'))

    def _joy(self, msg):
        self.gamepad = msg
