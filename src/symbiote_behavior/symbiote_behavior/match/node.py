"""
The ROS side of the match logic.

Turns the state machine's wishes into Nav2 goals, gripper goals and small corrections
by camera, and reports the results back. The rules and the flow are in rules.py and
machine.py.
"""

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from symbiote_behavior import field
from symbiote_behavior.match.log import StateLog
from symbiote_behavior.match.machine import Event, MatchMachine, Robot, State
from symbiote_behavior.match.rules import EARTH, L1_ZONE, RuleViolation, SPOTS
from symbiote_interfaces.action import HandleBlock
from symbiote_interfaces.srv import Retry
import tf2_geometry_msgs
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
KEEP_LAST = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

TRANSFER_VIEW = (-2.3, -1.3, math.pi)       # sees the whole Transfer Area
APPROACH, STAND, VIEW = 1.25, 0.95, 2.0     # from the robot's centre to the spot
L1_RETRY = (-1.85, 2.62)
# The camera must be able to look at the tower from VIEW without leaving Level 1.
POSSIBLE_SPOTS = ('l1_shared_south', 'l1_shared_north')

ALIGNED = (0.012, 0.015)                    # m, rad
SEEN_TIMES = 5                              # pictures in a row before it counts
NEAR = 0.25                                 # how far off a spot or tower may appear
STANDS = 0.06                               # how far off a verified block may be


def yaw_of(q):
    """Return the heading of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def middle(values):
    """Return the median."""
    return sorted(values)[len(values) // 2]


class MatchNode(Node, Robot):
    """Runs a MatchMachine on the robot."""

    def __init__(self):
        """Connect to Nav2, the detector and the gripper."""
        super().__init__('match')
        self.frame = self._param('field_frame', 'odom')
        spot = self._param('spot', 'l1_shared_south')
        if spot not in POSSIBLE_SPOTS:
            raise ValueError(f'spot must be one of {POSSIBLE_SPOTS}')
        self.spot = SPOTS[spot]
        self.start_zone = (self._param('start_x', -4.35), self._param('start_y', -5.15))
        self.log = StateLog(
            self._param('log_folder', '~/symbiote_match_logs'), self._seconds)
        self.machine = MatchMachine(self, spot, self._changed)
        self._auto_start = self._param('auto_start', False)

        self.pose = None                    # x, y, z, heading
        self._work = None                   # called every tick until the state changes
        self._began = 0.0
        self._navigation = self._gripper = None     # goals that are running
        self._seen = []                     # what the camera showed, newest last
        self._block = None                  # pose of the block to pick
        self._place = None                  # x, y where the camera saw the spot
        self._ignored = None

        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._handle = ActionClient(self, HandleBlock, 'handle_block')
        self._velocity = self.create_publisher(Twist, 'cmd_vel', 10)
        self._state = self.create_publisher(String, 'match/state', KEEP_LAST)
        self._zone = self.create_publisher(String, 'match/retry_zone', 10)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self.create_subscription(Odometry, 'odom', self._odometry, LATEST)
        self.create_subscription(Detection3DArray, 'detections', self._detected, 10)
        for name, action in (('start', self._start), ('freeze', self.machine.freeze),
                             ('resume', self.machine.resume)):
            self.create_service(
                Trigger, f'match/{name}',
                lambda _, answer, action=action: self._command(action, answer))
        self.create_service(Retry, 'match/retry', self._retry)
        self.create_timer(0.05, self._tick)
        self._state.publish(String(data=self.machine.state.name))
        self.get_logger().info(f'Tower on {spot}. State log: {self.log.path}')

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- Commands from the team -------------------------------------------------

    def _start(self):
        missing = self._missing()
        if missing:
            self.get_logger().error(f'Cannot start without {missing}')
            return False
        return self.machine.start()

    def _missing(self):
        return ', '.join(name for name, ready in (
            ('odometry', self.pose is not None),
            ('navigation (navigate_to_pose)', self._nav.server_is_ready()),
            ('the gripper (handle_block)', self._handle.server_is_ready()),
            ('the detector (detections)', self.count_publishers('detections') > 0),
        ) if not ready)

    def _command(self, action, answer):
        answer.success = bool(action())
        answer.message = f'State: {self.machine.state.value}'
        return answer

    def _retry(self, request, answer):
        try:
            self.machine.retry(request.zone)
            answer.success = True
            answer.message = f'Bring the BR to its zone: {request.zone}'
        except RuleViolation as error:
            answer.success, answer.message = False, str(error)
        return answer

    def _changed(self, old, event, new, detail):
        self.log.write(old, event, new, detail)
        self._state.publish(String(data=new.name))
        self._work = None
        self.get_logger().info(
            f'{old.value} -> {new.value} ({event.value})' + (f': {detail}' if detail else ''))

    # --- What the state machine asks for --------------------------------------------

    def go_to(self, state):
        """Navigate to the place that belongs to a state."""
        if state is State.GO_TO_TRANSFER:
            place = TRANSFER_VIEW
        else:
            place = self._before_spot(APPROACH if state is State.GO_TO_SPOT else VIEW)
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(*place[:2], 0.0, place[2])
        self._send('_navigation', self._nav, goal, Event.ARRIVED)

    def look_for(self, kind):
        """Wait until the camera shows the right block in the Transfer Area."""
        self._ignored = None

        def work(token):
            x1, x2, y1, y2 = field.TRANSFER
            inside = [[d for d in picture if x1 < d[1] < x2 and y1 < d[2] < y2 and
                       d[0] in field.HEIGHT] for picture in self._recent()]
            right = [[d for d in picture if d[0] == kind] for picture in inside]
            if right and all(right):
                self._block = min(right[-1], key=lambda d: math.dist(
                    d[1:3], self.pose[:2]))
                self.machine.report(Event.SEEN, token, kind)
            elif inside and all(inside) and self._ignored != inside[-1][0][0]:
                self._ignored = inside[-1][0][0]
                self.get_logger().warning(
                    f'Rejected: {self._ignored} in the Transfer Area, {kind} comes next')
        self._begin(work)

    def pick(self, kind):
        """Pick the block that was seen."""
        _, x, y, z, yaw, _ = self._block
        self._use_gripper(HandleBlock.Goal.PICK, kind, (x, y, z, yaw), Event.PICKED)

    def align(self):
        """Use the camera to stand exactly in front of the spot."""
        heading = self.spot.heading
        # An Earth Block that stands there already hides the spot, so aim at it.
        target = EARTH if self.machine.rules.towers[self.spot.name].blocks else 'spot'

        def work(token):
            if self._elapsed() > 15.0:
                self._drive()
                self.machine.report(Event.FAILED, token, 'The camera does not see the spot')
                return
            hits = [hit for hit in (self._nearest(p, target) for p in self._recent())
                    if hit]
            if len(hits) < SEEN_TIMES:
                self._drive()
                return
            x, y = middle([h[1] for h in hits]), middle([h[2] for h in hits])
            px, py, _, yaw = self.pose
            dx = x - STAND * math.cos(heading) - px
            dy = y - STAND * math.sin(heading) - py
            turn = math.remainder(heading - yaw, 2 * math.pi)
            if math.hypot(dx, dy) < ALIGNED[0] and abs(turn) < ALIGNED[1]:
                self._drive()
                self._place = (x, y)
                self.machine.report(Event.ALIGNED, token, f'spot seen at {x:.3f}, {y:.3f}')
                return
            speed = min(0.25, 1.2 * math.hypot(dx, dy)) / max(math.hypot(dx, dy), 1e-6)
            self._drive(speed * (dx * math.cos(yaw) + dy * math.sin(yaw)),
                        speed * (dy * math.cos(yaw) - dx * math.sin(yaw)),
                        max(-0.6, min(0.6, 1.5 * turn)))
        self._begin(work)

    def place(self, kind):
        """Put the block on the spot."""
        self._use_gripper(HandleBlock.Goal.PLACE, kind,
                          (*self._place, self._height(new=True), self.pose[3]), Event.PLACED)

    def verify(self, kind):
        """Check by camera that the block stands on the spot."""
        height = self._height(new=False)

        def work(token):
            def stands(d):
                return (d[0] == kind and abs(d[3] - height) < STANDS and
                        math.dist(d[1:3], (self.spot.x, self.spot.y)) < NEAR and
                        (self._place is None or
                         math.dist(d[1:3], self._place) < STANDS) and d[5] > 0.95)

            pictures = self._recent()
            if pictures and all(any(stands(d) for d in p) for p in pictures):
                self.machine.report(Event.CONFIRMED, token, kind)
            elif self._elapsed() > 6.0:
                self.machine.report(
                    Event.FAILED, token, f'The camera does not see {kind} on the spot')
        self._begin(work)

    def stop(self):
        """Stop everything that moves, now."""
        for goal in (self._navigation, self._gripper):
            if goal:
                goal['cancelled'] = True
                if goal['handle']:
                    goal['handle'].cancel_goal_async()
        self._drive()

    def send_to(self, zone):
        """Wait until people have brought the robot to its Retry Zone."""
        place = L1_RETRY if zone == L1_ZONE else self.start_zone
        self._zone.publish(String(data=zone))

        def work(token):
            # A block that is just being put down still has to be counted.
            if self._gripper is None and math.dist(self.pose[:2], place) < 0.15:
                self.machine.report(Event.RELOCATED, token, zone)
        self._begin(work)

    # --- Tools ----------------------------------------------------------------------

    def _before_spot(self, distance):
        heading = self.spot.heading
        return (self.spot.x - distance * math.cos(heading),
                self.spot.y - distance * math.sin(heading), heading)

    def _height(self, new):
        """Height of the centre of the next, or the last, block of the tower."""
        blocks = list(self.machine.rules.towers[self.spot.name].blocks)
        if new:
            blocks.append(self.machine.rules.held[0])
        return self.spot.floor + sum(field.HEIGHT[b] for b in blocks[:-1]) + (
            field.HEIGHT[blocks[-1]] / 2)

    def _pose(self, x, y, z, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.position.z = float(z)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        return pose

    def _drive(self, forward=0.0, left=0.0, turn=0.0):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = forward, left, turn
        self._velocity.publish(msg)

    def _begin(self, work):
        """Call work(token) every tick, with only pictures from now on."""
        token = self.machine.token
        self._seen, self._began = [], self._seconds()
        self._work = lambda: work(token)

    def _elapsed(self):
        return self._seconds() - self._began

    def _recent(self):
        """Return the last few pictures, or nothing until there are enough."""
        return self._seen[-SEEN_TIMES:] if len(self._seen) >= SEEN_TIMES else []

    def _nearest(self, picture, kind):
        """Return the lowest detection of a kind on the spot."""
        here = [d for d in picture if d[0] == kind and
                math.dist(d[1:3], (self.spot.x, self.spot.y)) < NEAR]
        return min(here, key=lambda d: d[3], default=None)

    def _use_gripper(self, operation, kind, place, event):
        goal = HandleBlock.Goal()
        goal.operation, goal.kind = operation, kind
        goal.target = self._pose(*place)
        self._send('_gripper', self._handle, goal, event, kind)

    def _send(self, slot, client, message, event, detail=''):
        """Send an action goal, and report its result to the machine."""
        token = self.machine.token
        goal = {'handle': None, 'cancelled': False}
        setattr(self, slot, goal)

        def done():
            if getattr(self, slot) is goal:
                setattr(self, slot, None)

        def accepted(future):
            handle = future.result()
            if not handle.accepted:
                done()
                self.machine.report(Event.FAILED, token, 'The goal was rejected')
                return
            goal['handle'] = handle
            if goal['cancelled']:           # stopped before it was accepted
                handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(finished)

        def finished(future):
            done()
            status, result = future.result().status, future.result().result
            if status == GoalStatus.STATUS_SUCCEEDED and getattr(result, 'success', True):
                self.machine.report(event, token, detail)
            elif not goal['cancelled']:
                reason = (getattr(result, 'message', '') or
                          getattr(result, 'error_msg', '') or 'no reason given')
                self.machine.report(Event.FAILED, token, reason)

        client.send_goal_async(message).add_done_callback(accepted)

    # --- Input ------------------------------------------------------------------------

    def _tick(self):
        if self._auto_start and not self._missing():
            self._auto_start = False
            self.machine.start()
        if self._work and self.pose:
            self._work()

    def _odometry(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation))
        if not self.machine.rules.entered_l1 and abs(p.z - field.L1_Z) < 0.05:
            # Completely: no part of it on the ramp or the Transfer Area any more.
            self.machine.rules.entered_l1 = all(
                max(abs(x), abs(y)) < 3.0
                for x, y in field.footprint(p.x, p.y, self.pose[3]))

    def _detected(self, msg):
        """Keep what the camera shows: kind, x, y, z, heading, upright (1 = red up)."""
        try:
            # From where the camera was when it took the picture, not where it is now:
            # at 0.25 m/s, a delay of 0.2 s would already move the spot by 5 cm.
            change = self._tf.lookup_transform(
                self.frame, msg.header.frame_id, rclpy.time.Time.from_msg(msg.header.stamp))
        except TransformException as error:
            self.get_logger().warning(
                f'Picture not used: {error}', throttle_duration_sec=5.0)
            return
        picture = []
        for detection in msg.detections:
            if not detection.results:
                continue
            best = max(detection.results, key=lambda r: r.hypothesis.score)
            pose = tf2_geometry_msgs.do_transform_pose(detection.bbox.center, change)
            p, q = pose.position, pose.orientation
            picture.append((best.hypothesis.class_id, p.x, p.y, p.z, yaw_of(q),
                            1 - 2 * (q.x ** 2 + q.y ** 2)))
        self._seen = [*self._seen[-20:], picture]


def main(args=None):
    """Run until stopped."""
    rclpy.init(args=args)
    node = MatchNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.log.close()
    rclpy.try_shutdown()
