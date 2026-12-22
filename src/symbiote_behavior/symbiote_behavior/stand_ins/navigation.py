"""Answers Nav2's navigate_to_pose until symbiote_navigation exists."""

import math
import time

from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from symbiote_behavior import field
from symbiote_behavior.skills import SkillError, Skills
from symbiote_behavior.stand_ins.base import run, StandIn

# From the start zones around Level 1, up the ramp and over the Transfer Area.
WAY_UP = ((-4.75, -4.2, math.pi / 2), (-4.75, 3.3, math.pi / 2),
          (-3.5, 3.65, -math.pi / 2), (-3.5, -1.3, -math.pi / 2), (-2.3, -1.3, math.pi))
TOLERANCE = 0.03


def along_the_way_up(x, y):
    """Return the part of WAY_UP that is still ahead."""
    def distance(a, b):
        length = math.dist(a[:2], b[:2])
        t = ((x - a[0]) * (b[0] - a[0]) + (y - a[1]) * (b[1] - a[1])) / length ** 2
        t = max(0.0, min(1.0, t))
        return math.dist((x, y), (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))

    parts = list(zip(WAY_UP, WAY_UP[1:]))
    nearest = min(range(len(parts)), key=lambda i: distance(*parts[i]))
    ahead = WAY_UP[nearest + 1:]
    return ahead if distance(*parts[nearest]) < 0.3 else (WAY_UP[nearest], *ahead)


class SimNavigation(StandIn):
    """Drives with exact knowledge of the robot's and the blocks' positions."""

    def __init__(self):
        """Offer the action."""
        super().__init__('sim_navigation')
        self._server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', self._execute,
            callback_group=ReentrantCallbackGroup(),
            cancel_callback=lambda _: CancelResponse.ACCEPT)

    def _path(self, goal):
        """Yield the places to pass."""
        x, y, z, yaw = self.body.pose
        if z < field.L1_Z - 0.03 or x < -field.L1_FLOOR:
            yield from along_the_way_up(x, y)
            x, y, _, yaw = self.body.pose
        blocks = [(t.x, t.y, field.HEIGHT[t.kind]) for t in self.body.things.values()
                  if t.z > field.L1_Z and math.dist((t.x, t.y), (x, y)) > 0.35]
        way = field.route((x, y, yaw), goal, 1, blocks, longest=9.0)
        if not way:
            raise SkillError('No way to the goal')
        yield from way

    def _execute(self, handle):
        target = handle.request.pose.pose
        goal = (target.position.x, target.position.y,
                math.atan2(target.orientation.z, target.orientation.w) * 2)
        result, skills = NavigateToPose.Result(), Skills(self.body)
        try:
            for place in self._path(goal):
                for _ in skills.drive(*place, tolerance=TOLERANCE, timeout=40.0):
                    if handle.is_cancel_requested:
                        self.body.velocity(0.0, 0.0, 0.0)
                        handle.canceled()
                        return result
                    feedback = NavigateToPose.Feedback()
                    feedback.distance_remaining = math.dist(self.body.pose[:2], goal[:2])
                    handle.publish_feedback(feedback)
                    time.sleep(0.02)
        except SkillError as error:
            result.error_msg = str(error)
            handle.abort()
            return result
        handle.succeed()
        return result


def main():
    """Run."""
    run(SimNavigation)
