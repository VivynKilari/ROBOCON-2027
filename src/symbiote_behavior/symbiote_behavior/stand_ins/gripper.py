"""
A fake gripper: it waits, says that it has succeeded, and moves the block by magic.

Make it fail on purpose: ros2 param set /fake_gripper fail 1 (the next 1 goals),
or -1 for all goals until it is set back to 0.
"""

import math
import time

from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.parameter import Parameter
from symbiote_behavior import field
from symbiote_behavior.stand_ins.base import run, StandIn
from symbiote_interfaces.action import HandleBlock

DECK = 0.27                 # carried blocks stand on the deck, between the pads
REACH = 1.2                 # no real arm reaches this far; the fake one does not move


class FakeGripper(StandIn):
    """Serves handle_block."""

    def __init__(self):
        """Offer the action."""
        super().__init__('fake_gripper')
        self.declare_parameter('delay', 2.0)        # seconds of simulated time
        self.declare_parameter('fail', 0)
        self._server = ActionServer(
            self, HandleBlock, 'handle_block', self._execute,
            callback_group=ReentrantCallbackGroup(),
            cancel_callback=lambda _: CancelResponse.ACCEPT)

    def _must_fail(self):
        fail = self.get_parameter('fail').value
        if fail > 0:
            self.set_parameters([Parameter('fail', value=fail - 1)])
        return fail != 0

    def _execute(self, handle):
        goal, result = handle.request, HandleBlock.Result()
        delay, begin = self.get_parameter('delay').value, self.body.now
        while self.body.now - begin < delay:
            if handle.is_cancel_requested:
                handle.canceled()
                result.message = 'Cancelled'
                return result
            handle.publish_feedback(HandleBlock.Feedback(
                progress=float((self.body.now - begin) / delay)))
            time.sleep(0.02)
        if self._must_fail():
            result.message = 'Failed on purpose'
        else:
            result.message = self._move(goal) or ''
        result.success = not result.message
        if result.success:
            handle.succeed()
        else:
            handle.abort()
        return result

    def _move(self, goal):
        """Move the block; return the reason if that is not possible."""
        x, y, z, yaw = self.body.pose
        p, q = goal.target.pose.position, goal.target.pose.orientation
        if math.dist((x, y), (p.x, p.y)) > REACH:
            return 'The target is out of reach'
        picking = goal.operation == HandleBlock.Goal.PICK
        near = (p.x, p.y, p.z) if picking else (
            x, y, z + DECK + field.HEIGHT[goal.kind] / 2)
        name, distance = min(
            ((t.name, math.dist((t.x, t.y, t.z), near))
             for t in self.body.things.values() if t.kind == goal.kind),
            key=lambda item: item[1], default=(None, math.inf))
        if distance > 0.15:
            return f'There is no {goal.kind} block here'
        if picking:
            self.body.put(name, x, y, z + DECK + field.HEIGHT[goal.kind] / 2, 0.0, yaw)
            time.sleep(0.3)
            self.body.grip([name])
        else:
            self.body.grip([])
            time.sleep(0.2)
            self.body.put(name, p.x, p.y, p.z + 0.003, 0.0, 2 * math.atan2(q.z, q.w))
        time.sleep(0.3)
        return None


def main():
    """Run."""
    run(FakeGripper)
