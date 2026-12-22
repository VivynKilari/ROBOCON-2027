"""Stands in for the Transfer Robot, and for the people who carry the BR at a Retry."""

import math

from std_msgs.msg import String
from symbiote_behavior import field
from symbiote_behavior.match.rules import L1_ZONE
from symbiote_behavior.stand_ins.base import run, StandIn

PREFIX = {'earth': 'earth_block_red', 'sky': 'sky_block'}


class SimCrew(StandIn):
    """Puts the next block into the Transfer Area whenever it is empty."""

    def __init__(self):
        """Watch the Transfer Area."""
        super().__init__('sim_crew')
        order = self.declare_parameter('order', 'earth,earth,sky').value
        self.start = [self.declare_parameter(name, value).value for name, value in
                      (('start_x', -4.35), ('start_y', -5.15), ('start_yaw', math.pi / 2))]
        self._order = [kind.strip() for kind in order.split(',') if kind.strip()]
        self._steps = []            # what is left to do of a Retry
        self._empty_since = None
        self.create_subscription(String, 'match/retry_zone', self._retry, 10)
        self.create_timer(0.25, self._tick)

    def _tick(self):
        if self._steps:
            self._steps.pop(0)()
            return
        x1, x2, y1, y2 = field.TRANSFER
        things = list(self.body.things.values())
        # Wait until the BR is on Level 1 and out of the way.
        away = self.body.pose[2] > field.L1_Z - 0.05 and self.body.pose[0] > -2.6
        full = any(x1 < t.x < x2 and y1 < t.y < y2 and t.z > field.L1_Z for t in things)
        if not self._order or not things or full or not away:
            self._empty_since = None
            return
        self._empty_since = self._empty_since or self.body.now
        if self.body.now - self._empty_since < 1.0:
            return
        kind = self._order[0]
        unused = sorted((t for t in things if t.z < 0.58 and
                         t.name.startswith(PREFIX[kind])), key=lambda t: (-round(t.z, 1), t.name))
        if unused:
            self._order.pop(0)
            self._empty_since = None
            self.body.put(unused[0].name, *field.DELIVERY,
                          field.L1_Z + 0.002 + field.HEIGHT[kind] / 2, 0.0)
            self.get_logger().info(f'The TR delivers: {kind}')

    def _retry(self, msg):
        x, y, z, yaw = self.body.pose
        carried = [t for t in self.body.things.values() if
                   math.dist((t.x, t.y), (x, y)) < 0.2 and 0.2 < t.z - z < 0.8]
        x, y, yaw = (-1.85, 2.62, -math.pi / 2) if msg.data == L1_ZONE else self.start
        z = field.L1_Z if msg.data == L1_ZONE else 0.0

        def bring():
            self.body.put('br', x, y, z + 0.005, 0.0, yaw)
            for thing in carried:
                self.body.put(thing.name, x, y, z + thing.z - self.body.pose[2] + 0.01,
                              0.0, yaw)
        # The clamp must let go, or robot and block would be torn apart.
        self._steps = [lambda: None, lambda: self.body.grip([]), bring, lambda: None,
                       lambda: self.body.grip([t.name for t in carried])]


def main():
    """Run."""
    run(SimCrew)
