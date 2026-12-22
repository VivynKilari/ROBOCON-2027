"""
The Builder Robot's skills: grab, place, flip, climb.

No ROS here. A skill is a generator that does a little work each time it is
stepped, and raises SkillError when it cannot go on. The robot is reached through
a Body, which the ROS node and the tests each provide.
"""

from dataclasses import dataclass, field as data_field
import math

from symbiote_behavior import field

# The robot, from symbiote_description/config/br_params.yaml.
ARM_START, ARM_UP, DROP = 0.55, 0.09, 0.20
OPEN, CLOSED = 0.39, 0.17
REACH = 0.64            # pads in front of the robot's centre when working
CLEAR = 0.41            # pads just in front of the nose, free to go down
LIFT = 0.06             # first lift, to see whether the grip holds
OVER_DECK = 0.36        # lowest pad height at which the arms can slide in
CARRY = {'earth': 0.49, 'sky': 0.42, 'mustika': 0.42}
UP, DOWN, RETRACTED, STAND = 0.32, 0.285, -0.045, 0.0   # leg positions
JOINTS = [f'leg_{pair}_{side}' for pair in ('front', 'rear')
          for side in ('left', 'right')] + [
    'mast', 'lift', 'reach_1', 'reach_2', 'finger_left', 'finger_right',
    'pad_left', 'pad_right']
NOSE_STOP, TAIL_STOP = 0.262, -0.222     # from Level 2's edge, for climbing


class SkillError(Exception):
    """The skill cannot be done; the message is shown to the driver."""


@dataclass
class Thing:
    """A game object: its centre, and its turn as a rotation matrix."""

    name: str
    x: float
    y: float
    z: float
    turn: tuple

    @property
    def kind(self):
        """Return earth, sky or mustika."""
        return field.kind(self.name)

    @property
    def bottom(self):
        """Height of the underside."""
        return self.z - field.HEIGHT[self.kind] / 2

    def axis(self, i):
        """Return the object's own axis i in field directions."""
        return tuple(row[i] for row in self.turn)


@dataclass
class Body:
    """What the skills need from the robot. All in field coordinates."""

    pose: tuple = (0.0, 0.0, 0.0, 0.0)      # x, y, z, yaw
    joints: dict = data_field(default_factory=dict)
    things: dict = data_field(default_factory=dict)
    now: float = 0.0

    def joint(self, name, position):
        """Move a joint to a position."""
        raise NotImplementedError

    def velocity(self, forward, left, turn):
        """Drive."""
        raise NotImplementedError

    def grip(self, names):
        """Hold objects to the closed clamp in the simulator; empty = let go."""
        raise NotImplementedError

    def put(self, name, x, y, z, pitch, yaw=0.0):
        """Move an object in the simulator (stand-in for the TR)."""
        raise NotImplementedError


def wrap(angle):
    """Bring an angle between -pi and pi."""
    return math.remainder(angle, 2 * math.pi)


class Skills:
    """Runs one skill at a time."""

    def __init__(self, body):
        """Use a Body."""
        self.body = body
        self.held = []          # names, the gripped one first
        self._targets = {}
        self._pitch = 0.0
        self._arm = ARM_START - DROP
        self._reach = 0.0

    def reset(self):
        """Let go of everything and fold up, without waiting for it."""
        self.held = []
        self.body.grip([])
        self._pitch, self._arm, self._reach = 0.0, ARM_START - DROP, 0.0
        for name in JOINTS:
            self._set(name, OPEN / 2 if name.startswith('finger') else 0.0)

    # --- Moving the mechanism -------------------------------------------------

    def _set(self, name, value):
        self._targets[name] = value
        self.body.joint(name, value)

    def _wait(self, *names, tolerance=0.006, timeout=6.0):
        end = self.body.now + timeout
        while any(abs(self.body.joints.get(n, 1e9) - self._targets[n]) > tolerance
                  for n in names):
            if self.body.now > end:
                raise SkillError('The mechanism is blocked')
            yield

    def _pause(self, seconds):
        end = self.body.now + seconds
        while self.body.now < end:
            yield

    def arm(self, height):
        """Move the pads to a height above the robot's base."""
        self._arm = height
        lift = height + DROP - ARM_START
        self._set('lift', min(lift, ARM_UP))
        self._set('mast', max(0.0, lift - ARM_UP))
        yield from self._wait('lift', 'mast')

    def reach(self, distance):
        """Slide the pads out to a distance in front of the robot's centre."""
        self._reach = distance
        self._set('reach_1', distance / 2)
        self._set('reach_2', distance / 2)
        yield from self._wait('reach_1', 'reach_2')

    def pads(self, pitch):
        """Turn the pads."""
        self._pitch = pitch
        self._set('pad_left', pitch)
        self._set('pad_right', pitch)
        yield from self._wait('pad_left', 'pad_right', tolerance=0.02)

    def let_go(self):
        """Let go."""
        for side in ('left', 'right'):
            self._set(f'finger_{side}', OPEN / 2)
        yield from self._wait('finger_left', 'finger_right', tolerance=0.01)

    def squeeze(self):
        """Grip with a limited force, whatever is between the pads."""
        for side in ('left', 'right'):
            self._set(f'finger_{side}', CLOSED / 2)
        yield from self._pause(0.7)

    def _hold(self, names):
        """Make sure that the fingers really closed on the object, then hold it."""
        width = self.body.joints['finger_left'] + self.body.joints['finger_right']
        if abs(width - field.HEIGHT[field.kind(names[0])]) > 0.02:
            yield from self.let_go()
            raise SkillError('The clamp closed on nothing')
        # A held object no longer stops the fingers, so they must stay where they are.
        for side in ('left', 'right'):
            self._set(f'finger_{side}', width / 2)
        yield from self._pause(0.1)
        self.held = list(names)
        self.body.grip(names)
        yield from self._pause(0.1)

    def legs(self, front=None, rear=None):
        """Move the legs; pairs not named stay."""
        names = []
        for pair, value in (('front', front), ('rear', rear)):
            if value is not None:
                for side in ('left', 'right'):
                    self._set(f'leg_{pair}_{side}', value)
                    names.append(f'leg_{pair}_{side}')
        yield from self._wait(*names)

    def stow(self):
        """Pull the empty arms in over the deck."""
        if self._reach > 0.02 and self._arm < OVER_DECK:
            yield from self.reach(max(self._reach, CLEAR))
            yield from self.arm(OVER_DECK)
        yield from self.reach(0.0)
        yield from self.arm(OVER_DECK)
        yield from self.pads(0.0)

    # --- Driving ----------------------------------------------------------------

    def drive(self, x, y, yaw, speed=0.8, tolerance=0.005, timeout=12.0):
        """Drive straight to a place."""
        end = self.body.now + timeout
        while True:
            px, py, _, heading = self.body.pose
            dx, dy, turn = x - px, y - py, wrap(yaw - heading)
            distance = math.hypot(dx, dy)
            if distance < tolerance and abs(turn) < 0.012:
                break
            if self.body.now > end:
                self.body.velocity(0.0, 0.0, 0.0)
                raise SkillError('Something is in the way')
            v = min(speed, 2.5 * distance, 1.5) / max(distance, 1e-6)
            c, s = math.cos(heading), math.sin(heading)
            self.body.velocity(v * (dx * c + dy * s), v * (dy * c - dx * s),
                               max(-1.5, min(1.5, 3.0 * turn)))
            yield
        self.body.velocity(0.0, 0.0, 0.0)
        yield from self._pause(0.15)

    def level(self):
        """Return 1 or 2 when on that level."""
        z = self.body.pose[2]
        if abs(z - field.L2_Z) < 0.06:
            return 2
        if abs(z - field.L1_Z) < 0.06:
            return 1
        raise SkillError('Drive up to Level 1 first')

    def _obstacles(self, *ignore):
        base = self.body.pose[2]
        return [(t.x, t.y, field.HEIGHT[t.kind]) for t in self.body.things.values()
                if t.name not in ignore and t.name not in self.held
                and t.bottom < base + 0.5 and t.z > base]

    def _stand_before(self, x, y, headings, level, ignore=(), farthest=1.8):
        """Find the cost and the way to the best place to reach x, y from."""
        px, py, _, yaw = self.body.pose
        obstacles = self._obstacles(*ignore)
        places = []
        for heading in headings:
            place = (x - REACH * math.cos(heading), y - REACH * math.sin(heading), heading)
            cost = math.dist((px, py), place[:2]) + 0.3 * abs(wrap(heading - yaw))
            if math.dist((px, py), place[:2]) <= farthest:
                places.append((cost, place))
        for cost, place in sorted(places):
            way = field.route((px, py, yaw), place, level, obstacles)
            if way:
                return cost, way
        return None

    def _follow(self, way):
        for place in way[:-1]:
            yield from self.drive(*place, tolerance=0.02)
        yield from self.drive(*way[-1])

    # --- Skills -------------------------------------------------------------------

    def deliver(self, what):
        """Stand in for the TR: put a pair, a Sky Block or the Mustika in place."""
        x, y = field.DELIVERY
        in_area = [t for t in self.body.things.values() if
                   field.TRANSFER[0] < t.x < field.TRANSFER[1] and
                   field.TRANSFER[2] < t.y < field.TRANSFER[3] and t.z > field.L1_Z and
                   t.name not in self.held]
        if in_area and what != 'mustika':
            raise SkillError('The Transfer Area is not empty')
        # Not yet used: still on the ground.
        fresh = sorted((t for t in self.body.things.values() if t.z < 0.58),
                       key=lambda t: (-round(t.z, 1), t.name))
        if what == 'mustika':
            yield from self._receive_mustika()
            return
        names = [t.name for t in fresh if t.name.startswith(
            'earth_block_red' if what == 'pair' else 'sky')][:2 if what == 'pair' else 1]
        if len(names) < (2 if what == 'pair' else 1):
            raise SkillError('No blocks are left')
        if what == 'pair':
            for i, name in enumerate(names):
                self.body.put(name, x, y, field.L1_Z + 0.002 + field.EARTH * (i + 0.5), 0.0)
        else:
            # Colours to the front and back, so that the BR can turn it upright.
            self.body.put(names[0], x, y, field.L1_Z + 0.002 + field.SKY / 2, math.pi / 2)
        yield from self._pause(0.5)

    def _receive_mustika(self):
        if self.held:
            raise SkillError('Place what you carry first')
        if 'mustika' not in self.body.things:
            raise SkillError('There is no Mustika')
        if self.level() != 1:
            raise SkillError('Go down to Level 1 first')
        x, y = field.DELIVERY
        found = self._stand_before(x, y, [math.pi], 1)
        if not found:
            raise SkillError('Drive closer to the Transfer Area')
        yield from self.let_go()
        yield from self.arm(0.45)
        yield from self._follow(found[1])
        yield from self.reach(REACH)
        # The TR holds the ball until the BR has it.
        for step in (self.squeeze(), self._hold(['mustika'])):
            for _ in step:
                if not self.held:
                    self.body.put('mustika', x, y, self.body.pose[2] + 0.45, 0.0)
                yield
        yield from self._check_grip(0.06)     # the TR may hold it a little low
        yield from self.reach(0.0)
        yield from self.arm(CARRY['mustika'])

    def grab(self):
        """Take what lies in the Transfer Area: a stacked pair counts as one."""
        if self.held:
            raise SkillError('The clamp is full')
        if self.level() != 1:
            raise SkillError('Go down to Level 1 first')
        area = [t for t in self.body.things.values() if
                field.TRANSFER[0] < t.x < field.TRANSFER[1] and
                field.TRANSFER[2] < t.y < field.TRANSFER[3] and
                abs(t.bottom - field.L1_Z) < 0.03 and t.kind != 'mustika']
        if not area:
            raise SkillError('Nothing to grab in the Transfer Area')
        px, py = self.body.pose[:2]
        thing = min(area, key=lambda t: math.dist((px, py), (t.x, t.y)))
        above = [t for t in self.body.things.values() if t.name != thing.name and
                 math.dist((t.x, t.y), (thing.x, thing.y)) < 0.12 and t.z > thing.z]
        yield from self._take(thing, above, 1)

    def _take(self, thing, above=(), level=1, carry=True):
        names = [thing.name, *(t.name for t in above)]
        found = self._stand_before(
            thing.x, thing.y, self._grip_headings(thing), level,
            ignore=names + self._column(thing))
        if not found:
            raise SkillError('Drive closer, or come from another side')
        height = thing.z - self.body.pose[2]
        yield from self.let_go()
        yield from self.stow()
        yield from self.arm(max(OVER_DECK, height))
        yield from self._follow(found[1])
        if height < OVER_DECK:
            yield from self.reach(CLEAR)
            yield from self.arm(height)
        yield from self.reach(REACH)
        yield from self.squeeze()
        yield from self._hold(names)
        yield from self.arm(height + LIFT)
        yield from self._check_grip()
        if carry:
            yield from self.arm(max(height + LIFT, CARRY[thing.kind]))
            yield from self.reach(0.0)
            yield from self.arm(CARRY[thing.kind])
            yield from self._check_grip()

    def _column(self, thing):
        return [t.name for t in self.body.things.values()
                if math.dist((t.x, t.y), (thing.x, thing.y)) < 0.15]

    @staticmethod
    def _grip_headings(thing):
        """Headings at which the pads meet two opposite faces squarely."""
        flat = [thing.axis(i) for i in range(3) if abs(thing.axis(i)[2]) < 0.5]
        if thing.kind == 'sky' and abs(thing.axis(2)[2]) < 0.5:
            # Colours at the sides: only these headings let the pads turn one up.
            flat = [thing.axis(2)]
        first = math.atan2(flat[0][1], flat[0][0])
        step = math.pi if len(flat) == 1 else math.pi / 2
        return [first + i * step for i in range(round(2 * math.pi / step))]

    def _check_grip(self, tolerance=0.6 * LIFT):
        yield from self._pause(0.1)
        thing = self.body.things[self.held[0]]
        x, y, z, yaw = self.body.pose
        pads = (x + self._reach * math.cos(yaw), y + self._reach * math.sin(yaw),
                z + self._arm)
        if math.dist(pads, (thing.x, thing.y, thing.z)) > tolerance:
            self.held = []
            self.body.grip([])
            yield from self.let_go()
            raise SkillError('It slipped out of the clamp')
        for name in self.held[1:]:
            other = self.body.things[name]
            if (math.dist((other.x, other.y), (thing.x, thing.y)) > 0.1 or
                    other.z < thing.z):
                self.held = self.held[:1]
                raise SkillError('The upper block fell off')

    def _pitch_for_red_up(self, thing):
        """Return the pad angle that turns red up."""
        yaw = self.body.pose[3]
        nx, ny, nz = thing.axis(2)
        ahead = nx * math.cos(yaw) + ny * math.sin(yaw)
        pitch = self._pitch + wrap(math.atan2(ahead, nz) * -1)
        return wrap(pitch)

    def place(self):
        """Put down what is held, where it belongs: a spot, a tower, the pillar."""
        if not self.held:
            raise SkillError('The clamp is empty')
        level = self.level()
        thing = self.body.things[self.held[0]]
        options = []
        for x, y, target, headings, column in self._destinations(thing, level):
            found = self._stand_before(x, y, headings, level, ignore=column)
            if found:
                options.append((found[0], found[1], target, (x, y)))
        if not options:
            raise SkillError({
                'earth': 'No free Building Spot close by',
                'sky': 'No tower ready for a Sky Block close by on this level',
                'mustika': 'Climb Level 2 and drive closer to the Central Pillar',
            }[thing.kind])
        _, way, target, _ = min(options, key=lambda o: o[0])
        yield from self._follow(way)
        # An object may sit a little low or high between the pads.
        offset = self.body.pose[2] + self._arm - self.body.things[thing.name].z
        height = target - self.body.pose[2] + offset
        yield from self.arm(max(height + 0.05, CARRY[thing.kind]))
        yield from self.reach(REACH)
        if thing.kind == 'sky':
            yield from self.pads(self._pitch_for_red_up(self.body.things[thing.name]))
        yield from self.arm(height + 0.006)
        yield from self._release()

    def _release(self):
        yield from self._pause(0.2)
        self.body.grip([])
        yield from self.let_go()
        self.held = []
        yield from self._pause(0.2)
        yield from self.reach(CLEAR if self._arm < OVER_DECK else 0.0)
        yield from self.stow()

    def _destinations(self, thing, level):
        """Yield x, y, height, headings and the blocks already there."""
        if thing.kind == 'mustika':
            if level == 2:
                yield (0.0, 0.0, field.BALL_ON_PILLAR,
                       [i * math.pi / 8 for i in range(16)], [])
            return
        for x, y, floor in field.SPOTS:
            if thing.kind == 'sky' and floor == field.L2_Z and level != 2:
                continue        # Rulebook 3.5.4
            if level == 2 and floor == field.L1_Z:
                continue
            stack = sorted((t for t in self.body.things.values() if
                            t.name not in self.held and t.z > floor and
                            math.dist((t.x, t.y), (x, y)) < 0.25), key=lambda t: t.z)
            earths = [t for t in stack if t.kind == 'earth']
            names = [t.name for t in stack]
            eighths = [i * math.pi / 4 for i in range(8)]
            if len(earths) != len(stack):
                continue        # complete
            if thing.kind == 'sky':
                if len(earths) == 2:
                    top = earths[1]
                    yield (top.x, top.y, floor + 2 * field.EARTH + field.SKY / 2,
                           eighths, names)
            elif len(earths) + len(self.held) <= 2:
                if earths:
                    below = earths[0]
                    yield (below.x, below.y, floor + 1.5 * field.EARTH,
                           self._grip_headings(below), names)
                else:
                    yield x, y, floor + field.EARTH / 2, eighths, names

    def flip(self):
        """Turn the Sky Block on a tower so that red is on top."""
        if self.held:
            raise SkillError('Place what you carry first')
        level = self.level()
        floor = field.L2_Z if level == 2 else field.L1_Z
        best = None
        for thing in self.body.things.values():
            on_tower = any(
                math.dist((thing.x, thing.y), spot[:2]) < 0.25 and spot[2] == floor
                for spot in field.SPOTS)
            if thing.kind != 'sky' or not on_tower or thing.axis(2)[2] > 0.7:
                continue
            found = self._stand_before(
                thing.x, thing.y, self._grip_headings(thing), level,
                ignore=self._column(thing))
            if found and (best is None or found[0] < best[0]):
                best = (found[0], thing)
        if not best:
            raise SkillError('No Sky Block to flip close by on this level')
        thing = best[1]
        height = thing.z - self.body.pose[2]
        yield from self._take(thing, level=level, carry=False)
        yield from self.arm(height + 0.08)
        yield from self.pads(self._pitch_for_red_up(self.body.things[thing.name]))
        yield from self.arm(height + 0.004)
        yield from self._release()

    def climb(self):
        """Climb onto Level 2, or back down to Level 1."""
        up = self.level() == 1
        x, y, _, _ = self.body.pose
        # The nearest edge the Red team may use: west, south or north.
        edges = []
        for nx, ny in ((1, 0), (0, 1), (0, -1)):       # direction up the edge
            if nx:
                side = max(-0.7, min(0.7, y))
                edge = (-field.L2, side)
            else:
                side = max(-0.7, min(-0.4, x))
                edge = (side, -ny * field.L2)
            place = (edge[0] - (0.55 if up else -0.42) * nx,
                     edge[1] - (0.55 if up else -0.42) * ny, math.atan2(ny, nx))
            obstacles = self._obstacles()
            landing = (edge[0] + (0.42 if up else -0.5) * nx,
                       edge[1] + (0.42 if up else -0.5) * ny, place[2])
            if (math.dist((x, y), place[:2]) < 2.0 and
                    field.free(*landing, 2 if up else 1, obstacles)):
                edges.append((math.dist((x, y), place[:2]) +
                              0.2 * abs(wrap(place[2] - self.body.pose[3])),
                              edge, place, (nx, ny)))
        for _, edge, place, (nx, ny) in sorted(edges):
            way = field.route(self.body.pose[:2] + self.body.pose[3:], place,
                              1 if up else 2, obstacles)
            if way:
                break
        else:
            raise SkillError("Drive closer to a free part of Level 2's edge")

        def to(before_edge, speed=0.25):
            return self.drive(edge[0] - before_edge * nx, edge[1] - before_edge * ny,
                              place[2], speed, tolerance=0.004)

        if self.held:
            yield from self.arm(CARRY[field.kind(self.held[0])])
        else:
            yield from self.stow()
        yield from self._follow(way)
        if up:
            yield from self.legs(UP, UP)
            yield from to(NOSE_STOP)
            yield from self.legs(DOWN, DOWN)
            yield from self.legs(front=RETRACTED)
            yield from to(TAIL_STOP)
            yield from self.legs(rear=RETRACTED)
            yield from to(-0.42)
        else:
            yield from self.legs(RETRACTED, RETRACTED)
            yield from to(TAIL_STOP)
            yield from self.legs(rear=DOWN)
            yield from to(NOSE_STOP)
            yield from self.legs(front=DOWN)
            yield from self.legs(UP, UP)
            yield from to(0.5)
        yield from self.legs(STAND, STAND)
