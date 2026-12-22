"""
Random scenes in the arena: where objects go, where the camera looks from, and the light.

World frame of the arena: metres, origin at the field centre on the ground, Red at -x.
A pose is (x, y, z, roll, pitch, yaw); z is the object's centre.
"""

import colorsys
from dataclasses import dataclass, field
import math

# --- Arena (from symbiote_gazebo/scripts/generate_world.py) ---
HALF = 5.5
L1, L1_INNER, L1_Z = 3.0, 2.97, 0.6
L2, L2_Z = 1.5, 0.9
ACCESS_X, ACCESS_Y = (3.0, 4.0), 2.7          # ramp, Transfer Area and stairs of each team
TRANSFER_Y = (-1.8, -0.8)                     # its Transfer Area, at Level 1 height
DIVIDERS = {0.0: ((3.0, 3.75), (4.75, 5.5), (-3.65, -3.0), (-5.5, -4.85)),
            L1_Z: ((1.5, 2.22), (-2.22, -1.5))}
PILLARS = ((0.0, 4.25, 0.135), (0.0, 0.0, 0.135))
SPOTS = ([(x, y, L1_Z) for x in (-2.72, 0.0, 2.72) for y in (-2.72, 2.72)] +
         [(x, y, L2_Z) for x in (-1.25, 1.25) for y in (-1.25, 1.25)])
AREAS = [(-3.5, -1.3, L1_Z), (3.5, -1.3, L1_Z), (-4.5, 5.0, 0.0), (4.5, 5.0, 0.0),
         (0.0, -4.25, 0.0), (0.0, 4.25, 0.0)]  # Transfer, Storage, Sky and Mustika Areas

# --- Objects ---
SIZE = {'earth': 0.35, 'sky': 0.2, 'mustika': 0.21}
# Distractors: box (x, y, z) or cylinder (radius, height).
# None is a cube, so none looks like a block.
DISTRACTORS = {
    'distractor_plate_1': ('box', (0.6, 0.4, 0.08)),
    'distractor_plate_2': ('box', (0.5, 0.5, 0.05)),
    'distractor_post_1': ('box', (0.12, 0.12, 0.7)),
    'distractor_post_2': ('box', (0.2, 0.1, 0.5)),
    'distractor_bag': ('box', (0.45, 0.3, 0.22)),
    'distractor_robot_1': ('box', (0.7, 0.65, 0.45)),
    'distractor_robot_2': ('box', (0.6, 0.55, 0.8)),
    'distractor_bin_1': ('cylinder', (0.15, 0.45)),
    'distractor_bin_2': ('cylinder', (0.12, 0.3)),
    'distractor_drum': ('cylinder', (0.25, 0.6)),
    'distractor_person_1': ('cylinder', (0.22, 1.7)),
    'distractor_person_2': ('cylinder', (0.2, 1.6)),
}
BACKDROPS = tuple(f'backdrop_{n}' for n in range(1, 5))
LAMPS = tuple(f'lamp_{n}' for n in range(1, 5))
PARKED = -20.0          # z of objects that are not used: under the ground

# --- Camera: the robot's D435i ---
CAMERA_AHEAD, CAMERA_UP = 0.35, 0.21
HFOV, WIDTH, HEIGHT = 1.204, 848, 480
VFOV = 2 * math.atan(math.tan(HFOV / 2) * HEIGHT / WIDTH)
ROBOT_HALF = (0.35, 0.325)
VIEWS = 4
ROBOT_SHARE = 0.8


@dataclass(frozen=True)
class Sun:
    """The directional light."""

    direction: tuple
    intensity: float
    colour: tuple


@dataclass(frozen=True)
class Lamp:
    """A point light; intensity 0 is off."""

    name: str
    position: tuple
    intensity: float
    colour: tuple


@dataclass(frozen=True)
class View:
    """One picture: camera pose and light."""

    pose: tuple
    robot: bool
    sun: Sun
    lamps: tuple


@dataclass
class Layout:
    """One scene: every movable object's pose, the views, and colours of distractors."""

    poses: dict
    moved: tuple
    views: tuple
    colours: dict = field(default_factory=dict)
    focus: tuple = ()


def kind(name):
    """Return earth_red, earth_blue, sky, mustika or distractor."""
    for k in ('earth_block_red', 'earth_block_blue'):
        if name.startswith(k):
            return 'earth_' + k.rsplit('_', 1)[1]
    if name == 'mustika':
        return name
    for k in ('sky_block', 'distractor'):
        if name.startswith(k):
            return k.split('_')[0]
    raise ValueError(name)


def height(name):
    """Return an object's height."""
    if name in DISTRACTORS:
        shape, size = DISTRACTORS[name]
        return size[2] if shape == 'box' else size[1]
    return SIZE[kind(name).split('_')[0]]


def radius(name):
    """Return the radius of a circle round an object's footprint."""
    if name in DISTRACTORS:
        shape, size = DISTRACTORS[name]
        return math.hypot(size[0], size[1]) / 2 if shape == 'box' else size[0]
    k = kind(name).split('_')[0]
    return SIZE[k] / 2 if k == 'mustika' else SIZE[k] / math.sqrt(2)


def surface(x, y):
    """Return the height of the floor at a point, or None where nothing can stand."""
    ax, ay = abs(x), abs(y)
    m = max(ax, ay)
    if ax > HALF - 0.05 or ay > HALF - 0.05:
        return None
    if m <= L2 - 0.02:
        return L2_Z
    if L2 + 0.02 <= m <= L1_INNER - 0.02:
        return L1_Z
    if m < L1 + 0.05 or m < L2 + 0.02:
        return None
    if ACCESS_X[0] - 0.05 <= ax <= ACCESS_X[1] + 0.05 and ay <= ACCESS_Y + 0.05:
        inside = (ACCESS_X[0] + 0.02 <= ax <= ACCESS_X[1] - 0.02 and
                  TRANSFER_Y[0] + 0.02 <= y <= TRANSFER_Y[1] - 0.02)
        return L1_Z if inside else None
    return 0.0


def _crosses_divider(x, y, r, floor):
    if abs(x) >= r + 0.03:
        return False
    return any(lo - r <= y <= hi + r for lo, hi in DIVIDERS.get(floor, ()))


def _floor_under(points):
    floors = {surface(px, py) for px, py in points}
    return floors.pop() if len(floors) == 1 else None


def floor_of_circle(x, y, r):
    """Return the floor under a round footprint, or None if it is not one flat floor."""
    points = [(x, y)] + [(x + r * math.cos(a * math.pi / 8), y + r * math.sin(a * math.pi / 8))
                         for a in range(16)]
    floor = _floor_under(points)
    if floor is None or _crosses_divider(x, y, r, floor):
        return None
    if any(math.hypot(x - px, y - py) < r + pr + 0.03 for px, py, pr in PILLARS):
        return None
    return floor


def floor_of_robot(x, y, yaw):
    """Return the floor under the robot's footprint, or None; never the Transfer Area."""
    c, s = math.cos(yaw), math.sin(yaw)
    a, b = ROBOT_HALF
    points = [(x + u * c - v * s, y + u * s + v * c)
              for u in [a * i / 4 for i in range(-4, 5)] for v in (-b, b)]
    points += [(x + u * c - v * s, y + u * s + v * c)
               for v in [b * i / 4 for i in range(-4, 5)] for u in (-a, a)]
    floor = _floor_under(points)
    if floor is None or (abs(x) > L1 and floor == L1_Z):
        return None
    if _crosses_divider(x, y, math.hypot(a, b), floor):
        return None
    if any(math.hypot(x - px, y - py) < math.hypot(a, b) + pr for px, py, pr in PILLARS):
        return None
    return floor


def base_of(camera):
    """Return the robot's (x, y, yaw) under a robot camera pose."""
    x, y, _, _, _, yaw = camera
    return x - CAMERA_AHEAD * math.cos(yaw), y - CAMERA_AHEAD * math.sin(yaw), yaw


def in_view(camera, point, near=0.3, far=8.0):
    """Whether a point is inside the camera's picture (walls not counted)."""
    x, y, z, _, pitch, yaw = camera
    dx, dy, dz = point[0] - x, point[1] - y, point[2] - z
    ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
    left = -dx * math.sin(yaw) + dy * math.cos(yaw)
    forward = ahead * math.cos(pitch) - dz * math.sin(pitch)
    up = ahead * math.sin(pitch) + dz * math.cos(pitch)
    return (near <= forward <= far and abs(math.atan2(left, forward)) <= HFOV / 2 and
            abs(math.atan2(up, forward)) <= VFOV / 2)


def _clip(value, limit):
    return max(-limit, min(limit, value))


class _Scene:
    """Builds one Layout."""

    def __init__(self, rng, objects):
        self.rng = rng
        self.objects = objects
        self.homes = {n: p for group in objects.values() for n, p in group.items()}
        self.poses = dict(self.homes)
        self.moved = []
        self.focus = None
        self.free = {k: [n for n in group if k != 'distractor'] for k, group in objects.items()}
        for names in self.free.values():
            rng.shuffle(names)

    # Where things are -------------------------------------------------------------------

    def _occupied(self, x, y, r, floor, ignore=()):
        for name, p in self.poses.items():
            if name in ignore or p[2] < PARKED / 2:
                continue
            bottom = p[2] - height(name) / 2
            if bottom < floor + 1.0 and p[2] + height(name) / 2 > floor and \
                    math.hypot(x - p[0], y - p[1]) < r + radius(name) + 0.01:
                return True
        return False

    def _stack_tops(self):
        """Blocks that something can be put on: (name, top z, stack height)."""
        tops = []
        for name in self.moved:
            if kind(name) == 'mustika':
                continue
            p = self.poses[name]
            top = p[2] + height(name) / 2
            covered = any(abs(q[2] - height(m) / 2 - top) < 1e-6 and
                          math.hypot(q[0] - p[0], q[1] - p[1]) < 0.2
                          for m, q in self.poses.items() if m != name)
            if not covered:
                layers = round(sum(1 for m in self.moved if abs(self.poses[m][0] - p[0]) < 0.05
                                   and abs(self.poses[m][1] - p[1]) < 0.05
                                   and self.poses[m][2] <= p[2]))
                tops.append((name, top, layers))
        return tops

    def _orientation(self, k):
        yaw = self.rng.uniform(-math.pi, math.pi)
        if k == 'sky':
            roll, pitch = self.rng.choice(((0, 0), (math.pi, 0), (math.pi / 2, 0),
                                           (-math.pi / 2, 0), (0, math.pi / 2),
                                           (0, -math.pi / 2)))
            return roll, pitch, yaw
        return 0.0, 0.0, yaw

    def place_objects(self, focus):
        count = self.rng.randint(1, 7)
        for i in range(count):
            choices = [k for k in ('earth_red', 'earth_blue', 'sky', 'mustika')
                       if self.free.get(k)]
            weights = [{'mustika': 0.6}.get(k, 0.31) for k in choices]
            k = self.rng.choices(choices, weights)[0]
            name = self.free[k][-1]
            if self._put(name, k, focus, first=i == 0):
                self.free[k].pop()
                self.moved.append(name)

    def _put(self, name, k, focus, first):
        size, r = height(name), radius(name)
        # Earth only on earth; a Sky Block on either.
        tops = [t for t in self._stack_tops() if t[2] < 3 and
                (k == 'sky' or kind(t[0]).startswith('earth'))]
        if tops and self.rng.random() < 0.3:
            base, top, _ = self.rng.choice(tops)
            p = self.poses[base]
            x, y = p[0] + self.rng.gauss(0, 0.01), p[1] + self.rng.gauss(0, 0.01)
            if not self._occupied(x, y, min(r, 0.1), top, ignore=(name, base)):
                self.poses[name] = (x, y, top + size / 2, *self._orientation(k))
                return True
        for _ in range(60):
            if first and focus[3] == 'spot' and self.rng.random() < 0.6:
                x, y = focus[0] + self.rng.gauss(0, 0.03), focus[1] + self.rng.gauss(0, 0.03)
            else:
                a, d = self.rng.uniform(0, 2 * math.pi), 1.3 * math.sqrt(self.rng.random())
                x, y = focus[0] + d * math.cos(a), focus[1] + d * math.sin(a)
            floor = floor_of_circle(x, y, r)
            if floor is not None and not self._occupied(x, y, r, floor, ignore=(name,)):
                self.poses[name] = (x, y, floor + size / 2, *self._orientation(k))
                return True
        return False

    def place_distractors(self, views):
        names = list(self.objects.get('distractor', {}))
        self.rng.shuffle(names)
        for name in names[:self.rng.randint(0, 6)]:
            r, h = radius(name), height(name)
            for _ in range(60):
                if self.moved and self.rng.random() < 0.5:
                    camera = views[0].pose
                    target = self.poses[self.rng.choice(self.moved)]
                    t, side = self.rng.uniform(0.35, 0.7), self.rng.gauss(0, 0.15)
                    dx, dy = target[0] - camera[0], target[1] - camera[1]
                    length = math.hypot(dx, dy) or 1.0
                    x = camera[0] + t * dx - side * dy / length
                    y = camera[1] + t * dy + side * dx / length
                else:
                    a, d = self.rng.uniform(0, 2 * math.pi), self.rng.uniform(0.5, 2.5)
                    x, y = self.focus[0] + d * math.cos(a), self.focus[1] + d * math.sin(a)
                floor = floor_of_circle(x, y, r)
                if floor is None or self._occupied(x, y, r, floor, ignore=(name,)) or any(
                        math.hypot(x - v.pose[0], y - v.pose[1]) < r + 0.4 for v in views):
                    continue
                self.poses[name] = (x, y, floor + h / 2, 0.0, 0.0,
                                    self.rng.uniform(-math.pi, math.pi))
                break

    # Camera and light -------------------------------------------------------------------

    def _camera_clear(self, x, y, r):
        return not any(math.hypot(x - p[0], y - p[1]) < r + radius(n)
                       for n, p in self.poses.items() if p[2] > PARKED / 2)

    def view(self):
        fx, fy, fz = self.focus[:3]
        robot = self.rng.random() < ROBOT_SHARE
        for _ in range(300):
            a = self.rng.uniform(0, 2 * math.pi)
            if robot:
                d = 0.6 + 4.4 * self.rng.random() ** 1.6
                cx, cy = fx + d * math.cos(a), fy + d * math.sin(a)
                yaw = math.atan2(fy - cy, fx - cx) + _clip(self.rng.gauss(0, 0.2), 0.45)
                bx, by = cx - CAMERA_AHEAD * math.cos(yaw), cy - CAMERA_AHEAD * math.sin(yaw)
                floor = floor_of_robot(bx, by, yaw)
                # From 0.21 m up, the robot sees only its own floor, and Level 2 from Level 1.
                sees = floor == fz or (fz == L2_Z and floor == L1_Z and d >= 1.0)
                if floor is None or not sees or not self._camera_clear(bx, by, 0.5):
                    continue
                pose = (cx, cy, floor + CAMERA_UP, _clip(self.rng.gauss(0, 0.02), 0.05),
                        _clip(self.rng.gauss(0, 0.04), 0.1), yaw)
            else:
                d = self.rng.uniform(1.0, 5.0)
                cx, cy = fx + d * math.cos(a), fy + d * math.sin(a)
                floor = surface(cx, cy)
                if floor is None or not self._camera_clear(cx, cy, 0.3):
                    continue
                cz = max(floor, fz) + self.rng.uniform(0.3, 1.5)
                yaw = math.atan2(fy - cy, fx - cx) + self.rng.gauss(0, 0.15)
                pitch = math.atan2(cz - fz, d) + self.rng.gauss(0, 0.08)
                pose = (cx, cy, cz, self.rng.gauss(0, 0.02), pitch, yaw)
            return View(pose, robot, self.sun(), self.lamps())
        return None

    def sun(self):
        up, around = self.rng.uniform(0.35, 1.48), self.rng.uniform(-math.pi, math.pi)
        warm = self.rng.uniform(-1, 1)
        colour = (1.0, 1.0 - 0.1 * abs(warm), 1.0 - 0.25 * max(warm, 0)) if warm > 0 else \
            (1.0 - 0.2 * -warm, 1.0 - 0.08 * -warm, 1.0)
        return Sun((math.cos(up) * math.cos(around), math.cos(up) * math.sin(around),
                    -math.sin(up)), self.rng.uniform(0.5, 1.6), colour)

    def lamps(self):
        out = []
        for name in LAMPS:
            if self.rng.random() < 0.35:
                out.append(Lamp(name, (self.rng.uniform(-5, 5), self.rng.uniform(-5, 5),
                                       self.rng.uniform(2.5, 4.5)),
                                self.rng.uniform(0.5, 2.5),
                                (1.0, self.rng.uniform(0.9, 1.0), self.rng.uniform(0.8, 1.0))))
            else:
                out.append(Lamp(name, (0.0, 0.0, 3.0), 0.0, (1.0, 1.0, 1.0)))
        return tuple(out)

    def choose_focus(self):
        draw = self.rng.random()
        if draw < 0.5:
            return (*self.rng.choice(SPOTS), 'spot')
        if draw < 0.7:
            return (*self.rng.choice(AREAS), 'area')
        while True:
            x, y = self.rng.uniform(-HALF, HALF), self.rng.uniform(-HALF, HALF)
            floor = surface(x, y)
            if floor is not None:
                return (x, y, floor, 'floor')

    def colours(self):
        out = {}
        for name in list(self.objects.get('distractor', {})) + list(BACKDROPS):
            rgb = colorsys.hsv_to_rgb(self.rng.random(), self.rng.uniform(0.1, 0.9),
                                      self.rng.uniform(0.15, 0.9))
            out[name] = tuple(round(c, 4) for c in rgb)
        return out


def sample(rng, objects):
    """
    Return a random Layout.

    objects maps a group (earth_red, earth_blue, sky, mustika, distractor) to {name: home pose}.
    Objects that are not moved stay at home; unused distractors are parked under the ground.
    """
    s = _Scene(rng, objects)
    s.focus = s.choose_focus()
    s.place_objects(s.focus)
    views = [v for v in (s.view() for _ in range(VIEWS)) if v is not None]
    s.place_distractors(views)
    return Layout(s.poses, tuple(s.moved), tuple(views), s.colours(), s.focus[:3])


def example_objects():
    """Return the movable objects at their home poses, as in the arena."""
    objects = {'earth_red': {}, 'earth_blue': {}, 'sky': {}, 'mustika': {}, 'distractor': {}}
    gap_x, gap_y = (2.0 - 5 * 0.35) / 6, (1.0 - 2 * 0.35) / 3
    for team, s in (('red', -1), ('blue', 1)):
        n = 0
        for layer in range(2):
            for row in range(2):
                for col in range(5):
                    n += 1
                    x = HALF - gap_x - 0.175 - col * (0.35 + gap_x)
                    y = HALF - gap_y - 0.175 - row * (0.35 + gap_y)
                    objects[f'earth_{team}'][f'earth_block_{team}_{n:02d}'] = (
                        s * x, y, 0.35 * (layer + 0.5), 0.0, 0.0, 0.0)
    for n in range(12):
        objects['sky'][f'sky_block_{n + 1:02d}'] = (
            -0.4 + 0.4 * (n % 3), -4.85 + 0.4 * (n // 3), 0.1, 0.0, 0.0, 0.0)
    objects['mustika']['mustika'] = (0.0, 4.25, 0.554, 0.0, 0.0, 0.0)
    for name in DISTRACTORS:
        objects['distractor'][name] = (0.0, 0.0, PARKED, 0.0, 0.0, 0.0)
    return objects
