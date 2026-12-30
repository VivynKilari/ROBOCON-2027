"""What the skills know about the field, seen from the Red team. Metres."""

import math

L1, L1_FLOOR, L1_Z = 3.0, 2.97, 0.6
L2, L2_Z = 1.5, 0.9
TRANSFER = (-4.0, -3.0, -1.8, -0.8)     # x from, x to, y from, y to
DELIVERY = (-3.3, -1.3)                 # where the TR puts things
PILLAR_R, PILLAR_TOP = 0.135, 1.7
BALL_ON_PILLAR = PILLAR_TOP + math.sqrt(0.105 ** 2 - 0.09 ** 2)
EARTH, SKY, BALL = 0.35, 0.2, 0.21
HEIGHT = {'earth': EARTH, 'sky': SKY, 'mustika': BALL}

# Building Spots the Red team may use: x, y, floor height. The spots along Level 1's
# barrier have their centres at 2.72. A block that stands there at 45 degrees has only
# 2.5 mm to the barrier, so it is put 15 mm further in, one corner 12 mm over the line.
BY_BARRIER = 2.705
SPOTS = (
    [(-BY_BARRIER, s * BY_BARRIER, L1_Z) for s in (-1, 1)] +
    [(0.0, s * BY_BARRIER, L1_Z) for s in (-1, 1)] +
    [(a * 1.25, b * 1.25, L2_Z) for a in (-1, 1) for b in (-1, 1)])

# Half the robot's footprint, with its wheels.
HALF_L, HALF_W = 0.35, 0.325


def kind(name):
    """Return earth, sky or mustika for a simulator object, else None."""
    return next((k for k in HEIGHT if name.startswith(k)), None)


# Points around the edge of the footprint, close enough to find every block.
EDGE = [(i / 4 * HALF_L, s * HALF_W) for i in range(-4, 5) for s in (-1, 1)] + [
    (s * HALF_L, i / 4 * HALF_W) for i in range(-3, 4) for s in (-1, 1)] + [(0.0, 0.0)]


def footprint(x, y, yaw):
    """Yield points around the robot's footprint."""
    c, s = math.cos(yaw), math.sin(yaw)
    for a, b in EDGE:
        yield x + a * c - b * s, y + a * s + b * c


def on_level_1(x, y):
    """Whether the Red robot may be above this point of Level 1."""
    if TRANSFER[0] <= x <= -L1_FLOOR and TRANSFER[2] + 0.02 <= y <= TRANSFER[3] - 0.02:
        return True
    if max(abs(x), abs(y)) > L1_FLOOR or max(abs(x), abs(y)) < L2 + 0.005:
        return False
    shared = abs(x) <= 0.5 and abs(y) >= 2.22
    return x < -0.02 or shared


def on_level_2(x, y):
    """Whether the robot may be above this point of Level 2."""
    return max(abs(x), abs(y)) <= L2 and math.hypot(x, y) > PILLAR_R + 0.02


def free(x, y, yaw, level, obstacles=()):
    """Whether the robot can stand here without touching obstacles (x, y, size)."""
    allowed = on_level_2 if level == 2 else on_level_1
    return all(
        allowed(px, py) and not any(
            max(abs(px - ox), abs(py - oy)) < size / 2 + 0.01
            for ox, oy, size in obstacles)
        for px, py in footprint(x, y, yaw))


def way_is_free(start, goal, level, obstacles=()):
    """Check the straight way, turning evenly."""
    turn = math.remainder(goal[2] - start[2], 2 * math.pi)
    steps = max(2, round(max(math.dist(start[:2], goal[:2]) / 0.06, abs(turn) / 0.15)))
    # The start itself may be slightly outside, for example touching a wall.
    return all(
        free(start[0] + (goal[0] - start[0]) * i / steps,
             start[1] + (goal[1] - start[1]) * i / steps,
             start[2] + turn * i / steps, level, obstacles)
        for i in range(1, steps + 1))


def route(start, goal, level, obstacles=(), longest=3.5):
    """Return the places to pass, ending at the goal; None if there is no way."""
    if way_is_free(start, goal, level, obstacles):
        return [goal]
    if not free(*goal, level, obstacles):
        return None
    # Otherwise go somewhere with room, turn there, and go on.
    points = [(i * 0.15, j * 0.15) for i in range(-27, 4) for j in range(-20, 21)]
    points.append(start[:2])
    points.sort(key=lambda p: math.dist(p, start[:2]) + math.dist(p, goal[:2]))
    for x, y in points:
        if math.dist((x, y), start[:2]) + math.dist((x, y), goal[:2]) > longest:
            break
        arrive, leave = (x, y, start[2]), (x, y, goal[2])
        if (free(*leave, level, obstacles) and free(*arrive, level, obstacles) and
                way_is_free(arrive, leave, level, obstacles) and
                way_is_free(leave, goal, level, obstacles) and
                way_is_free(start, arrive, level, obstacles)):
            return [arrive, leave, goal]
    return None
