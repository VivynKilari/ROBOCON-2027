#!/usr/bin/env python3
"""
Measure how long the Builder Robot's actions take in the simulator.

The times are seconds of simulated time, so a slow computer does not change them. They are
the source of symbiote_behavior/config/match_planner.yaml. After a change to the robot, build
and source the workspace and run:  python3 src/symbiote_gazebo/scripts/measure_times.py
"""

from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
import math
from multiprocessing import get_context
from statistics import mean

NORTH, SOUTH, WEST = math.pi / 2, -math.pi / 2, math.pi
# Where the robot stands before it starts a skill. All on Level 1.
STATIONS = {
    'transfer': (-2.3, -1.3, WEST),
    'l1_corner_south': (-2.15, -2.0, SOUTH),
    'l1_corner_north': (-2.15, 2.0, NORTH),
    'l1_shared_south': (-0.8, -2.3, 0.0),
    'l1_shared_north': (-0.8, 2.3, 0.0),
    'l2_south_west': (-2.15, -1.25, 0.0),       # Earth Blocks are placed from Level 1
    'l2_foot': (-2.2, 0.0, 0.0),                # where it climbs to Level 2
    'l1_retry_zone': (-1.85, 2.62, SOUTH)}
START = (-4.35, -5.15, NORTH)
TO_RAMP = ((-4.75, -4.2, NORTH), (-4.75, 3.3, NORTH), (-3.5, 3.65, SOUTH))
UP_RAMP = ((-3.5, -1.3, SOUTH), STATIONS['transfer'])


class Clock:
    """A robot, its skills, and a list of what took how long."""

    def __init__(self, pose, level=1):
        """Put the robot somewhere."""
        from symbiote_behavior import field
        from symbiote_behavior.skills import Skills
        from symbiote_gazebo.headless import HeadlessRobot, isolate
        isolate()
        self.field = field
        x, y, yaw = pose
        self.robot = HeadlessRobot(x, y, field.L1_Z if level else 0.0, yaw)
        self.skills = Skills(self.robot)
        self.times = []

    def time(self, name, skill):
        """Run a skill and note its time."""
        begin = self.robot.now
        for _ in skill:
            self.robot.run(0.04)
        self.times.append((name, self.robot.now - begin))

    def path(self, places):
        """Drive along places; only the last one has to be exact."""
        for i, place in enumerate(places):
            last = i == len(places) - 1
            yield from self.skills.drive(
                *place, tolerance=0.02 if last else 0.05, timeout=40.0)

    def way(self, start, goal):
        """Find a way around whatever stands there, if need be past another station."""
        blocks = self.skills._obstacles()
        direct = self.field.route(start, goal, 1, blocks, longest=9.0)
        if direct:
            return direct
        ways = []
        for via in STATIONS.values():
            first = self.field.route(start, via, 1, blocks, longest=9.0)
            second = first and self.field.route(via, goal, 1, blocks, longest=9.0)
            if second:
                ways.append(first + second)
        assert ways, f'No way to {goal}'
        return min(ways, key=lambda way: sum(
            math.dist(a[:2], b[:2]) for a, b in zip([start, *way], way)))

    def go(self, name, goal):
        """Drive to a station."""
        x, y, _, yaw = self.robot.pose
        self.time(name, self.path(self.way((x, y, yaw), STATIONS[goal])))

    def fetch(self, what, name):
        """Let the TR stand-in deliver something, and take it."""
        for _ in self.skills.deliver(what):
            self.robot.run(0.04)
        self.time(name, self.skills.grab())


def ramp():
    """From the start zone to the Transfer Area."""
    c = Clock(START, level=0)
    c.time('drive start ramp_foot', c.path(TO_RAMP))
    c.time('climb_ramp', c.path(UP_RAMP))
    return c.times


def drives(part):
    """Between the stations, without a load and without towers in the way."""
    c = Clock(STATIONS['transfer'])
    for a, b in part:
        c.go('-', a)
        c.go(f'drive {a} {b}', b)
        c.go(f'drive {a} {b}', a)
    return c.times


def tower(spot):
    """Build a tower on Level 1: a stacked pair of Earth Blocks, then a Sky Block."""
    c = Clock(STATIONS['transfer'])
    for what in ('pair', 'sky'):
        c.fetch(what, f'pick_{what}')
        c.go(f'loaded transfer {spot}', spot)
        c.time(f'place_{what}', c.skills.place())
        c.go(f'loaded transfer {spot}', 'transfer')
    return c.times


def single_blocks():
    """Build the lower part of a tower with one Earth Block at a time."""
    c = Clock(STATIONS['transfer'])
    x, y = c.field.DELIVERY
    for i in (1, 2):
        c.robot.put(f'earth_block_red_{i:02}', x, y, c.field.L1_Z + 0.177, 0.0)
        c.robot.run(0.5)
        c.time('pick_earth', c.skills.grab())
        c.go('-', 'l1_corner_south')
        c.time('place_earth', c.skills.place())
        c.go('-', 'transfer')
    return c.times


def level_2():
    """Build a tower on Level 2, then flip its Sky Block."""
    c = Clock(STATIONS['transfer'])
    c.fetch('pair', 'pick_pair')
    c.go('loaded transfer l2_south_west', 'l2_south_west')
    c.time('place_pair', c.skills.place())
    c.go('loaded transfer l2_south_west', 'transfer')
    c.fetch('sky', 'pick_sky')
    c.go('loaded transfer l2_foot', 'l2_foot')
    c.time('climb_up', c.skills.climb())
    c.time('place_sky_l2', c.skills.place())
    c.time('climb_down', c.skills.climb())
    c.go('after climb_down to transfer', 'transfer')
    return c.times


def mustika():
    """Receive the Mustika, enshrine it and come back."""
    c = Clock(STATIONS['transfer'])
    c.time('receive_mustika', c.skills.deliver('mustika'))
    c.go('loaded transfer l2_foot', 'l2_foot')
    c.time('climb_up', c.skills.climb())
    c.time('enshrine_mustika', c.skills.place())
    c.time('climb_down', c.skills.climb())
    c.go('after climb_down to transfer', 'transfer')
    return c.times


def flip(spot):
    """
    Turn a Sky Block that shows blue, on a tower on Level 1.

    The tower stands diagonally, as ours do: beside a square one there is no room to stand.
    """
    c = Clock(STATIONS[spot])
    x, y = 0.0, math.copysign(c.field.BY_BARRIER, STATIONS[spot][1])
    base = c.field.L1_Z
    c.robot.put('earth_block_red_01', x, y, base + 0.176, 0.0, math.pi / 4)
    c.robot.put('earth_block_red_02', x, y, base + 0.527, 0.0, math.pi / 4)
    c.robot.put('sky_block_01', x, y, base + 0.803, math.pi, math.pi / 4)
    c.robot.run(0.5)
    c.time('flip', c.skills.flip())
    return c.times


def attempt(job):
    """Run one job in a process of its own."""
    function, *arguments = job
    try:
        return job, globals()[function](*arguments), None
    except Exception as error:                  # one job must not stop the others
        return job, [], f'{type(error).__name__}: {error}'


def main():
    """Measure everything and print it."""
    pairs = list(combinations(STATIONS, 2))
    spots = [name for name in STATIONS if name.startswith('l1_') and 'retry' not in name]
    jobs = [('ramp',), ('mustika',), ('level_2',), ('single_blocks',),
            *(('tower', spot) for spot in spots),
            *(('flip', spot) for spot in spots if 'shared' in spot),
            *(('drives', pairs[i::4]) for i in range(4))]
    found = {}
    with ProcessPoolExecutor(7, get_context('spawn'), max_tasks_per_child=1) as pool:
        for job, times, error in pool.map(attempt, jobs):
            if error:
                print(f'FAILED {job}: {error}')
            for name, seconds in times:
                found.setdefault(name, []).append(seconds)
    for name, values in sorted(found.items()):
        if name != '-':
            print(f'{name:40} mean {mean(values):6.2f}  from {min(values):6.2f} '
                  f'to {max(values):6.2f}  n={len(values)}')


if __name__ == '__main__':
    main()
