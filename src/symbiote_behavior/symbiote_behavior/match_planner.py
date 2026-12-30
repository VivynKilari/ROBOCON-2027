"""
Estimates what different Builder Robot (BR) strategies score in a match.

It plays many random matches, action by action, against the clock. No ROS and no physics
here: how long each action takes and how often it fails comes from
config/match_planner.yaml. The rules come from match/rules.py, which refuses whatever is not
allowed. All assumptions are listed in the README.
"""

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import random
from statistics import mean

from symbiote_behavior import field
from symbiote_behavior.match.rules import EARTH, L1_ZONE, MatchRules, MUSTIKA, SKY
from symbiote_behavior.match.rules import SPOTS, START_ZONE, TOWER
import yaml

# Rulebook V1.1, chapter 8.
DURATION = 180.0
TOWER_POINTS = {field.L1_Z: (10, 20, 40), field.L2_Z: (20, 40, 80)}
DELIVERY_POINTS, MUSTIKA_POINTS = 5, 250

L1_SPOTS = ('l1_corner_south', 'l1_corner_north', 'l1_shared_south', 'l1_shared_north')
RIVAL_SPOT = 'l1_shared_north'      # where the opponent builds
ON_L2 = 'l2'                        # anywhere on Level 2
ACTIONS = ('drive', 'climb_ramp', 'climb_up', 'climb_down', 'pick_earth', 'pick_pair',
           'pick_sky', 'place_earth', 'place_pair', 'place_sky', 'place_sky_l2',
           'receive_mustika', 'enshrine_mustika', 'flip', 'retry')


@dataclass(frozen=True)
class Strategy:
    """What the BR does, in this order."""

    text: str
    towers: tuple
    mustika: bool = False
    spare: str = ''             # afterwards: 'build', or 'flip' first and then build


STRATEGIES = {
    'A': Strategy('L1 towers only', L1_SPOTS),
    'B': Strategy('Two L1 towers, then Mustika',
                  ('l1_corner_south', 'l1_shared_south'), True),
    'C': Strategy('Shared L1 tower first, then own tower, Mustika',
                  ('l1_shared_south', 'l1_corner_south'), True),
    'D1': Strategy('As B, spare time: more L1 towers',
                   ('l1_corner_south', 'l1_shared_south'), True, 'build'),
    'D2': Strategy('As B, spare time: flip Sky Blocks, then towers',
                   ('l1_corner_south', 'l1_shared_south'), True, 'flip'),
    'E': Strategy('Shared L2 tower first, then own L1 tower, Mustika',
                  ('l2_south_west', 'l1_corner_south'), True)}


@dataclass(frozen=True)
class Opponent:
    """What the other team does. Seconds, None = never."""

    tower_at: float = None      # its own tower on RIVAL_SPOT is complete
    flips_after: float = None   # it flips our shared Sky Block, this long after it is placed
    flips_at: float = None      # the same, but at this time of the match


@dataclass(frozen=True)
class Result:
    """Many matches of one strategy. mustika is the share of matches with a Mustika."""

    average: float
    best: int
    worst: int
    mustika: float


class TimeUp(Exception):
    """The buzzer sounds."""


# --- The numbers --------------------------------------------------------------------


def load(path):
    """Read and check the file with times and failure chances."""
    with open(path) as file:
        numbers = yaml.safe_load(file)
    check(numbers)
    return numbers


def check(numbers):
    """Raise ValueError if a number is missing or cannot be right."""
    def positive(name, value):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
            raise ValueError(f'{name}: needs a time in seconds, not {value}')

    def chance(name, value):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or (
                not 0 <= value <= 1):
            raise ValueError(f'{name}: fail must be from 0 to 1, not {value}')

    for name in ACTIONS:
        action = numbers['actions'].get(name)
        if not isinstance(action, dict):
            raise ValueError(f'{name}: missing')
        if name != 'drive':
            positive(name, action.get('time'))
        if name != 'retry':
            chance(name, action.get('fail'))
    for start, goals in numbers['drives'].items():
        for goal, seconds in goals.items():
            positive(f'{start} to {goal}', seconds)
    for name in ('first_load', 'next_load', 'mustika'):
        positive(name, numbers['transporter'].get(name))
    chance('transporter', numbers['transporter'].get('fail'))
    chance('time_spread', numbers['time_spread'])


# --- Scoring ------------------------------------------------------------------------


def score(standing, foreign=(), delivered=0, enshrined=False):
    """Return our points. foreign: spots where the opponent placed the Earth Blocks."""
    points = DELIVERY_POINTS * delivered + MUSTIKA_POINTS * enshrined
    for name, tower in standing.items():
        for layer, kind in enumerate(tower.blocks):
            if tower.ours if kind == SKY else name not in foreign:
                points += TOWER_POINTS[SPOTS[name].floor][layer]
    return points


# --- One match ----------------------------------------------------------------------


class Match:
    """One match, played until the buzzer."""

    def __init__(self, strategy, numbers, rng, opponent):
        """Put both robots at the start."""
        self.strategy, self.numbers = strategy, numbers
        self.rng, self.opponent = rng, opponent
        self.rules = MatchRules()
        self.now = 0.0
        self.place = 'start'
        self.foreign = set()
        self.completed = {}             # our own towers: spot and time
        self.started = set()            # spots we build on
        self.flipped = False            # the opponent has flipped our Sky Block
        self.mandate_at = self.enshrined_at = None
        self.area = []                  # blocks in the Transfer Area, there from area_from
        self.area_from = 0.0
        self.loads = self.delivered = 0
        # None: the TR is not fetching blocks, but waits for the Mustika.
        self.load_ready = self._vary(numbers['transporter']['first_load'])

    @property
    def enshrined(self):
        """Whether the Mustika is on the Central Pillar."""
        return self.enshrined_at is not None

    @property
    def score(self):
        """Our points."""
        return score(self.rules.towers, self.foreign, self.delivered, self.enshrined)

    def play(self):
        """Follow the strategy until the time is up."""
        try:
            for spot in self.strategy.towers:
                self._build(spot)
            if self.strategy.mustika:
                self._bring_mustika()
            if self.strategy.spare:
                self._use_spare_time()
        except TimeUp:
            pass
        self.now = DURATION
        self._opponent_acts()

    # --- Time and chance ------------------------------------------------------------

    def _vary(self, seconds):
        spread = self.numbers['time_spread']
        return seconds * self.rng.uniform(1 - spread, 1 + spread)

    def _pass(self, seconds):
        if self.now + seconds > DURATION:
            raise TimeUp
        self.now += seconds
        self._opponent_acts()

    def _act(self, name, seconds=None):
        """Do something and return whether it worked."""
        action = self.numbers['actions'][name]
        self._pass(self._vary(action['time'] if seconds is None else seconds))
        return self.rng.random() >= action['fail']

    def _opponent_acts(self):
        their, towers = self.opponent, self.rules.towers
        if (their.tower_at is not None and self.now >= their.tower_at and
                RIVAL_SPOT not in self.started | self.foreign):
            towers[RIVAL_SPOT].blocks = list(TOWER)
            towers[RIVAL_SPOT].ours = False
            self.foreign.add(RIVAL_SPOT)
        if self.flipped:
            return
        for spot, since in self.completed.items():
            when = their.flips_at
            if when is None and their.flips_after is not None:
                when = since + their.flips_after
            if SPOTS[spot].shared and when is not None and self.now >= when:
                self.rules.set_ours(spot, False)
                self.flipped = True
                return

    # --- Moving ---------------------------------------------------------------------

    def _drive_time(self, goal):
        drives = self.numbers['drives']
        for a, b in ((self.place, goal), (goal, self.place)):
            if b in drives.get(a, {}):
                return drives[a][b]
        raise ValueError(f'drives: no time from {self.place} to {goal}')

    def _next_step(self, goal):
        """Return the action that brings the BR closer to a place, and where it leads."""
        if self.place == 'start':
            return 'drive', 'ramp_foot'
        if self.place == 'ramp_foot':
            return 'climb_ramp', 'transfer'
        if self.place == ON_L2:
            return 'climb_down', 'l2_foot'
        if goal == ON_L2:
            return ('climb_up', ON_L2) if self.place == 'l2_foot' else ('drive', 'l2_foot')
        return 'drive', goal

    def _go(self, goal):
        """Go somewhere. Return False if a Retry took the Mustika away on the way."""
        while self.place != goal:
            action, there = self._next_step(goal)
            if self._act(action, self._drive_time(there) if action == 'drive' else None):
                self.place = there
                self.rules.entered_l1 |= action == 'climb_ramp'
                continue
            carried = MUSTIKA in self.rules.held
            self._retry()
            if carried:
                return False
        return True

    def _retry(self):
        """People carry the BR to a Retry Zone (5.3)."""
        self._pass(self._vary(self.numbers['actions']['retry']['time']))
        zone = L1_ZONE if self.rules.entered_l1 else START_ZONE
        self.rules.retry(zone)
        self.place = 'l1_retry_zone' if zone == L1_ZONE else 'start'

    # --- The TR ---------------------------------------------------------------------

    def _fetches_blocks(self):
        """Before the Mustika, the TR brings only the blocks that the plan needs."""
        return (not self.strategy.mustika or self.enshrined or
                self.loads < len(self.strategy.towers))

    def _deliver(self):
        """Let the TR put down two Earth Blocks and a Sky Block as soon as it can."""
        times = self.numbers['transporter']
        when = max(self.now, self.now + self._vary(times['next_load'])
                   if self.load_ready is None else self.load_ready)
        while self.rng.random() < times['fail']:
            when += self._vary(times['next_load'])
            if when > DURATION:
                break
        self.area += TOWER
        self.area_from = when
        self.loads += 1
        if when <= DURATION:
            self.delivered += len(TOWER)
        self.load_ready = (when + self._vary(times['next_load'])
                           if self._fetches_blocks() else None)

    def _wait_until(self, when):
        self._pass(max(0.0, when - self.now))

    # --- Building -------------------------------------------------------------------

    def _build(self, spot):
        """Finish the tower on a spot."""
        self.started.add(spot)
        while self.rules.next_kind(spot):
            if not self.rules.held:
                self._pick(self._next_blocks(spot))
            self._place(spot)

    def _next_blocks(self, spot):
        if self.rules.next_kind(spot) == SKY:
            return [SKY]
        pair = self.numbers['carry_pairs'] and not self.rules.towers[spot].blocks
        return [EARTH, EARTH] if pair else [EARTH]

    def _pick(self, blocks):
        self._go('transfer')
        if any(self.area.count(kind) < blocks.count(kind) for kind in blocks):
            self._deliver()
        self._wait_until(self.area_from)
        while not self._act('pick_pair' if len(blocks) == 2 else f'pick_{blocks[0]}'):
            pass
        for kind in blocks:
            self.area.remove(kind)
            self.rules.take(kind)
        if not self.area and self._fetches_blocks():
            self._deliver()

    def _place(self, spot):
        blocks = list(self.rules.held)
        on_l2 = blocks == [SKY] and SPOTS[spot].floor == field.L2_Z     # 3.5.4
        self._go(ON_L2 if on_l2 else spot)
        name = 'place_pair' if len(blocks) == 2 else f'place_{blocks[0]}'
        if self._act(name + '_l2' if on_l2 else name):
            for kind in blocks:
                self.rules.place(kind, spot)
                self.rules.verify()
            if self.rules.towers[spot].complete:
                self.completed[spot] = self.now
            self._note_mandate()
            return
        self.rules.held.clear()         # invalid, taken off the field (5.1.4, 6.3)
        if SKY in blocks:
            self._retry()               # a dropped Sky Block forces one (6.3)

    def _note_mandate(self):
        if self.rules.mandate and self.mandate_at is None:
            self.mandate_at = self.now

    # --- Mustika and flipping ---------------------------------------------------------

    def _bring_mustika(self):
        while not self.rules.mandate:
            self._flip(self._showing_theirs()[0])
        ready = self.mandate_at + self._vary(self.numbers['transporter']['mustika'])
        while not self.enshrined:
            self._go('transfer')
            self._wait_until(ready)
            if self._act('receive_mustika'):
                self.rules.take(MUSTIKA)
                if self._go(ON_L2) and self._act('enshrine_mustika'):
                    self.enshrined_at = self.now
                self.rules.held.clear()
            if not self.enshrined:      # dropped or taken away: the TR gets another one
                ready = self.now + self._vary(self.numbers['transporter']['mustika'])
        self._deliver()

    def _showing_theirs(self):
        """Return the towers that show the opponent's colour, those on Level 1 first."""
        return sorted((name for name, tower in self.rules.towers.items()
                       if tuple(tower.blocks) == TOWER and not tower.ours),
                      key=lambda name: SPOTS[name].floor)

    def _flip(self, spot):
        self._go(ON_L2 if SPOTS[spot].floor == field.L2_Z else spot)
        if self._act('flip'):
            self.rules.set_ours(spot, True)
            self._note_mandate()
        else:
            self._retry()               # the tower is restored (3.5.8)

    def _use_spare_time(self):
        while True:
            theirs = self._showing_theirs() if self.strategy.spare == 'flip' else []
            free = [spot for spot in L1_SPOTS if self.rules.next_kind(spot)]
            if theirs:
                self._flip(theirs[0])
            elif free:
                self._build(free[0])
            else:
                self._pass(1.0)


# --- Many matches ---------------------------------------------------------------------


def simulate(strategy, numbers, opponent, matches=1000, seed=0):
    """Play random matches and sum them up. Match n has the same luck in every strategy."""
    played = [Match(strategy, numbers, random.Random(f'{seed} {n}'), opponent)
              for n in range(matches)]
    for match in played:
        match.play()
    scores = [match.score for match in played]
    return Result(mean(scores), max(scores), min(scores),
                  mean(match.enshrined for match in played))


def table(numbers, opponent, matches=1000, seed=0):
    """Compare all strategies in a Markdown table."""
    width = max(len(strategy.text) for strategy in STRATEGIES.values()) + 5
    lines = [f'| {"Strategy":{width}} | Average | Best | Worst | Mustika |',
             f'|{"-" * (width + 2)}|--------:|-----:|------:|--------:|']
    for name, strategy in STRATEGIES.items():
        r = simulate(strategy, numbers, opponent, matches, seed)
        lines.append(f'| {f"{name}  {strategy.text}":{width}} | {r.average:7.0f} | '
                     f'{r.best:4} | {r.worst:5} | {r.mustika:7.0%} |')
    return '\n'.join(lines)


def scale(numbers, factor):
    """Make every action of the BR faster (below 1) or slower."""
    for action in numbers['actions'].values():
        if 'time' in action:
            action['time'] *= factor
    for goals in numbers['drives'].values():
        for goal in goals:
            goals[goal] *= factor


def main():
    """Print the comparison."""
    parser = argparse.ArgumentParser(description='Compare Builder Robot strategies.')
    parser.add_argument('--file', type=Path, help='times and failure chances')
    parser.add_argument('--matches', type=int, default=1000)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--speed', type=float, default=1.0,
                        help='2 = every action of the BR takes half the time')
    args = parser.parse_args()
    if args.matches < 1 or not (args.speed > 0 and math.isfinite(args.speed)):
        parser.error('--matches and --speed must be above 0')
    if args.file is None:
        from ament_index_python.packages import get_package_share_directory
        args.file = Path(get_package_share_directory('symbiote_behavior')) / 'config' / (
            'match_planner.yaml')
    numbers = load(args.file)
    scale(numbers, 1 / args.speed)
    if not numbers['real_robot_data']:
        print('PLACEHOLDER NUMBERS: simulated times and guesses, no real robot data yet.\n')
    their = numbers['opponent']
    for title, flips in (
            ('The opponent leaves our Sky Blocks alone', {}),
            (f'The opponent flips our shared Sky Block {their["flips_after"]:g} s after it '
             'is placed', {'flips_after': their['flips_after']}),
            (f'The opponent flips it at {their["flips_at"]:g} s, too late to answer',
             {'flips_at': their['flips_at']})):
        opponent = Opponent(tower_at=their['tower_at'], **flips)
        print(f'{title} ({args.matches} matches each)\n')
        print(table(numbers, opponent, args.matches, args.seed) + '\n')
