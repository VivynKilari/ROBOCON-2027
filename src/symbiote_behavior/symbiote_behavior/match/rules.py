"""
The rules of the match that the Builder Robot (BR) must never break.

No ROS here. Numbers are those of Rulebook V1.1. Every method that would break a rule
raises RuleViolation and changes nothing.
"""

from dataclasses import dataclass, field as data_field
import math

from symbiote_behavior import field

EARTH, SKY, MUSTIKA = 'earth', 'sky', 'mustika'
TOWER = (EARTH, EARTH, SKY)         # 3.5.2, from the bottom up
MAX_BLOCKS = 2                      # 3.4.4
START_ZONE, L1_ZONE = 'start', 'l1'


class RuleViolation(Exception):
    """The action would break a rule."""


@dataclass(frozen=True)
class Spot:
    """A Building Spot, and the heading from which the BR builds on it."""

    name: str
    x: float
    y: float
    floor: float
    shared: bool
    heading: float


# The headings let the robot stand back far enough to see the top of the tower.
SPOTS = {spot.name: spot for spot in (
    Spot('l1_shared_south', 0.0, -2.72, field.L1_Z, True, math.radians(-20)),
    Spot('l1_shared_north', 0.0, 2.72, field.L1_Z, True, math.radians(20)),
    Spot('l1_corner_south', -2.72, -2.72, field.L1_Z, False, math.radians(-135)),
    Spot('l1_corner_north', -2.72, 2.72, field.L1_Z, False, math.radians(135)),
    Spot('l2_south_west', -1.25, -1.25, field.L2_Z, True, math.radians(-135)),
    Spot('l2_north_west', -1.25, 1.25, field.L2_Z, True, math.radians(135)),
    Spot('l2_south_east', 1.25, -1.25, field.L2_Z, True, math.radians(-45)),
    Spot('l2_north_east', 1.25, 1.25, field.L2_Z, True, math.radians(45)))}


@dataclass
class Tower:
    """What stands on one Building Spot."""

    blocks: list = data_field(default_factory=list)
    ours: bool = True               # our colour is up (3.5.7)

    @property
    def complete(self):
        """Whether it is a Complete Tower of our team."""
        return tuple(self.blocks) == TOWER and self.ours


class MatchRules:
    """Keeps count of what the BR holds and has built, and refuses what is forbidden."""

    def __init__(self):
        """Begin a match."""
        self.held = []
        self.towers = {name: Tower() for name in SPOTS}
        self.unverified = None      # the spot of a placed but not yet checked block
        self.mandate = False
        self.entered_l1 = False

    # --- Carrying -------------------------------------------------------------

    def check_take(self, kind):
        """At most two blocks, and never a block together with the Mustika."""
        if kind == MUSTIKA:
            if self.held:
                raise RuleViolation('The Mustika must be carried alone (3.6.7)')
            if not self.mandate:
                raise RuleViolation(
                    'The Mustika needs 2 Complete Towers, 1 of them in a Shared Area '
                    '(3.6.7)')
            return
        if MUSTIKA in self.held:
            raise RuleViolation('No block may be carried with the Mustika (3.6.7)')
        if len(self.held) >= MAX_BLOCKS:
            raise RuleViolation(f'At most {MAX_BLOCKS} blocks may be carried (3.4.4)')

    def take(self, kind):
        """Note that the BR now holds an object."""
        self.check_take(kind)
        self.held.append(kind)

    # --- Building -------------------------------------------------------------

    def next_kind(self, spot):
        """Return the kind of block that the tower needs next, None if finished."""
        blocks = self.towers[spot].blocks
        return TOWER[len(blocks)] if len(blocks) < len(TOWER) else None

    def check_place(self, kind, spot):
        """Towers are built earth, earth, sky."""
        if kind not in self.held:
            raise RuleViolation(f'The BR does not hold: {kind}')
        wanted = self.next_kind(spot)
        if wanted is None:
            raise RuleViolation(f'The tower on {spot} is finished (3.5.2)')
        if kind != wanted:
            raise RuleViolation(
                f'Out of order: {spot} needs {wanted} next, not {kind} (3.5.2)')

    def place(self, kind, spot):
        """Note that a block was put down. It counts once it has been verified."""
        self.check_place(kind, spot)
        self.held.remove(kind)
        self.towers[spot].blocks.append(kind)
        self.unverified = spot

    def verify(self):
        """Note that the block placed last really stands there."""
        self.unverified = None
        self._update_mandate()

    def lost(self):
        """Forget the block placed last: it is not where it should be (5.1.4)."""
        if self.unverified:
            self.towers[self.unverified].blocks.pop()
            self.unverified = None

    def set_ours(self, spot, ours):
        """Note that a Sky Block was flipped (3.5.8)."""
        self.towers[spot].ours = ours
        self._update_mandate()

    def _update_mandate(self):
        """Stays fulfilled once it has been reached (3.6.1, 3.6.2)."""
        complete = [SPOTS[name] for name, tower in self.towers.items()
                    if tower.complete and name != self.unverified]
        if len(complete) >= 2 and any(spot.shared for spot in complete):
            self.mandate = True

    # --- Retry ----------------------------------------------------------------

    def check_retry(self, zone):
        """Level 1's zone may be used once the BR has been on Level 1 (5.3.1)."""
        if zone not in (START_ZONE, L1_ZONE):
            raise RuleViolation(f'The Retry Zone must be {START_ZONE} or {L1_ZONE}')
        if zone == L1_ZONE and not self.entered_l1:
            raise RuleViolation(
                'The L1 Retry Zone needs the BR to have entered Level 1 before (5.3.1)')

    def retry(self, zone):
        """Blocks may be kept, a Mustika is taken away (5.3.2)."""
        self.check_retry(zone)
        if MUSTIKA in self.held:
            self.held.remove(MUSTIKA)
