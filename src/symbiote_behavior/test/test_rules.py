"""One test, or more, for every rule of the match."""

import pytest
from symbiote_behavior.match.rules import EARTH, L1_ZONE, MatchRules, MUSTIKA
from symbiote_behavior.match.rules import RuleViolation, SKY, START_ZONE

CORNERS = ('l1_corner_south', 'l1_corner_north')


def build(rules, spot, kinds=(EARTH, EARTH, SKY)):
    """Build a tower, or part of it, with every block verified."""
    for kind in kinds:
        rules.take(kind)
        rules.place(kind, spot)
        rules.verify()


def test_carries_two_blocks():
    """Two blocks are allowed, a third is not."""
    rules = MatchRules()
    rules.take(EARTH)
    rules.take(SKY)
    with pytest.raises(RuleViolation):
        rules.take(EARTH)
    assert rules.held == [EARTH, SKY]


@pytest.mark.parametrize('first, second', [
    (EARTH, MUSTIKA), (SKY, MUSTIKA), (MUSTIKA, EARTH), (MUSTIKA, SKY),
    (MUSTIKA, MUSTIKA)])
def test_mustika_is_carried_alone(first, second):
    """No block goes with the Mustika, in either order."""
    rules = MatchRules()
    rules.mandate = True
    rules.take(first)
    with pytest.raises(RuleViolation):
        rules.take(second)
    assert rules.held == [first]


def test_tower_order():
    """Earth, earth, sky completes a tower."""
    rules = MatchRules()
    build(rules, CORNERS[0])
    assert rules.towers[CORNERS[0]].complete


@pytest.mark.parametrize('standing, wrong', [
    ((), SKY), ((EARTH,), SKY), ((EARTH, EARTH), EARTH), ((EARTH, EARTH, SKY), SKY),
    ((EARTH, EARTH, SKY), EARTH)])
def test_out_of_order_is_rejected(standing, wrong):
    """Any other block is refused, and stays in the clamp."""
    rules = MatchRules()
    build(rules, CORNERS[0], standing)
    rules.take(wrong)
    with pytest.raises(RuleViolation):
        rules.place(wrong, CORNERS[0])
    assert rules.held == [wrong]
    assert rules.towers[CORNERS[0]].blocks == list(standing)


@pytest.mark.parametrize('spots, allowed', [
    ((), False),
    (('l1_shared_south',), False),                       # only one
    (('l2_south_west',), False),
    (CORNERS, False),                                    # none in a Shared Area
    (('l1_corner_south', 'l1_shared_south'), True),
    (('l1_corner_south', 'l2_south_west'), True),
    (('l1_shared_north', 'l2_north_west'), True),
    ((*CORNERS, 'l1_shared_south'), True)])
def test_mustika_needs_two_towers_one_shared(spots, allowed):
    """The Sanctuary Mandate comes before the Mustika."""
    rules = MatchRules()
    for spot in spots:
        build(rules, spot)
    if allowed:
        rules.take(MUSTIKA)
        assert rules.held == [MUSTIKA]
    else:
        with pytest.raises(RuleViolation):
            rules.take(MUSTIKA)


def test_unfinished_or_unchecked_towers_do_not_count():
    """A tower counts only when it is complete, seen by the camera, and ours."""
    rules = MatchRules()
    build(rules, 'l1_shared_south')
    build(rules, 'l1_corner_south', (EARTH, EARTH))
    assert not rules.mandate
    rules.take(SKY)
    rules.place(SKY, 'l1_corner_south')
    assert not rules.mandate                             # not verified yet
    rules.set_ours('l1_shared_south', False)             # the opponent flips one
    rules.verify()
    assert not rules.mandate
    rules.set_ours('l1_shared_south', True)
    assert rules.mandate


def test_mandate_stays():
    """Once fulfilled, the opponent cannot take it away again (3.6.2)."""
    rules = MatchRules()
    build(rules, 'l1_shared_south')
    build(rules, 'l1_corner_south')
    rules.set_ours('l1_shared_south', False)
    rules.take(MUSTIKA)


def test_l1_retry_zone_needs_level_1():
    """The start zone is always allowed, Level 1's only after having been there."""
    rules = MatchRules()
    rules.retry(START_ZONE)
    with pytest.raises(RuleViolation):
        rules.retry(L1_ZONE)
    rules.entered_l1 = True
    rules.retry(L1_ZONE)
    with pytest.raises(RuleViolation):
        rules.retry('somewhere')


def test_retry_keeps_blocks_but_not_the_mustika():
    """Rule 5.3.2."""
    rules = MatchRules()
    rules.take(EARTH)
    rules.retry(START_ZONE)
    assert rules.held == [EARTH]
    rules.held, rules.mandate = [MUSTIKA], True
    rules.retry(START_ZONE)
    assert rules.held == []
