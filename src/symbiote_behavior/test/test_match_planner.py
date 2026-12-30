"""Scores, rules and strategies of the match planner, with simple made-up times."""

import copy
from pathlib import Path
import random

import pytest
from symbiote_behavior import match_planner
from symbiote_behavior.match.rules import TOWER
from symbiote_behavior.match_planner import Match, Opponent, STRATEGIES

FILE = Path(__file__).parents[1] / 'config' / 'match_planner.yaml'
ALONE = Opponent(tower_at=None)
SOUTH, CORNER = 'l1_shared_south', 'l1_corner_south'


@pytest.fixture
def numbers():
    """Every action takes 1 s, never fails and never varies; the TR needs 1 s too."""
    result = match_planner.load(FILE)
    result['time_spread'] = 0.0
    for action in result['actions'].values():
        action.update(time=1.0, fail=0.0)
    for start in result['drives'].values():
        start.update(dict.fromkeys(start, 1.0))
    result['transporter'] = {'first_load': 1.0, 'next_load': 1.0, 'mustika': 1.0, 'fail': 0.0}
    return result


def play(numbers, strategy, opponent=ALONE, seed=0):
    """Play one match."""
    match = Match(STRATEGIES[strategy], numbers, random.Random(seed), opponent)
    match.play()
    return match


def towers(*spots, ours=True):
    """Return complete towers on these spots."""
    rules = match_planner.MatchRules()
    for spot in spots:
        rules.towers[spot].blocks = list(TOWER)
        rules.towers[spot].ours = ours
    return rules.towers


# --- Scoring, Rulebook 8 --------------------------------------------------------


@pytest.mark.parametrize('spot, blocks, points', [
    (CORNER, 1, 10), (CORNER, 2, 30), (CORNER, 3, 70),
    ('l2_south_west', 1, 20), ('l2_south_west', 2, 60), ('l2_south_west', 3, 140)])
def test_tower_points(spot, blocks, points):
    """Each block counts by its layer and level."""
    standing = towers(spot)
    standing[spot].blocks = list(TOWER[:blocks])
    assert match_planner.score(standing) == points


def test_transfer_and_mustika_points():
    """5 points per delivered block, 250 for the Mustika."""
    assert match_planner.score({}, delivered=3) == 15
    assert match_planner.score({}, enshrined=True) == 250


def test_flipped_sky_block_scores_for_the_opponent():
    """We keep the Earth Blocks (8.3.3)."""
    assert match_planner.score(towers(SOUTH, ours=False)) == 30


def test_stolen_tower_gives_only_the_sky_block():
    """The Earth Blocks stay the opponent's (8.3.3)."""
    assert match_planner.score(towers(SOUTH), foreign={SOUTH}) == 40


# --- Playing ----------------------------------------------------------------------


def test_l1_only_never_takes_the_mustika(numbers):
    """Strategy A fills all four spots on Level 1 and does nothing else."""
    match = play(numbers, 'A')
    assert sum(tower.complete for tower in match.rules.towers.values()) == 4
    assert not match.enshrined


@pytest.mark.parametrize('name', ['B', 'C', 'D1', 'D2', 'E'])
def test_mustika_strategies_enshrine_it(numbers, name):
    """With enough time, all of them reach the Mustika after the mandate."""
    match = play(numbers, name)
    assert match.enshrined
    assert match.rules.mandate


def test_timeline(numbers):
    """The whole of strategy B by hand, every step 1 s."""
    match = play(numbers, 'B')
    # To the Transfer Area 2; each tower: pick, go, place, back, pick, go, place = 7,
    # and 1 to go back in between.
    assert match.mandate_at == 2 + 7 + 1 + 7
    # Back and the TR's trip at the same time 1, receive, to Level 2's foot, climb, enshrine.
    assert match.enshrined_at == match.mandate_at + 1 + 4
    # Two towers, the Mustika, the two loads used and one more brought at the end.
    assert match.score == 2 * 70 + 250 + 5 * 9


def test_mustika_is_fetched_only_after_the_mandate(numbers):
    """The TR may not take it from the pillar earlier (4.5.1)."""
    fast = play(numbers, 'B')
    numbers['transporter']['mustika'] = 21.0
    slow = play(numbers, 'B')
    assert slow.mandate_at == fast.mandate_at
    assert slow.enshrined_at == fast.enshrined_at + 20


def test_waits_for_the_first_load(numbers):
    """Without blocks there is nothing to build."""
    fast = play(numbers, 'B')
    numbers['transporter']['first_load'] = 32.0
    assert play(numbers, 'B').mandate_at == fast.mandate_at + 30


def test_nothing_counts_after_the_buzzer(numbers):
    """A block still in the clamp at 180 s gives no points (8.6.1)."""
    numbers['actions']['place_sky']['time'] = 171.9      # begins after 8 s
    assert play(numbers, 'B').rules.towers[CORNER].complete
    numbers['actions']['place_sky']['time'] = 172.1
    late = play(numbers, 'B')
    assert late.rules.towers[CORNER].blocks == ['earth', 'earth']
    assert late.now == 180


def test_single_earth_blocks_take_longer(numbers):
    """If stacked pairs are not allowed, each Earth Block needs its own trip."""
    pairs = play(numbers, 'B')
    numbers['carry_pairs'] = False
    assert play(numbers, 'B').mandate_at == pairs.mandate_at + 2 * 4


def test_spare_time_builds_or_flips(numbers):
    """D1 builds more towers; D2 also takes the opponent's tower."""
    rival = Opponent(tower_at=1.0)
    plain, build, flip = (play(numbers, name, rival) for name in ('B', 'D1', 'D2'))
    north = 'l1_shared_north'
    assert build.score > plain.score
    assert not build.rules.towers[north].ours
    assert flip.rules.towers[north].ours
    assert flip.score == build.score + 40


# --- Failures ---------------------------------------------------------------------


@pytest.mark.parametrize('action, enshrined, blocks', [
    ('climb_ramp', False, 0), ('pick_pair', False, 0), ('place_pair', False, 0),
    ('place_sky', False, 2), ('receive_mustika', False, 6), ('climb_up', False, 6),
    ('enshrine_mustika', False, 6)])
def test_an_action_that_always_fails_stops_the_plan(numbers, action, enshrined, blocks):
    """Everything before it still counts."""
    numbers['actions'][action]['fail'] = 1.0
    match = play(numbers, 'B')
    assert match.enshrined == enshrined
    assert sum(len(tower.blocks) for tower in match.rules.towers.values()) == blocks


def test_dropped_sky_block_forces_a_retry(numbers):
    """Rule 6.3; dropped Earth Blocks only have to be replaced (5.1.4)."""
    numbers['actions']['retry']['time'] = 200.0             # visible: it ends the match
    for action, after_that in (('place_sky', False), ('place_pair', True)):
        numbers['actions'][action]['fail'] = 0.5
        matches = [play(numbers, 'A', seed=seed) for seed in range(20)]
        numbers['actions'][action]['fail'] = 0.0
        finished = [all(tower.complete for name, tower in match.rules.towers.items()
                        if name.startswith('l1')) for match in matches]
        assert all(finished) == after_that


def test_retry_takes_the_mustika_away(numbers):
    """If the BR never gets up to Level 2 with it, nothing is enshrined (5.3.2)."""
    match = Match(STRATEGIES['B'], numbers, random.Random(0), ALONE)
    match.place, match.rules.mandate, match.rules.entered_l1 = 'transfer', True, True
    match.rules.take('mustika')
    numbers['actions']['climb_up']['fail'] = 1.0
    assert not match._go('l2')
    assert match.rules.held == []
    assert match.place == 'l1_retry_zone'


def test_dropped_mustika_is_fetched_again(numbers):
    """A failure costs another trip of the TR, not the match (6.2)."""
    good = play(numbers, 'B')
    numbers['actions']['enshrine_mustika']['fail'] = 0.5
    late = [play(numbers, 'B', seed=seed) for seed in range(20)]
    assert all(match.enshrined for match in late)
    assert max(match.enshrined_at for match in late) > good.enshrined_at


@pytest.mark.parametrize('name', STRATEGIES)
def test_survives_random_trouble(numbers, name):
    """With many failures and flips no strategy ever breaks a rule."""
    for action in numbers['actions'].values():
        action['fail'] = 0.3
    numbers['transporter']['fail'] = 0.3
    for seed in range(200):
        match = play(numbers, name, Opponent(tower_at=30.0, flips_after=5.0), seed)
        assert match.rules.mandate or not match.enshrined
        assert match.now == 180


# --- The opponent flips our shared Sky Block ----------------------------------------


def test_flip_at_the_end_costs_40(numbers):
    """Too late to answer: only the Sky Block's points are lost."""
    last = Opponent(tower_at=None, flips_at=179.9)
    assert play(numbers, 'B', last).score == play(numbers, 'B').score - 40


def test_flip_after_the_mandate_does_not_stop_the_mustika(numbers):
    """The mandate is permanent (3.6.2)."""
    flipped = play(numbers, 'B', Opponent(tower_at=None, flips_after=1.0))
    assert flipped.enshrined_at == play(numbers, 'B').enshrined_at


def test_flip_before_the_mandate_has_to_be_undone(numbers):
    """Shared tower first: it can be taken before the second tower stands (3.6.1)."""
    free = play(numbers, 'C')
    flipped = play(numbers, 'C', Opponent(tower_at=None, flips_after=1.0))
    assert flipped.mandate_at == free.mandate_at + 2        # drive there and flip
    assert flipped.rules.towers[SOUTH].ours


def test_spare_time_takes_it_back(numbers):
    """Only D2 flips after the Mustika."""
    flips = Opponent(tower_at=None, flips_after=1.0)
    assert not play(numbers, 'B', flips).rules.towers[SOUTH].ours
    assert not play(numbers, 'D1', flips).rules.towers[SOUTH].ours
    assert play(numbers, 'D2', flips).rules.towers[SOUTH].ours


# --- Many matches -------------------------------------------------------------------


def test_summary(numbers):
    """Average, best, worst and share of Mustikas; the same seed repeats them."""
    numbers['actions']['enshrine_mustika']['fail'] = 0.9
    numbers['actions']['climb_down']['time'] = 200.0
    result = match_planner.simulate(STRATEGIES['B'], numbers, ALONE, 300, seed=1)
    assert result == match_planner.simulate(STRATEGIES['B'], numbers, ALONE, 300, seed=1)
    assert result.worst < result.average < result.best
    assert result.mustika == pytest.approx(0.1, abs=0.06)


def test_strategies_meet_the_same_luck(numbers):
    """B and D1 are the same up to the Mustika, so they must reach it equally often."""
    numbers['time_spread'] = 0.5
    for action in numbers['actions'].values():
        action.update(time=6.0, fail=0.1)
    b, d1 = (match_planner.simulate(STRATEGIES[name], numbers, ALONE, 200)
             for name in ('B', 'D1'))
    assert 0 < b.mustika < 1
    assert b.mustika == d1.mustika
    assert b.average <= d1.average


def test_table_lists_every_strategy(numbers):
    """One row each, with the numbers asked for."""
    table = match_planner.table(numbers, ALONE, matches=2, seed=0)
    header, _, *rows = table.splitlines()
    for word in ('Average', 'Best', 'Worst', 'Mustika'):
        assert word in header
    assert [row.split('|')[1].split()[0] for row in rows] == list(STRATEGIES)


@pytest.mark.parametrize('path, value', [
    (('actions', 'pick_pair', 'fail'), 1.5), (('actions', 'pick_pair', 'time'), -1.0),
    (('drives', 'transfer', 'l2_foot'), None), (('actions', 'climb_up'), None)])
def test_bad_numbers_are_refused(path, value):
    """A slip in the file is reported, not simulated."""
    data = copy.deepcopy(match_planner.load(FILE))
    place = data
    for key in path[:-1]:
        place = place[key]
    place[path[-1]] = value
    with pytest.raises(ValueError, match=path[1]):
        match_planner.check(data)
