"""Play the match logic without a robot."""

import csv
from datetime import datetime
from pathlib import Path

import pytest
from symbiote_behavior.match import diagram
from symbiote_behavior.match.log import COLUMNS, StateLog
from symbiote_behavior.match.machine import Event, MatchMachine, MAX_TRIES, Robot, State
from symbiote_behavior.match.machine import TRANSITIONS
from symbiote_behavior.match.rules import EARTH, L1_ZONE, RuleViolation, SKY, START_ZONE

SPOT = 'l1_shared_south'
CYCLE = [State.GO_TO_TRANSFER, State.DETECT_BLOCK, State.PICK, State.GO_TO_SPOT,
         State.ALIGN, State.PLACE, State.BACK_OFF, State.VERIFY]


class FakeRobot(Robot):
    """Notes what it was told to do."""

    def __init__(self):
        """Nothing done yet."""
        self.calls = []

    def __getattribute__(self, name):
        if name in ('calls', '__class__'):
            return object.__getattribute__(self, name)
        return lambda *args: self.calls.append((name, *args))


class Match:
    """A machine, its robot and its history."""

    def __init__(self):
        """Begin."""
        self.robot, self.history = FakeRobot(), []
        self.machine = MatchMachine(
            self.robot, SPOT, lambda old, event, new, _: self.history.append(new))

    @property
    def state(self):
        """Where the machine is."""
        return self.machine.state

    def succeed(self, steps=1):
        """Let the work of the current state succeed."""
        for _ in range(steps):
            rules = self.machine.rules
            event, detail = {
                State.GO_TO_TRANSFER: (Event.ARRIVED, ''),
                State.DETECT_BLOCK: (Event.SEEN, ''),
                State.PICK: (Event.PICKED, rules.next_kind(SPOT)),
                State.GO_TO_SPOT: (Event.ARRIVED, ''),
                State.ALIGN: (Event.ALIGNED, ''),
                State.PLACE: (Event.PLACED, (rules.held or [''])[0]),
                State.BACK_OFF: (Event.ARRIVED, ''),
                State.VERIFY: (Event.CONFIRMED, ''),
                State.RETRY: (Event.RELOCATED, '')}[self.state]
            assert self.machine.report(event, self.machine.token, detail)

    def fail(self):
        """Let the work of the current state fail."""
        assert self.machine.report(Event.FAILED, self.machine.token)

    def run_to(self, state):
        """Start and go on until a state of the first block."""
        self.machine.start()
        while self.state is not state:
            self.succeed()


def test_builds_one_tower():
    """Earth, earth, sky, each through the whole cycle."""
    match = Match()
    match.machine.start()
    match.succeed(3 * len(CYCLE))
    assert match.history == 3 * CYCLE + [State.DONE]
    assert [c[1] for c in match.robot.calls if c[0] == 'pick'] == [EARTH, EARTH, SKY]
    assert match.machine.rules.towers[SPOT].complete


def test_only_start_starts():
    """Nothing happens before the start."""
    match = Match()
    assert not match.machine.report(Event.ARRIVED, match.machine.token)
    assert match.state is State.WAIT_FOR_START and not match.robot.calls
    assert match.machine.start() and not match.machine.start()


@pytest.mark.parametrize('state', CYCLE)
def test_freeze_and_resume(state):
    """Freeze stops the robot in any state; Resume starts the same work again."""
    match = Match()
    match.run_to(state)
    work = match.robot.calls[-1]
    assert match.machine.freeze()
    assert match.state is State.FROZEN
    assert match.robot.calls[-1] == ('stop',)
    assert not match.machine.freeze() and not match.machine.start()
    assert match.machine.resume()
    assert match.state is state
    assert match.robot.calls[-1] == work
    match.succeed()


def test_freeze_before_start():
    """A frozen robot does not start."""
    match = Match()
    match.machine.freeze()
    assert not match.machine.start()
    match.machine.resume()
    assert match.state is State.WAIT_FOR_START


def test_result_during_freeze_counts_once():
    """The gripper finished at the moment of the Freeze: do not pick again."""
    match = Match()
    match.run_to(State.PICK)
    match.machine.freeze()
    match.machine.report(Event.PICKED, match.machine.token, EARTH)
    assert match.state is State.FROZEN
    match.machine.resume()
    assert match.state is State.GO_TO_SPOT
    assert [c[0] for c in match.robot.calls].count('pick') == 1
    assert match.machine.rules.held == [EARTH]


@pytest.mark.parametrize('zone', [START_ZONE, L1_ZONE])
def test_retry_goes_to_the_zone(zone):
    """Retry stops the robot, waits for the zone and then for a new start."""
    match = Match()
    match.run_to(State.DETECT_BLOCK)
    match.machine.rules.entered_l1 = True
    old = match.machine.token
    match.machine.retry(zone)
    assert match.robot.calls[-2:] == [('stop',), ('send_to', zone)]
    assert not match.machine.report(Event.SEEN, old)     # too late
    assert match.state is State.RETRY and not match.machine.start()
    match.succeed()
    assert match.state is State.WAIT_FOR_START
    match.machine.start()
    assert match.state is State.GO_TO_TRANSFER


def test_retry_rejected():
    """A forbidden Retry changes nothing."""
    match = Match()
    with pytest.raises(RuleViolation):
        match.machine.retry(START_ZONE)
    match.machine.start()
    with pytest.raises(RuleViolation):
        match.machine.retry(L1_ZONE)
    assert match.state is State.GO_TO_TRANSFER


@pytest.mark.parametrize('state, then', [
    (State.GO_TO_SPOT, State.GO_TO_SPOT),        # still holds the block
    (State.VERIFY, State.BACK_OFF)])             # has to look at it again
def test_retry_continues_where_it_makes_sense(state, then):
    """The block is neither forgotten nor fetched twice."""
    match = Match()
    match.run_to(state)
    match.machine.retry(START_ZONE)
    match.succeed()
    match.machine.start()
    assert match.state is then


def test_place_finishing_during_retry():
    """A block put down while the Retry is called is checked, not placed again."""
    match = Match()
    match.run_to(State.PLACE)
    token = match.machine.token
    match.machine.retry(START_ZONE)
    match.machine.report(Event.PLACED, token, EARTH)
    match.succeed()
    match.machine.start()
    assert match.state is State.BACK_OFF and not match.machine.rules.held


def test_retry_while_frozen():
    """The referee may call a Retry while the robot is frozen."""
    match = Match()
    match.run_to(State.ALIGN)
    match.machine.freeze()
    match.machine.retry(START_ZONE)
    assert match.state is State.RETRY


@pytest.mark.parametrize('state, back', [
    (State.PICK, State.DETECT_BLOCK), (State.PLACE, State.ALIGN),
    (State.GO_TO_TRANSFER, State.GO_TO_TRANSFER), (State.ALIGN, State.GO_TO_SPOT)])
def test_failures(state, back):
    """The robot tries again, and stops after the third failure."""
    match = Match()
    match.run_to(state)
    for _ in range(MAX_TRIES - 1):
        match.fail()
        assert match.state is back
        while match.state is not state:
            match.succeed()
    match.fail()
    assert match.state is State.STOPPED
    match.machine.retry(START_ZONE)
    match.succeed()
    assert match.machine.start()


def test_missing_block_is_not_counted():
    """If the camera does not see the block, the same kind is fetched again."""
    match = Match()
    match.run_to(State.VERIFY)
    match.fail()
    assert match.state is State.STOPPED
    assert match.machine.rules.next_kind(SPOT) == EARTH
    assert match.machine.rules.towers[SPOT].blocks == []


def test_log(tmp_path):
    """Every state change is in the file, with a time."""
    log = StateLog(tmp_path, clock=lambda: 12.5)
    machine = MatchMachine(FakeRobot(), SPOT, log.write)
    machine.start()
    machine.freeze()
    with log.path.open() as file:                        # while it is still open
        rows = list(csv.reader(file))
    assert tuple(rows[0]) == COLUMNS
    assert [row[2:5] for row in rows[1:]] == [
        ['WAIT_FOR_START', 'START', 'GO_TO_TRANSFER'],
        ['GO_TO_TRANSFER', 'FREEZE', 'FROZEN']]
    assert datetime.fromisoformat(rows[1][0]).tzinfo and rows[1][1] == '12.500'


def test_diagram_is_up_to_date():
    """The committed diagram shows this machine."""
    folder = Path(__file__).parents[1] / 'docs'
    assert (folder / 'match_states.mmd').read_text() == diagram.mermaid()
    assert (folder / 'match_states.dot').read_text() == diagram.graphviz()
    for state in State:
        assert state.name in diagram.mermaid() and state.name in diagram.graphviz()
    assert diagram.mermaid().count('-->') == len(TRANSITIONS) + 5
