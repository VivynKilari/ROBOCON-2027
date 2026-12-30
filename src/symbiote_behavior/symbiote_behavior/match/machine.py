"""
The match as a state machine. No ROS here.

TRANSITIONS is the only description of the flow: the machine runs it, and diagram.py
draws it, so the picture always shows what the robot does.
"""

from dataclasses import dataclass
from enum import Enum

from symbiote_behavior.match.rules import MatchRules, RuleViolation

MAX_TRIES = 3


class State(Enum):
    """What the robot is doing."""

    WAIT_FOR_START = 'Wait for start'
    GO_TO_TRANSFER = 'Go to Transfer Area'
    DETECT_BLOCK = 'Detect block'
    PICK = 'Pick'
    GO_TO_SPOT = 'Go to Building Spot'
    ALIGN = 'Align by camera'
    PLACE = 'Place'
    BACK_OFF = 'Back off'
    VERIFY = 'Verify'
    DONE = 'Tower done'
    STOPPED = 'Stopped, needs Retry'
    FROZEN = 'Frozen'
    RETRY = 'Retry'


class Event(Enum):
    """What can happen."""

    START = 'start'
    ARRIVED = 'arrived'
    SEEN = 'right block seen'
    PICKED = 'picked'
    ALIGNED = 'aligned'
    PLACED = 'placed'
    CONFIRMED = 'block stands'
    FAILED = 'failed'
    FREEZE = 'Freeze'
    RESUME = 'Resume'
    RETRY = 'Retry'
    RELOCATED = 'BR is in the Retry Zone'


@dataclass(frozen=True)
class Transition:
    """An arrow of the diagram. Of several that fit, the first whose guard holds wins."""

    source: State
    event: Event
    target: State
    guard: str = ''


GUARDS = {
    'placed block not verified': lambda m: m.rules.unverified is not None,
    'carrying a block': lambda m: bool(m.rules.held),
    'tower complete': lambda m: m.rules.next_kind(m.spot) is None,
    'tries left': lambda m: m.failures.get(m.state, 0) < MAX_TRIES,
}
S, E = State, Event
TRANSITIONS = (
    Transition(S.WAIT_FOR_START, E.START, S.BACK_OFF, 'placed block not verified'),
    Transition(S.WAIT_FOR_START, E.START, S.GO_TO_SPOT, 'carrying a block'),
    Transition(S.WAIT_FOR_START, E.START, S.GO_TO_TRANSFER),
    Transition(S.GO_TO_TRANSFER, E.ARRIVED, S.DETECT_BLOCK),
    Transition(S.GO_TO_TRANSFER, E.FAILED, S.GO_TO_TRANSFER, 'tries left'),
    Transition(S.GO_TO_TRANSFER, E.FAILED, S.STOPPED),
    Transition(S.DETECT_BLOCK, E.SEEN, S.PICK),
    Transition(S.PICK, E.PICKED, S.GO_TO_SPOT),
    Transition(S.PICK, E.FAILED, S.DETECT_BLOCK, 'tries left'),
    Transition(S.PICK, E.FAILED, S.STOPPED),
    Transition(S.GO_TO_SPOT, E.ARRIVED, S.ALIGN),
    Transition(S.GO_TO_SPOT, E.FAILED, S.GO_TO_SPOT, 'tries left'),
    Transition(S.GO_TO_SPOT, E.FAILED, S.STOPPED),
    Transition(S.ALIGN, E.ALIGNED, S.PLACE),
    Transition(S.ALIGN, E.FAILED, S.GO_TO_SPOT, 'tries left'),
    Transition(S.ALIGN, E.FAILED, S.STOPPED),
    Transition(S.PLACE, E.PLACED, S.BACK_OFF),
    Transition(S.PLACE, E.FAILED, S.ALIGN, 'tries left'),
    Transition(S.PLACE, E.FAILED, S.STOPPED),
    Transition(S.BACK_OFF, E.ARRIVED, S.VERIFY),
    Transition(S.BACK_OFF, E.FAILED, S.BACK_OFF, 'tries left'),
    Transition(S.BACK_OFF, E.FAILED, S.STOPPED),
    Transition(S.VERIFY, E.CONFIRMED, S.DONE, 'tower complete'),
    Transition(S.VERIFY, E.CONFIRMED, S.GO_TO_TRANSFER),
    Transition(S.VERIFY, E.FAILED, S.STOPPED),
    Transition(S.RETRY, E.RELOCATED, S.WAIT_FOR_START),
)
# Freeze works in every state, so that nothing can start moving after it. Retry works
# in every state after the start.
CAN_FREEZE = tuple(s for s in S if s is not S.FROZEN)
CAN_RETRY = tuple(s for s in S if s not in (S.WAIT_FOR_START, S.RETRY))


class Robot:
    """
    What the machine needs from the robot.

    Each method only starts the work. The result comes back through the machine's
    report(), with the token that the machine had when the work was started.
    """

    def go_to(self, state):
        """Navigate to the place that belongs to a state."""

    def look_for(self, kind):
        """Look for a block in the Transfer Area."""

    def pick(self, kind):
        """Pick the block that was seen."""

    def align(self):
        """Use the camera to stand exactly in front of the spot."""

    def place(self, kind):
        """Put the block on the spot."""

    def verify(self, kind):
        """Check by camera that the block stands on the spot."""

    def stop(self):
        """Stop everything that moves, now."""

    def send_to(self, zone):
        """Wait until the robot has been brought to a Retry Zone."""


class MatchMachine:
    """Builds one tower on one spot."""

    def __init__(self, robot, spot, on_change=None, rules=None):
        """on_change is called with (old state, event, new state, detail)."""
        self.robot, self.spot = robot, spot
        self.rules = rules or MatchRules()
        self.on_change = on_change or (lambda *_: None)
        self.state = S.WAIT_FOR_START
        self.token = 0              # changes whenever older results become useless
        self.failures = {}
        self.zone = None
        self._frozen_state = None
        self._kept = None           # a result that arrived while frozen

    # --- Commands from the team -------------------------------------------------

    def start(self):
        """Start, or start again after a Retry. Return whether it was accepted."""
        if self.state is not S.WAIT_FOR_START:
            return False
        self.failures.clear()
        return self._handle(E.START)

    def freeze(self):
        """Pause everything (11.4)."""
        if self.state not in CAN_FREEZE:
            return False
        self.robot.stop()
        self._frozen_state, self._kept = self.state, None
        self._change(E.FREEZE, S.FROZEN)
        return True

    def resume(self):
        """Go on with what was frozen."""
        if self.state is not S.FROZEN:
            return False
        kept, self._kept = self._kept, None
        self._change(E.RESUME, self._frozen_state)
        if kept:
            self._handle(*kept)
        else:
            self._enter()
        return True

    def retry(self, zone):
        """Stop and go back to a Retry Zone. Raise RuleViolation if not allowed."""
        if self.state not in CAN_RETRY:
            raise RuleViolation('There is nothing to retry before the start')
        if self.state is S.FROZEN and self._frozen_state not in CAN_RETRY:
            raise RuleViolation('There is nothing to retry before the start')
        self.rules.retry(zone)
        self.robot.stop()
        self.zone = zone
        self._change(E.RETRY, S.RETRY, zone)
        self._enter()

    # --- Results from the robot -------------------------------------------------

    def report(self, event, token, detail=''):
        """Take the result of work that was started with a token."""
        # What the gripper did is true even if nobody waits for it any more.
        if event is E.PICKED:
            self.rules.take(detail)
        elif event is E.PLACED:
            self.rules.place(detail, self.spot)
        if token != self.token:
            return False
        if self.state is S.FROZEN:
            # A failure may come from stopping; that work is simply done again.
            if event is not E.FAILED:
                self._kept = (event, detail)
            return True
        return self._handle(event, detail)

    # --- Inside -----------------------------------------------------------------

    def _handle(self, event, detail=''):
        if event is E.CONFIRMED:
            self.rules.verify()
            self.failures.clear()
        elif event is E.FAILED:
            self.failures[self.state] = self.failures.get(self.state, 0) + 1
            if self.state is S.VERIFY:
                self.rules.lost()
        for step in TRANSITIONS:
            if (step.source is self.state and step.event is event and
                    (not step.guard or GUARDS[step.guard](self))):
                self._change(event, step.target, detail)
                self._enter()
                return True
        return False

    def _change(self, event, target, detail=''):
        old, self.state = self.state, target
        self.on_change(old, event, target, detail)

    def _enter(self):
        self.token += 1
        robot, wanted = self.robot, self.rules.next_kind(self.spot)
        if self.state in (S.GO_TO_TRANSFER, S.GO_TO_SPOT, S.BACK_OFF):
            robot.go_to(self.state)
        elif self.state is S.DETECT_BLOCK:
            robot.look_for(wanted)
        elif self.state is S.PICK:
            self._if_allowed(lambda: self.rules.check_take(wanted),
                             lambda: robot.pick(wanted))
        elif self.state is S.ALIGN:
            robot.align()
        elif self.state is S.PLACE:
            kind = self.rules.held[0]
            self._if_allowed(lambda: self.rules.check_place(kind, self.spot),
                             lambda: robot.place(kind))
        elif self.state is S.VERIFY:
            robot.verify(self.rules.towers[self.spot].blocks[-1])
        elif self.state is S.RETRY:
            robot.send_to(self.zone)
        elif self.state in (S.DONE, S.STOPPED):
            robot.stop()

    def _if_allowed(self, check, action):
        try:
            check()
        except RuleViolation as error:
            self.failures[self.state] = MAX_TRIES     # trying again would not help
            self._handle(E.FAILED, str(error))
        else:
            action()
