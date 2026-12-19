"""Turn sticks, keys and gamepad into a velocity command. No ROS or Qt here."""

from dataclasses import dataclass
import math

DEADBAND = 0.12


@dataclass(frozen=True)
class SpeedMode:
    """Top speeds of one mode."""

    name: str
    move: float  # m/s
    turn: float  # rad/s


SPEED_MODES = (
    SpeedMode('Slow', 0.3, 0.7),
    SpeedMode('Normal', 0.8, 1.5),
    SpeedMode('Fast', 1.5, 2.5),
)


@dataclass(frozen=True)
class Sticks:
    """Stick positions from -1 to 1: right, up, and turn (positive = left)."""

    right: float = 0.0
    up: float = 0.0
    turn: float = 0.0

    @property
    def idle(self):
        """Whether nothing is being pushed."""
        return self.right == self.up == self.turn == 0.0


def shape(value):
    """Ignore tiny movements and make small ones gentler."""
    size = min(abs(value), 1.0)
    if size < DEADBAND:
        return 0.0
    size = (size - DEADBAND) / (1 - DEADBAND)
    return math.copysign(0.4 * size + 0.6 * size ** 3, value)


def shape_stick(right, up, turn):
    """Shape analogue input; the direction of movement is kept."""
    length = math.hypot(right, up)
    scale = shape(length) / length if length else 0.0
    return Sticks(right * scale, up * scale, shape(turn))


def from_keys(actions):
    """Combine held keys, given as a set of action names."""
    def axis(plus, minus):
        return float(plus in actions) - float(minus in actions)

    right, up = axis('right', 'left'), axis('up', 'down')
    length = max(math.hypot(right, up), 1.0)
    return Sticks(right / length, up / length,
                  axis('turn_left', 'turn_right'))


def combine(*sources):
    """Use the strongest source for moving, and the strongest for turning."""
    move = max(sources, key=lambda s: math.hypot(s.right, s.up))
    turn = max(sources, key=lambda s: abs(s.turn))
    return Sticks(move.right, move.up, turn.turn)


def to_velocity(sticks, mode, heading=None):
    """
    Return forward speed, leftward speed and turn rate for the robot.

    With a heading, stick directions are those of the map: up is +y of the
    field, whichever way the robot faces. Without one, up is the robot's front.
    """
    forward, left = sticks.up * mode.move, -sticks.right * mode.move
    if heading is not None:
        # The map's up is +y, which is 90 degrees from the field's x axis.
        angle = math.pi / 2 - heading
        forward, left = (
            forward * math.cos(angle) - left * math.sin(angle),
            forward * math.sin(angle) + left * math.cos(angle))
    return forward, left, sticks.turn * mode.turn
