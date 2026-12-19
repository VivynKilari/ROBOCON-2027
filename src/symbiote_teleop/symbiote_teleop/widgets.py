"""Drawn parts of the controller window: sticks and the field map."""

from collections import deque
import math

from python_qt_binding.QtCore import QPointF, QRectF, QSize, Qt, Signal
from python_qt_binding.QtGui import QColor, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import QSizePolicy, QWidget

PANEL, LINE, TEXT, MUTED = '#1b2230', '#34405a', '#edf1f8', '#93a0b8'
ACCENT = '#ffc233'

# Field layout in metres, from scripts/generate_world.py in symbiote_gazebo:
# x from, x to, y from, y to, colour. Later ones are drawn on top.
FIELD = 5.5
AREAS = [
    (-5.5, 0, -5.5, 5.5, '#4a2c34'), (0, 5.5, -5.5, 5.5, '#263a58'),
    (-5.5, -3.5, 4.5, 5.5, '#5b353f'), (3.5, 5.5, 4.5, 5.5, '#2f486d'),
    (-0.6, 0.6, -4.85, -3.65, '#8a8468'), (-0.5, 0.5, 3.75, 4.75, '#8a8468'),
    (-3, 0, -3, 3, '#77404a'), (0, 3, -3, 3, '#37598a'),
    (-1.5, 1.5, -1.5, 1.5, '#8d93a0'),
]
START_ZONES = [
    (s * x - 0.35, s * x + 0.35, -5.5, -4.8, colour)
    for s, colour in ((-1, '#d8434f'), (1, '#4a7df0')) for x in (5.15, 4.35)]
PILLARS = [(0, 0), (0, 4.25)]
BEAMS = {'front': 0.0, 'left': math.pi / 2, 'right': -math.pi / 2}
HALF_ROBOT = 0.35


class Stick(QWidget):
    """An on-screen joystick that springs back when released."""

    moved = Signal()

    def __init__(self, name, horizontal=False):
        """Create a round stick, or a slot that only moves sideways."""
        super().__init__()
        self.x = self.y = 0.0
        self._shown = (0.0, 0.0)
        self._horizontal = horizontal
        self.held = False
        self.setAccessibleName(name)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setSizePolicy(QSizePolicy.Policy.Expanding,
                           QSizePolicy.Policy.Expanding)
        self.setMinimumSize(170, 170)

    def sizeHint(self):  # noqa: N802
        """Preferred size."""
        return QSize(210, 210)

    def show_position(self, x, y):
        """Show input that comes from the keyboard or a gamepad."""
        if not self.held and (x, y) != self._shown:
            self._shown = (x, y)
            self.update()

    def release(self):
        """Let go of the stick."""
        self.held = False
        self.x = self.y = 0.0
        self._shown = (0.0, 0.0)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.update()
        self.moved.emit()

    def _reach(self):
        return min(self.width(), self.height()) * 0.31

    def _follow(self, event):
        offset = event.position() - QPointF(self.width() / 2, self.height() / 2)
        x = offset.x() / self._reach()
        y = 0.0 if self._horizontal else -offset.y() / self._reach()
        length = max(math.hypot(x, y), 1.0)
        self.x, self.y = x / length, y / length
        self._shown = (self.x, self.y)
        self.update()
        self.moved.emit()

    def mousePressEvent(self, event):  # noqa: N802
        """Grab the stick."""
        if event.button() == Qt.MouseButton.LeftButton:
            self.held = True
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
            self._follow(event)

    def mouseMoveEvent(self, event):  # noqa: N802
        """Move the stick."""
        if self.held:
            self._follow(event)

    def mouseReleaseEvent(self, event):  # noqa: N802
        """Let the stick spring back."""
        if event.button() == Qt.MouseButton.LeftButton:
            self.release()

    def paintEvent(self, _event):  # noqa: N802
        """Draw the stick."""
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        centre = QPointF(self.width() / 2, self.height() / 2)
        reach, knob = self._reach(), self._reach() * 0.48
        active = self._shown != (0.0, 0.0)
        p.setPen(QPen(QColor(ACCENT if active else LINE), 2))
        p.setBrush(QColor('#121826'))
        if self._horizontal:
            slot = QRectF(centre.x() - reach - knob, centre.y() - knob * 1.15,
                          2 * (reach + knob), knob * 2.3)
            p.drawRoundedRect(slot, knob * 1.15, knob * 1.15)
        else:
            p.drawEllipse(centre, reach + knob, reach + knob)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(MUTED))
        for angle in ((0, 180) if self._horizontal else (0, 90, 180, 270)):
            p.save()
            p.translate(centre)
            p.rotate(angle)
            tip = reach + knob * 0.75
            p.drawPolygon(QPolygonF([
                QPointF(tip, 0), QPointF(tip - 8, -6), QPointF(tip - 8, 6)]))
            p.restore()
        p.setBrush(QColor(ACCENT if active else '#56637e'))
        x, y = self._shown
        p.drawEllipse(centre + QPointF(x * reach, -y * reach), knob, knob)


class FieldMap(QWidget):
    """The field from above, with the robot, its trail and range beams."""

    def __init__(self):
        """Create an empty map."""
        super().__init__()
        self._pose = None
        self._ranges = {}
        self._trail = deque(maxlen=400)
        self.setMinimumSize(340, 340)
        self.setSizePolicy(QSizePolicy.Policy.Expanding,
                           QSizePolicy.Policy.Expanding)
        self.setAccessibleName('Map of the field')

    def show_robot(self, pose, ranges):
        """Update the robot's position."""
        self._pose, self._ranges = pose, ranges
        if pose and (not self._trail or
                     math.dist(self._trail[-1], pose[:2]) > 0.05):
            self._trail.append(pose[:2])
        self.update()

    def clear_trail(self):
        """Forget where the robot has been."""
        self._trail.clear()

    def paintEvent(self, _event):  # noqa: N802
        """Draw the map."""
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        scale = min(self.width(), self.height()) / (2 * FIELD + 0.3)
        p.translate(self.width() / 2, self.height() / 2)
        p.scale(scale, -scale)  # metres, y upwards
        p.setPen(Qt.PenStyle.NoPen)

        def area(x0, x1, y0, y1, colour):
            p.setBrush(QColor(colour))
            p.drawRect(QRectF(x0, y0, x1 - x0, y1 - y0))

        for item in AREAS + START_ZONES:
            area(*item)
        for side in (-1, 1):
            self._draw_access(p, area, side)
        p.setBrush(QColor(ACCENT))
        for pillar in PILLARS:
            p.drawEllipse(QPointF(*pillar), 0.135, 0.135)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(QColor(MUTED), 0.06))
        p.drawRect(QRectF(-FIELD, -FIELD, 2 * FIELD, 2 * FIELD))

        if len(self._trail) > 1:
            p.setPen(QPen(QColor(255, 194, 51, 120), 0.05))
            p.drawPolyline(QPolygonF([QPointF(*xy) for xy in self._trail]))
        if self._pose:
            self._draw_robot(p)

    @staticmethod
    def _draw_access(p, area, side):
        """Draw the ramp, Transfer Area and stairs of one team."""
        x0, x1 = sorted((side * 3, side * 4))
        steps = 14
        for i in range(steps):  # lighter = higher
            y = 2.7 - 3.5 * i / steps
            area(x0, x1, y - 3.5 / steps, y,
                 QColor.fromHsv(35, 60, 80 + 100 * i // steps))
        area(x0, x1, -1.8, -0.8, QColor.fromHsv(35, 60, 190))
        for i in range(3):
            area(x0, x1, -2.1 - 0.3 * i, -1.8 - 0.3 * i,
                 QColor.fromHsv(35, 60, 165 - 30 * i))

    def _draw_robot(self, p):
        x, y, heading = self._pose
        p.translate(x, y)
        p.rotate(math.degrees(heading))
        for side, angle in BEAMS.items():
            distance = self._ranges.get(side)
            if distance is None:
                continue
            ray = QPointF(math.cos(angle), math.sin(angle))
            end = ray * (HALF_ROBOT + distance)
            p.setPen(QPen(QColor(120, 235, 190, 170), 0.04))
            p.drawLine(ray * HALF_ROBOT, end)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor('#78ebbe'))
            p.drawEllipse(end, 0.08, 0.08)
        p.setPen(QPen(QColor('#10141d'), 0.05))
        p.setBrush(QColor(TEXT))
        p.drawRoundedRect(QRectF(-HALF_ROBOT, -HALF_ROBOT, 0.7, 0.7), 0.1, 0.1)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor('#d8434f'))
        p.drawPolygon(QPolygonF([
            QPointF(0.28, 0), QPointF(-0.16, 0.2), QPointF(-0.16, -0.2)]))
