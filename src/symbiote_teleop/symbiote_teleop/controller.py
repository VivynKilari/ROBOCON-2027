"""Controller window: drive the Builder Robot by mouse, keyboard or gamepad."""

import signal
import sys
import time

from python_qt_binding.QtCore import QEvent, Qt, QTimer
from python_qt_binding.QtGui import QImage, QPixmap
from python_qt_binding.QtWidgets import QApplication, QButtonGroup, QFrame
from python_qt_binding.QtWidgets import QGridLayout, QHBoxLayout, QLabel
from python_qt_binding.QtWidgets import QPushButton, QVBoxLayout, QWidget
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from symbiote_teleop import driving
from symbiote_teleop.link import RobotLink, SIDES
from symbiote_teleop.widgets import ACCENT, FieldMap, LINE, MUTED, PANEL
from symbiote_teleop.widgets import Stick, TEXT

KEYS = {
    Qt.Key.Key_W: 'up', Qt.Key.Key_Up: 'up',
    Qt.Key.Key_S: 'down', Qt.Key.Key_Down: 'down',
    Qt.Key.Key_A: 'left', Qt.Key.Key_Left: 'left',
    Qt.Key.Key_D: 'right', Qt.Key.Key_Right: 'right',
    Qt.Key.Key_Q: 'turn_left', Qt.Key.Key_E: 'turn_right',
}
SPEED_KEYS = (Qt.Key.Key_1, Qt.Key.Key_2, Qt.Key.Key_3)

# Numbering of joy's game_controller_node, the same for every gamepad.
# Its axes are positive to the left and up.
PAD_LEFT_X, PAD_LEFT_Y, PAD_RIGHT_X = 0, 1, 2
PAD_B, PAD_BACK, PAD_SLOWER, PAD_FASTER = 1, 4, 9, 10

# What the robot does by itself: command, button, key, gamepad button, help.
SKILLS = (
    ('grab', 'Grab (G)', Qt.Key.Key_G, 0,
     'Take what lies in the Transfer Area. Gamepad: A'),
    ('place', 'Place (P)', Qt.Key.Key_P, 2,
     'Put it on the nearest spot, tower or pillar. Gamepad: X'),
    ('flip', 'Flip (F)', Qt.Key.Key_F, 3,
     'Turn the Sky Block of a tower close by to red. Gamepad: Y'),
    ('climb', 'Climb (C)', Qt.Key.Key_C, 6,
     'Go up to Level 2, or back down. Gamepad: Start'),
)
DELIVERIES = (
    ('deliver pair', 'Earth pair', 'Two stacked Earth Blocks'),
    ('deliver sky', 'Sky Block', 'One Sky Block'),
    ('deliver mustika', 'Mustika', 'Straight into the clamp'),
)

STYLE = f"""
QWidget {{ background: #10141d; color: {TEXT}; font-size: 14px; }}
QFrame#panel {{ background: {PANEL}; border-radius: 12px; }}
QFrame#panel QLabel, QFrame#panel QWidget {{ background: transparent; }}
QLabel#caption {{ color: {MUTED}; font-size: 12px; }}
QLabel#value {{ font-size: 22px; font-weight: 600; }}
QLabel#status {{ padding: 8px 14px; border-radius: 8px; font-weight: 600; }}
QFrame#panel QPushButton, QPushButton {{
  background: #28324a; border: 2px solid {LINE}; border-radius: 8px;
  padding: 9px 12px; font-weight: 600; }}
QFrame#panel QPushButton:hover, QPushButton:hover {{ background: #33405f; }}
QFrame#panel QPushButton:disabled {{ color: {MUTED}; background: {PANEL}; }}
QFrame#panel QPushButton:checked {{
  background: {ACCENT}; color: #10141d; border-color: {ACCENT}; }}
QFrame#panel QPushButton#stop {{
  background: #d8323f; border-color: #f0606b; font-size: 22px; padding: 18px; }}
QFrame#panel QPushButton#stop:pressed {{ background: #a31f2a; }}
"""
GOOD, WARN, BAD = ('background: #1d4a3a;', 'background: #6b4d0c;',
                   'background: #7d2029;')


def panel(layout):
    """Wrap a layout in a rounded panel."""
    frame = QFrame(objectName='panel')
    layout.setContentsMargins(14, 12, 14, 12)
    frame.setLayout(layout)
    return frame


def caption(text):
    """Create a small grey label."""
    return QLabel(text, objectName='caption')


class ControllerWindow(QWidget):
    """The controller."""

    def __init__(self, link):
        """Build the window around a RobotLink."""
        super().__init__()
        self.link = link
        self.mode = 1
        self.map_directions = True
        self._keys = set()
        self._pad_blocked = False  # after STOP, until the gamepad is released
        self._idle_sends = 0
        self._return_at = None     # when to move the braking robot to the start
        self._note = ('', 0.0)
        self._pad_buttons = ()
        self._build()
        link.on_restart = self.map.clear_trail
        link.on_image = self._show_image
        link.on_skill = self._skill_changed

        self._timer = QTimer(self, interval=50)
        self._timer.timeout.connect(self.tick)
        self._timer.start()

    # --- Layout -------------------------------------------------------------

    def _build(self):
        self.setWindowTitle('Builder Robot controller')
        self.setStyleSheet(STYLE)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.status = QLabel(objectName='status')
        self.resume_button = self._button('Resume', self.link.resume)

        top = QHBoxLayout()
        top.addWidget(self.status, 1)
        top.addWidget(self.resume_button)

        self.map = FieldMap()
        map_box = QVBoxLayout()
        map_box.addWidget(self.map)

        middle = QHBoxLayout()
        middle.setSpacing(12)
        middle.addWidget(panel(map_box), 3)
        middle.addLayout(self._build_side(), 2)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(12)
        layout.addLayout(top)
        layout.addLayout(middle, 3)
        layout.addWidget(self._build_skills())
        layout.addWidget(self._build_controls(), 2)
        self.resize(960, 880)

    def _button(self, text, action, checkable=False, tip=''):
        button = QPushButton(text, checkable=checkable)
        # Otherwise Space and the arrow keys would press buttons, not drive.
        button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        button.setToolTip(tip)
        button.clicked.connect(lambda *_: action())
        return button

    def _build_side(self):
        self.values = {}
        grid = QGridLayout()
        for i, (key, name) in enumerate((
                ('speed', 'Speed, m/s'), ('rate', 'Simulation speed'),
                *((side, f'{side.capitalize()}, m') for side in SIDES))):
            row, column = (0, i * 3) if i < 2 else (2, (i - 2) * 2)
            span = 3 if i < 2 else 2
            self.values[key] = QLabel('–', objectName='value')
            grid.addWidget(caption(name), row, column, 1, span)
            grid.addWidget(self.values[key], row + 1, column, 1, span)

        self.camera = QLabel('Camera is off')
        self.camera.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.camera.setMinimumSize(240, 136)
        self.camera_button = self._button(
            'Show camera', self._toggle_camera, checkable=True,
            tip='Slows the simulation down a little')
        camera = QVBoxLayout()
        camera.addWidget(self.camera, 1)
        camera.addWidget(self.camera_button)

        resets = QHBoxLayout()
        resets.addWidget(self._button(
            'Robot to start (R)', self.robot_to_start,
            tip='Moves only the robot. Also helps when it is stuck.'))
        resets.addWidget(self._button(
            'Reset match', self.reset_match,
            tip='Puts the robot and all blocks back'))

        side = QVBoxLayout()
        side.setSpacing(12)
        side.addWidget(panel(grid))
        side.addWidget(panel(camera), 1)
        side.addWidget(panel(resets))
        return side

    def _build_skills(self):
        row = QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(caption('Robot does it'))
        self.skill_buttons = []
        for command, text, _, _, tip in SKILLS:
            button = self._button(
                text, lambda command=command: self.run_skill(command), tip=tip)
            self.skill_buttons.append(button)
            row.addWidget(button, 1)
        row.addSpacing(12)
        row.addWidget(caption('Bring from the TR'))
        for command, text, tip in DELIVERIES:
            button = self._button(
                text, lambda command=command: self.run_skill(command), tip=tip)
            self.skill_buttons.append(button)
            row.addWidget(button, 1)
        return panel(row)

    def _build_controls(self):
        self.move_stick = Stick('Move')
        self.turn_stick = Stick('Turn', horizontal=True)

        def labelled(stick, text):
            box = QVBoxLayout()
            box.addWidget(stick, 1)
            label = caption(text)
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            box.addWidget(label)
            return box

        def choice(options, selected, action):
            row, group = QHBoxLayout(), QButtonGroup(self)
            for i, (text, tip) in enumerate(options):
                button = self._button(
                    text, lambda i=i: action(i), checkable=True, tip=tip)
                button.setChecked(i == selected)
                group.addButton(button, i)
                row.addWidget(button)
            return row, group

        speeds, self.speed_group = choice(
            [(m.name, f'Up to {m.move} m/s. Key {i + 1}')
             for i, m in enumerate(driving.SPEED_MODES)],
            self.mode, self.set_mode)
        directions, self.direction_group = choice(
            [('Map', 'Up is always up on the map'),
             ('Robot', "Up is the robot's front")],
            0, lambda i: self.set_map_directions(i == 0))

        centre = QVBoxLayout()
        stop = self._button('STOP', self.stop)
        stop.setObjectName('stop')
        centre.addWidget(stop)
        centre.addWidget(caption('Speed (1, 2, 3)'))
        centre.addLayout(speeds)
        centre.addWidget(caption('Up on the stick means up on the'))
        centre.addLayout(directions)

        row = QHBoxLayout()
        row.setSpacing(16)
        row.addLayout(labelled(self.move_stick, 'Move: W A S D or arrows'), 3)
        row.addLayout(centre, 3)
        row.addLayout(labelled(self.turn_stick, 'Turn: Q and E'), 3)
        return panel(row)

    # --- Actions ------------------------------------------------------------

    def set_mode(self, index):
        """Choose a speed mode."""
        self.mode = max(0, min(index, len(driving.SPEED_MODES) - 1))
        self.speed_group.button(self.mode).setChecked(True)

    def set_map_directions(self, on):
        """Choose whether stick directions are those of the map."""
        self.map_directions = on

    def stop(self):
        """Brake. Whatever is held now must be pressed again to count."""
        self._pad_blocked = True
        self._idle_sends = 0
        self._release()
        self.link.run_skill('cancel')

    def run_skill(self, command):
        """Let the robot do something by itself."""
        if self.link.busy:
            return
        if not self.link.run_skill(command):
            self._say('The skills program is not running')

    def _skill_changed(self, state, text):
        if state == 'failed':
            self._say(text, 5)

    def robot_to_start(self):
        """Brake and fold up, then put the robot back in its start zone."""
        self.stop()
        self.link.run_skill('reset')
        self._return_at = time.monotonic() + 4

    def reset_match(self):
        """Put everything back."""
        self.stop()
        self._return_at = None
        self.link.run_skill('reset')
        if not self.link.reset_match():
            self._say('The simulation is not answering')

    def _release(self):
        self._keys.clear()
        self.move_stick.release()
        self.turn_stick.release()

    def _say(self, text, seconds=3):
        self._note = (text, time.monotonic() + seconds)

    def _toggle_camera(self):
        on = self.camera_button.isChecked()
        self.link.show_camera(on)
        self.camera_button.setText('Hide camera' if on else 'Show camera')
        self.camera.setPixmap(QPixmap())
        self.camera.setText('Waiting for the camera' if on else 'Camera is off')

    def _show_image(self, msg):
        if not self.camera_button.isChecked() or msg.encoding != 'rgb8':
            return
        image = QImage(bytes(msg.data), msg.width, msg.height, msg.step,
                       QImage.Format.Format_RGB888)
        self.camera.setPixmap(QPixmap.fromImage(image.scaled(
            self.camera.size(), Qt.AspectRatioMode.KeepAspectRatio)))

    # --- Input --------------------------------------------------------------

    def keyPressEvent(self, event):  # noqa: N802
        """Start driving, or run a shortcut."""
        if event.isAutoRepeat():
            return
        key = event.key()
        if key in KEYS:
            self._keys.add(key)
        elif key == Qt.Key.Key_Space:
            self.stop()
        elif key == Qt.Key.Key_R:
            self.robot_to_start()
        elif key in SPEED_KEYS:
            self.set_mode(SPEED_KEYS.index(key))
        elif key in (skill[2] for skill in SKILLS):
            self.run_skill(next(s[0] for s in SKILLS if s[2] == key))
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):  # noqa: N802
        """Stop driving in that direction."""
        if not event.isAutoRepeat():
            self._keys.discard(event.key())

    def changeEvent(self, event):  # noqa: N802
        """Let go of everything when another window takes over the keyboard."""
        if (event.type() == QEvent.Type.ActivationChange and
                not self.isActiveWindow()):
            self._release()
        super().changeEvent(event)

    def _read_gamepad(self):
        pad = self.link.gamepad
        if pad is None or len(pad.axes) <= PAD_RIGHT_X:
            return driving.Sticks()
        pressed = {i for i, (now, before) in enumerate(
            zip(pad.buttons, self._pad_buttons)) if now and not before}
        self._pad_buttons = tuple(pad.buttons)
        if PAD_B in pressed:
            self.stop()
        if PAD_BACK in pressed:
            self.robot_to_start()
        if PAD_SLOWER in pressed:
            self.set_mode(self.mode - 1)
        if PAD_FASTER in pressed:
            self.set_mode(self.mode + 1)
        for command, _, _, button, _ in SKILLS:
            if button in pressed:
                self.run_skill(command)
        sticks = driving.shape_stick(
            -pad.axes[PAD_LEFT_X], pad.axes[PAD_LEFT_Y], pad.axes[PAD_RIGHT_X])
        self._pad_blocked = self._pad_blocked and not sticks.idle
        return driving.Sticks() if self._pad_blocked else sticks

    # --- Every 50 ms --------------------------------------------------------

    def tick(self):
        """Read the input, command the robot and update the window."""
        keys = driving.from_keys({KEYS[key] for key in self._keys})
        sticks = driving.combine(
            driving.shape_stick(
                self.move_stick.x, self.move_stick.y, -self.turn_stick.x),
            keys, self._read_gamepad())
        if self._return_at is not None:
            sticks = driving.Sticks()
            # With its legs out, the robot would be put into the floor.
            ready = self.link.speed < 0.02 and not self.link.legs_out
            if ready or time.monotonic() > self._return_at:
                self._return_at = None
                self.map.clear_trail()
                if not self.link.robot_to_start():
                    self._say('The simulation is not answering')
        self.move_stick.show_position(sticks.right, sticks.up)
        self.turn_stick.show_position(-sticks.turn, 0.0)
        self._drive(sticks)
        self._refresh()

    def _drive(self, sticks):
        if self.link.busy:
            # Taking the sticks takes over from the robot.
            if not sticks.idle:
                self.link.run_skill('cancel')
            self._idle_sends = 11
            return
        # When idle, send a few stops and then leave cmd_vel to other programs.
        self._idle_sends = self._idle_sends + 1 if sticks.idle else 0
        if self._idle_sends > 10:
            return
        heading = None
        if self.map_directions and self.link.pose:
            heading = self.link.pose[2]
        self.link.send(*driving.to_velocity(
            sticks, driving.SPEED_MODES[self.mode], heading))

    def _refresh(self):
        link = self.link
        live, paused = link.live, link.paused
        self.resume_button.setVisible(paused and link.pose is not None)
        if time.monotonic() < self._note[1]:
            text, colour = self._note[0], BAD
        elif paused and link.pose is not None:
            text, colour = 'The simulation is paused', WARN
        elif not live:
            text, colour = 'Waiting for the simulation', WARN
        elif link.busy:
            text, colour = f'Doing: {link.skill[1]}. Move a stick to take over', WARN
        elif link.tipped:
            text, colour = 'The robot fell over. Press R to put it back', BAD
        else:
            pad = 'gamepad connected' if link.gamepad else 'no gamepad'
            text, colour = f'Ready to drive, {pad}', GOOD
        if text != self.status.text():
            self.status.setText(text)
            self.status.setStyleSheet(colour)

        for button in self.skill_buttons:
            button.setEnabled(live and not link.busy)

        def value(key, text):
            self.values[key].setText(text if live else '–')

        value('speed', f'{link.speed:.2f}')
        value('rate', f'{link.sim_rate:.0%}' if link.sim_rate else '–')
        for side in SIDES:
            distance = link.ranges.get(side)
            value(side, f'{distance:.2f}' if distance is not None else '–')
        self.map.show_robot(link.pose, link.ranges if live else {})


def main(args=None):
    """Run the controller until its window is closed."""
    rclpy.init(args=args)
    app = QApplication(sys.argv[:1])
    link = RobotLink()
    executor = SingleThreadedExecutor()
    executor.add_node(link)
    window = ControllerWindow(link)
    window.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    def receive():
        try:
            # A fixed number, enough for every topic: looping until a time limit
            # would keep the processor busy with nothing to do.
            for _ in range(10):
                if rclpy.ok():
                    executor.spin_once(timeout_sec=0.0)
            if not rclpy.ok():
                app.quit()
        except ExternalShutdownException:
            app.quit()

    timer = QTimer(interval=20)
    timer.timeout.connect(receive)
    timer.start()
    app.exec()
    timer.stop()
    if rclpy.ok():
        link.send(0.0, 0.0, 0.0)
    executor.shutdown()
    link.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
