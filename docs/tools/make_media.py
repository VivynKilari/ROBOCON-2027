#!/usr/bin/env python3
"""
Film the pictures and videos of the README in the simulator.

Build and source the workspace, then run: python3 docs/tools/make_media.py
Name scenes to film only those: orbit, drive, tower, enshrine, collision, reset,
stills, robot_view.

Everything is real: the arena, the robot's drive plugin and the controller window.
Only the hand on the sticks is scripted. The simulation is stepped one video frame
at a time, so the videos are smooth on any computer.
"""

import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ElementTree

os.environ['GZ_PARTITION'] = f'media_{os.getpid()}'
os.environ['QT_QPA_PLATFORM'] = 'offscreen'

from ament_index_python.packages import get_package_share_directory  # noqa: E402
import cv2  # noqa: E402
import gz.math  # noqa: E402
from gz.msgs.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs.image_pb2 import Image as GzImage  # noqa: E402
from gz.msgs.laserscan_pb2 import LaserScan  # noqa: E402
from gz.msgs.twist_pb2 import Twist  # noqa: E402
from gz.msgs.world_control_pb2 import WorldControl  # noqa: E402
from gz.sim import Link, Model, TestFixture, World, world_entity  # noqa: E402
from gz.transport import Node  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from python_qt_binding.QtGui import QImage  # noqa: E402
from python_qt_binding.QtWidgets import QApplication  # noqa: E402
from symbiote_behavior.skills import Skills  # noqa: E402
from symbiote_gazebo.headless import HeadlessRobot, STEP  # noqa: E402
from symbiote_gazebo.robot_world import world_with_robot  # noqa: E402
from symbiote_teleop.controller import ControllerWindow  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
MEDIA = REPO / 'docs' / 'media'
START = (-4.35, -5.15, math.pi / 2)
OLD_ROBOT = 'aba40c8'   # last commit with the VelocityControl drive
FPS = 15
SIZE = (1280, 720)
FONT = '/usr/share/fonts/truetype/ubuntu/Ubuntu[wdth,wght].ttf'

CAMERA = """
<model name="film_camera"><pose>{pose}</pose><link name="link"><gravity>false</gravity>
  <inertial><mass>1</mass></inertial>
  <sensor name="film" type="camera"><topic>film</topic><always_on>1</always_on>
    <update_rate>{fps}</update_rate>
    <camera><horizontal_fov>{fov}</horizontal_fov>
      <image><width>{w}</width><height>{h}</height><anti_aliasing>8</anti_aliasing></image>
      <clip><near>0.05</near><far>60</far></clip></camera>
  </sensor></link></model>
"""


def urdf_now():
    """Return the current robot."""
    share = Path(get_package_share_directory('symbiote_description'))
    return subprocess.run(['xacro', str(share / 'urdf' / 'br.urdf.xacro')],
                          capture_output=True, text=True, check=True).stdout


def urdf_old():
    """Return the robot as it was before the drive was replaced."""
    with tempfile.TemporaryDirectory() as folder:
        files = {}
        for name in ('urdf/br.urdf.xacro', 'config/br_params.yaml'):
            text = subprocess.run(
                ['git', 'show', f'{OLD_ROBOT}:src/symbiote_description/{name}'],
                cwd=REPO, capture_output=True, text=True, check=True).stdout
            files[name] = Path(folder) / Path(name).name
            files[name].write_text(text)
        return subprocess.run(
            ['xacro', str(files['urdf/br.urdf.xacro']),
             f'params:={files["config/br_params.yaml"]}'],
            capture_output=True, text=True, check=True).stdout


class Film:
    """The arena with a film camera. Runs one video frame at a time."""

    def __init__(self, urdf=None, start=START, fov=1.0,
                 eye=(-8, -8, 5), look=(0, 0, 0)):
        """Load the arena, the robot and a camera at eye, pointing at look."""
        self.eye, self.look = eye, look
        share = Path(get_package_share_directory('symbiote_gazebo'))
        x, y, yaw = start
        tree = ElementTree.fromstring(world_with_robot(
            share / 'worlds' / 'robocon2027.sdf', urdf or urdf_now(), 'br',
            (x, y, 0, 0, 0, yaw)))
        tree.find('world').append(ElementTree.fromstring(
            CAMERA.format(
                pose=' '.join(map(str, self._camera_pose())), fps=FPS, fov=fov, w=SIZE[0], h=SIZE[1])))
        self._file = tempfile.NamedTemporaryFile('w', suffix='.sdf')
        self._file.write(ElementTree.tostring(tree, encoding='unicode'))
        self._file.flush()

        self.pose = (x, y, yaw)
        self.position = (x, y, 0.0)
        self.speed = 0.0
        self.ranges, self.images = {}, {}
        self._news = threading.Condition()
        self.fixture = TestFixture(self._file.name)
        self.fixture.on_pre_update(self._move_camera)
        self.fixture.on_post_update(self._record)
        self.fixture.finalize()
        self.node = Node()
        self._command = self.node.advertise('/br/cmd_vel', Twist)
        for topic in ('film', 'br/camera/image', 'br/camera/depth_image'):
            self.node.subscribe(
                GzImage, '/' + topic, lambda msg, t=topic: self._image(t, msg))
        for side in ('front', 'left', 'right'):
            self.node.subscribe(
                LaserScan, f'/br/range_{side}',
                lambda msg, s=side: self._range(s, msg))
        for _ in range(4):
            self.frame()

    def _camera_pose(self):
        dx, dy, dz = (b - a for a, b in zip(self.eye, self.look))
        return (*self.eye, 0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx))

    def _move_camera(self, _info, ecm):
        Model(World(world_entity(ecm)).model_by_name(
            ecm, 'film_camera')).set_world_pose_cmd(
                ecm, gz.math.Pose3d(*self._camera_pose()))

    def _record(self, info, ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, 'br'))
        pose = Link(model.link_by_name(ecm, 'base_link')).world_pose(ecm)
        if pose is not None:
            self._now = (pose.x(), pose.y(), pose.z(), pose.yaw())

    def _image(self, topic, msg):
        if topic.endswith('depth_image'):
            data = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        else:
            data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        with self._news:
            self.images[topic] = data.copy()
            self._count = getattr(self, '_count', 0) + (topic == 'film')
            self._news.notify_all()

    def _range(self, side, msg):
        value = msg.ranges[0]
        self.ranges[side] = value if msg.range_min <= value <= msg.range_max else None

    def send(self, forward, left, turn):
        """Send a velocity command to the robot."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = forward, left, turn
        self._command.publish(msg)

    def frame(self):
        """Run 1/FPS seconds and return the film camera's picture."""
        before = self.position
        count = getattr(self, '_count', 0)
        time.sleep(0.004)  # lets a command arrive before the step
        self.fixture.server().run(True, round(1 / FPS / STEP), False)
        with self._news:
            self._news.wait_for(
                lambda: getattr(self, '_count', 0) > count, timeout=3)
        x, y, z, yaw = self._now
        self.position, self.pose = (x, y, z), (x, y, yaw)
        self.speed = math.dist(before, self.position) * FPS
        return self.images.get('film')

    def reset(self):
        """Press Gazebo's reset button."""
        request = WorldControl()
        request.reset.all = True
        threading.Thread(target=self.node.request, args=(
            '/world/robocon2027/control', request, WorldControl, Boolean, 3000),
            daemon=True).start()
        time.sleep(0.3)


class FilmedLink:
    """Connects the real controller window to the film's simulation."""

    live, paused, tipped, gamepad, sim_rate = True, False, False, None, 1.0
    busy, legs_out = False, False

    def __init__(self, film):
        """Wrap a Film."""
        self.film = film

    pose = property(lambda self: self.film.pose)
    speed = property(lambda self: self.film.speed)
    ranges = property(lambda self: self.film.ranges)

    def send(self, *velocity):
        """Pass the window's command on."""
        self.film.send(*velocity)

    def resume(self):
        """Not used while filming."""

    def run_skill(self, _name):
        """Not used while filming."""

    reset_match = robot_to_start = show_camera = resume


class Driver:
    """Moves the window's sticks to follow a route."""

    def __init__(self, film, mode=2):
        """Open the controller window."""
        self.film = film
        self.window = ControllerWindow(FilmedLink(film))
        self.window._timer.stop()
        self.window.set_mode(mode)
        self.window.show()

    def step(self, target=None, heading=None, push=1.0):
        """Push towards a point and heading for one frame; True when there."""
        x, y, yaw = self.film.pose
        move, turn, window = self.window.move_stick, self.window.turn_stick, self.window
        move.x = move.y = turn.x = 0.0
        arrived = True
        if target:
            dx, dy = target[0] - x, target[1] - y
            distance = math.hypot(dx, dy)
            if distance > 0.12:
                arrived = False
                strength = push * min(1.0, 0.3 + distance / 0.8)
                move.x, move.y = dx / distance * strength, dy / distance * strength
        if heading is not None:
            error = math.remainder(heading - yaw, 2 * math.pi)
            if abs(error) > 0.06:
                arrived = arrived and abs(error) < 0.3
                turn.x = -math.copysign(min(1.0, 0.25 + abs(error)), error)
        move._shown, turn._shown = (move.x, move.y), (turn.x, 0.0)
        window.tick()
        # tick() shows the shaped input; show where the thumb really is.
        move._shown, turn._shown = (move.x, move.y), (turn.x, 0.0)
        return arrived

    def picture(self):
        """Return a picture of the window."""
        QApplication.processEvents()
        image = self.window.grab().toImage().convertToFormat(
            QImage.Format.Format_RGB888)
        data = np.frombuffer(
            image.constBits().asstring(image.sizeInBytes()), np.uint8)
        return data.reshape(image.height(), image.bytesPerLine())[
            :, :image.width() * 3].reshape(image.height(), image.width(), 3)


def label(picture, text, colour=(255, 194, 51)):
    """Write a caption in the top left corner."""
    image = Image.fromarray(picture)
    draw = ImageDraw.Draw(image, 'RGBA')
    font = ImageFont.truetype(FONT, 34)
    font.set_variation_by_axes([100, 700])
    box = draw.textbbox((0, 0), text, font=font)
    draw.rounded_rectangle((20, 20, box[2] + 56, box[3] + 46), 12, (16, 20, 29, 225))
    draw.text((38, 30), text, font=font, fill=colour)
    return np.asarray(image)


def beside(*pictures, height=720, gap=12):
    """Put pictures next to each other."""
    row = []
    for picture in pictures:
        width = round(picture.shape[1] * height / picture.shape[0])
        row += [cv2.resize(picture, (width, height), interpolation=cv2.INTER_AREA),
                np.full((height, gap, 3), (16, 20, 29), np.uint8)]
    return np.hstack(row[:-1])


def save_video(name, frames, width=960, skip=1, speed=1.0):
    """Write an MP4 in full quality, and a small GIF that GitHub shows."""
    height, full = frames[0].shape[:2]
    writer = cv2.VideoWriter(
        str(MEDIA / f'{name}.mp4'), cv2.VideoWriter_fourcc(*'avc1'), FPS * speed,
        (full // 2 * 2, height // 2 * 2))
    if not writer.isOpened():
        raise RuntimeError('OpenCV cannot write H.264 here')
    for frame in frames:
        writer.write(cv2.cvtColor(
            frame[:height // 2 * 2, :full // 2 * 2], cv2.COLOR_RGB2BGR))
    writer.release()

    small = [Image.fromarray(cv2.resize(
        f, (width, round(height * width / full)), interpolation=cv2.INTER_AREA))
        for f in frames[::skip]]
    # One palette for all frames, without dithering: no flicker, small file.
    sample = small[::max(1, len(small) // 8)]
    sheet = Image.new('RGB', (width, small[0].height * len(sample)))
    for i, image in enumerate(sample):
        sheet.paste(image, (0, i * small[0].height))
    palette = sheet.quantize(160, method=Image.Quantize.MEDIANCUT)
    images = [i.quantize(palette=palette, dither=Image.Dither.NONE) for i in small]
    images[0].save(MEDIA / f'{name}.gif', save_all=True, append_images=images[1:],
                   duration=round(1000 * skip / FPS / speed / 10) * 10, loop=0,
                   optimize=False)
    for kind in ('mp4', 'gif'):
        path = MEDIA / f'{name}.{kind}'
        print(f'{path.name}: {path.stat().st_size / 1e6:.1f} MB, {len(frames)} frames')


def save_picture(name, picture, width=1280):
    """Write a still picture."""
    image = Image.fromarray(picture)
    image.thumbnail((width, width))
    image.save(MEDIA / f'{name}.png', optimize=True)
    print(f'{name}.png')


def film_orbit():
    """Circle the whole arena."""
    film, frames = Film(fov=1.05), []
    total = FPS * 10
    for i in range(total):
        angle = math.radians(-125) + 2 * math.pi * i / total
        film.eye = (9.2 * math.cos(angle), 9.2 * math.sin(angle), 5.6)
        film.look = (0, 0, -0.2)
        frames.append(film.frame())
    save_video('arena_orbit', frames[1:], width=800, skip=2)


def film_drive():
    """Drive from the start zone, up the ramp and onto Level 1."""
    film = Film(fov=1.1)
    driver, frames = Driver(film), []
    route = [
        ((-4.75, -4.2), None), ((-4.75, 3.3), None), ((-3.5, 3.65), -math.pi / 2),
        ((-3.5, -1.3), -math.pi / 2), ((-2.25, -1.3), 0), ((-2.25, 1.4), math.pi / 4)]
    eye = np.array([-8.2, -8.6, 3.0])
    waypoint, rest = 0, 0
    while rest < FPS and len(frames) < FPS * 45:
        target, heading = route[min(waypoint, len(route) - 1)]
        if driver.step(target, heading):
            waypoint += waypoint < len(route)
            rest += waypoint >= len(route)
        x, y, z = film.position
        # Follow from outside the field, a little behind.
        goal = np.array([x - 2.6, y - 2.9, z + 2.3])
        eye += (goal - eye) * 0.07
        film.eye, film.look = tuple(eye), (x, y, z + 0.3)
        frames.append(beside(film.frame(), driver.picture()))
        if len(frames) % 60 == 0:
            print(f'  {len(frames)} frames, waypoint {waypoint}, '
                  f'{x:.2f} {y:.2f} {z:.2f}', flush=True)
    if waypoint < len(route):
        raise RuntimeError(f'stuck before waypoint {waypoint} at {film.position}')
    save_video('drive', frames, width=1000, skip=3, speed=1.5)
    save_picture('controller', driver.picture())


class FilmedSkills(HeadlessRobot):
    """The robot running its skills, with a camera that follows it."""

    def __init__(self, pose, view, fov=0.9):
        """Place the robot; view is the camera's place relative to it."""
        self.view, self.frames, self.text = view, [], ''
        self._pictures, self._aim = {}, np.array(pose[:3])
        self._camera_node = Node()
        self._camera_node.subscribe(GzImage, '/film', self._picture)
        super().__init__(*pose, rendering=True, extra=[CAMERA.format(
            pose='0 0 5 0 0 0', fps=FPS, fov=fov, w=SIZE[0], h=SIZE[1])])
        self.skills = Skills(self)

    def _picture(self, msg):
        self._pictures['new'] = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width, 3)

    def _before(self, info, ecm):
        super()._before(info, ecm)
        self._aim = self._aim + (np.array(self.pose[:3]) - self._aim) * 0.006
        eye, look = self._aim + self.view, self._aim + (0.25, 0, 0.35)
        dx, dy, dz = look - eye
        camera = World(world_entity(ecm)).model_by_name(ecm, 'film_camera')
        Model(camera).set_world_pose_cmd(ecm, gz.math.Pose3d(
            *eye, 0, -math.atan2(dz, math.hypot(dx, dy)), math.atan2(dy, dx)))

    def act(self, text, skill):
        """Film a skill from start to end."""
        half = 1 / FPS / 2
        for i, _ in enumerate(skill):
            self.run(half)
            if i % 2:
                time.sleep(0.01)
                picture = self._pictures.get('new')
                if picture is not None:
                    self.frames.append(label(picture, text))
        print(f'  {text}: {self.now:.0f} s', flush=True)


def film_tower():
    """Build a Complete Tower on Level 2."""
    film = FilmedSkills((-2.3, -1.3, 0.6, math.pi), np.array([-1.9, -2.9, 1.9]))
    do, skills = film.act, film.skills
    do('The TR delivers two Earth Blocks', skills.deliver('pair'))
    do('Grab: both at once', skills.grab())
    do('Turn to Level 2', skills.drive(-2.15, -1.25, 0.0))
    do('Place: on a Building Spot of Level 2', skills.place())
    do('Back to the Transfer Area', skills.drive(-2.3, -1.3, math.pi))
    do('The TR delivers a Sky Block', skills.deliver('sky'))
    do('Grab', skills.grab())
    do('Drive to the edge', skills.drive(-2.2, 0.0, 0.0))
    do('Climb: 0.3 m, without stairs', skills.climb())
    do('Place: red side up', skills.place())
    do('Complete Tower', skills._pause(2))
    save_video('tower', film.frames, width=720, skip=6, speed=3)


def film_enshrine():
    """Take the Mustika up and put it on the Central Pillar."""
    film = FilmedSkills((-2.3, -1.0, 0.6, math.pi), np.array([-1.5, -3.0, 2.0]))
    do, skills = film.act, film.skills
    do('The TR hands over the Mustika', skills.deliver('mustika'))
    do('Drive to the edge', skills.drive(-2.2, 0.0, 0.0))
    do('Climb', skills.climb())
    do('Place: on the Central Pillar', skills.place())
    do('Done', skills._pause(1.5))
    save_video('enshrine', film.frames, width=720, skip=6, speed=3)


def film_collision():
    """Hit the boundary and reverse, with the old drive and with the new one."""
    sides = []
    with tempfile.TemporaryDirectory() as folder:
        for side in ('before', 'after'):
            file = Path(folder) / f'{side}.npy'
            subprocess.run([sys.executable, __file__, side, str(file)], check=True)
            sides.append(np.load(file))
    save_video('collision_before_after', [beside(a, b) for a, b in zip(*sides)],
               width=960, skip=2)


def film_collision_side(side):
    """Film one half of the comparison."""
    title, urdf, colour = {
        'before': ('Before', urdf_old, (255, 120, 120)),
        'after': ('After', urdf_now, (120, 235, 190))}[side]
    film = Film(urdf(), start=(-4.6, -4.0, math.pi), fov=0.8,
                eye=(-2.9, -7.3, 1.5), look=(-4.6, -4.0, 0.55))
    frames = []
    for i in range(FPS * 6):
        film.send(0.5 if i < FPS * 3 else -0.5 if i < FPS * 5 else 0, 0, 0)
        action = ('Driving into the boundary' if i < FPS * 3 else
                  'Reversing' if i < FPS * 5 else 'Stopped')
        frames.append(label(film.frame()[:, 160:-160], f'{title}: {action}', colour))
    print(f'  {title}: final height {film.position[2]:.2f} m', flush=True)
    np.save(sys.argv[2], frames)


def film_reset():
    """Drive through the Sky Blocks, then reset the match."""
    film = Film(fov=1.1, eye=(-3.6, -8.2, 3.3), look=(-1.9, -4.5, 0.1))
    driver, frames = Driver(film), []
    for target, limit in (((-2.2, -4.3), 5), ((1.2, -4.2), 5)):
        for _ in range(FPS * limit):
            arrived = driver.step(target)
            frames.append(label(film.frame(), 'Driving through the Sky Blocks'))
            if arrived:
                break
    for _ in range(FPS // 2):
        driver.step()
        frames.append(label(film.frame(), 'Driving through the Sky Blocks'))
    film.reset()
    for _ in range(FPS * 2):
        frames.append(label(film.frame(), 'Reset: everything is back', (120, 235, 190)))
    print(f'  after reset: {film.position}', flush=True)
    save_video('reset', frames, width=800, skip=2)


def film_stills():
    """Take the still pictures."""
    film = Film(fov=0.75)
    for name, eye, look in (
            ('arena', (-13.5, -12.5, 10.0), (0.2, -0.4, -0.5)),
            ('arena_top', (0, -0.01, 27), (0, 0, 0)),
            ('robot', (-5.75, -3.2, 1.15), (-4.35, -5.15, 0.33)),
            ('sky_blocks', (-1.6, -6.4, 1.5), (0, -4.25, 0.1)),
            ('mustika', (-1.3, 2.7, 1.25), (0, 4.25, 0.4))):
        film.eye, film.look = eye, look
        for _ in range(3):
            picture = film.frame()
        save_picture(name, picture)


def film_robot_view():
    """Take the robot's own camera pictures, in front of the Sky Blocks."""
    film = Film(start=(-1.9, -4.9, 0.4))
    for _ in range(6):
        film.frame()
    depth = film.images['br/camera/depth_image']
    far = 4.0
    near = np.where(np.isfinite(depth), np.clip(1 - depth / far, 0, 1), 0)
    coloured = cv2.cvtColor(cv2.applyColorMap(
        (near * 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS), cv2.COLOR_BGR2RGB)
    save_picture('robot_view', beside(
        label(film.images['br/camera/image'], 'Colour'),
        label(coloured, 'Depth, nearer = brighter'), height=480))


SCENES = {'orbit': film_orbit, 'drive': film_drive, 'tower': film_tower,
          'enshrine': film_enshrine, 'collision': film_collision,
          'reset': film_reset, 'stills': film_stills,
          'robot_view': film_robot_view}
SIDES = ('before', 'after')  # halves of 'collision', filmed on their own


def main():
    """Film the scenes named on the command line, or all of them."""
    names = sys.argv[1:] or list(SCENES)
    MEDIA.mkdir(parents=True, exist_ok=True)
    if names[0] in SIDES:
        film_collision_side(names[0])
        sys.stdout.flush()
        os._exit(0)
    if len(names) > 1:
        # One process per scene, so that only one simulation is alive at a time.
        for name in names:
            subprocess.run([sys.executable, __file__, name], check=True)
        return
    app = QApplication(sys.argv[:1])
    print(names[0], flush=True)
    SCENES[names[0]]()
    sys.stdout.flush()
    del app
    os._exit(0)  # the renderer can hang while shutting down


if __name__ == '__main__':
    main()
