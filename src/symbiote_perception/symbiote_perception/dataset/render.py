"""Running Gazebo: moving things, setting lights and catching a matching set of pictures."""

import math
import os
import signal
import subprocess
import threading
import time

from gz.msgs.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.image_pb2 import Image
from gz.msgs.light_pb2 import Light
from gz.msgs.material_color_pb2 import MaterialColor
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.world_control_pb2 import WorldControl
from gz.transport import Node
import numpy as np
from symbiote_perception.dataset import world

STREAMS = {
    'rgb': (f'/{world.TOPIC}/rgbd/image', Image),
    'depth': (f'/{world.TOPIC}/rgbd/depth_image', Image),
    'visible': (f'/{world.TOPIC}/visible', AnnotatedAxisAligned2DBox_V),
    'full': (f'/{world.TOPIC}/full', AnnotatedAxisAligned2DBox_V),
    'segmentation': (f'/{world.TOPIC}/segmentation/labels_map', Image),
}


class GazeboError(RuntimeError):
    """Gazebo did not answer."""


class Gazebo:
    """
    A headless, paused Gazebo running the dataset world, stopped when leaving the with block.

    It stays paused: Rig.capture moves time on just enough for new pictures. Running freely, it
    would make far more pictures than are saved, and they would pile up in this process.
    """

    def __init__(self, world_file, log_file):
        """Start Gazebo; the caller chooses GZ_PARTITION."""
        self.log = open(log_file, 'w')
        self.process = subprocess.Popen(
            ['gz', 'sim', '-s', '--headless-rendering', str(world_file)],
            stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def __enter__(self):
        """Return itself."""
        return self

    def __exit__(self, *_):
        """Stop Gazebo."""
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        self.log.close()


def _stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec


def _quaternion(roll, pitch, yaw, q):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy


def _colour(target, rgb, alpha=1.0):
    target.r, target.g, target.b = rgb
    target.a = alpha


class Rig:
    """The camera rig and the world's services."""

    def __init__(self, rate, step=0.004):
        """Listen to the cameras; rate is theirs, step is the world's time step in seconds."""
        self.period = 1_000_000_000 // rate
        self.steps = round(2 / rate / step)       # two pictures
        self.node = Node()
        self.lock = threading.Lock()
        self.frames = {}
        self.latest = -1
        for key, (topic, kind) in STREAMS.items():
            self.node.subscribe(kind, topic, self._keep(key))

    def _keep(self, key):
        def keep(msg):
            stamp = _stamp(msg)
            with self.lock:
                self.frames.setdefault(stamp, {})[key] = msg
                self.latest = max(self.latest, stamp)
                for old in [s for s in self.frames if s < self.latest - 5 * self.period]:
                    del self.frames[old]
        return keep

    def capture(self, after=None, timeout=30.0):
        """
        Move time on by two pictures and return the full set of pictures taken last.

        Changes made before are in it. Raise GazeboError if none comes within the timeout.
        """
        with self.lock:
            start = self.latest if after is None else after
        target = start + 2 * self.period if start >= 0 else 0
        end = time.monotonic() + timeout
        stepped = False
        while time.monotonic() < end:
            if not stepped:
                # Until Gazebo has started, the request fails; then it is tried again.
                step = WorldControl(pause=True, multi_step=self.steps)
                stepped, _ = self.node.request(
                    f'/world/{world.NAME}/control', step, WorldControl, Boolean, 1000)
            with self.lock:
                ready = [s for s, f in self.frames.items()
                         if s >= target and len(f) == len(STREAMS)]
                if ready:
                    return dict(self.frames[min(ready)])
            time.sleep(0.005)
        raise GazeboError(f'No pictures from Gazebo within {timeout:g} s')

    def _call(self, service, msg, kind):
        ok, reply = self.node.request(f'/world/{world.NAME}/{service}', msg, kind, Boolean, 5000)
        if not ok or not reply.data:
            raise GazeboError(f'Gazebo refused {service}')

    def move(self, poses):
        """Move models: {name: (x, y, z, roll, pitch, yaw)}."""
        msg = Pose_V()
        for name, (x, y, z, roll, pitch, yaw) in poses.items():
            pose = msg.pose.add()
            pose.name = name
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            _quaternion(roll, pitch, yaw, pose.orientation)
        self._call('set_pose_vector', msg, Pose_V)

    def light(self, view):
        """Set the sun and the lamps of a view."""
        sun = Light(name='sun', type=Light.DIRECTIONAL, intensity=view.sun.intensity,
                    cast_shadows=True)
        _colour(sun.diffuse, view.sun.colour)
        _colour(sun.specular, (0.1, 0.1, 0.1))
        sun.direction.x, sun.direction.y, sun.direction.z = view.sun.direction
        sun.pose.position.z = 10.0
        self._call('light_config', sun, Light)
        for lamp in view.lamps:
            msg = Light(name=lamp.name, type=Light.POINT, intensity=lamp.intensity, range=8.0,
                        cast_shadows=False)
            _colour(msg.diffuse, lamp.colour)
            _colour(msg.specular, (0.1, 0.1, 0.1))
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = lamp.position
            self._call('light_config', msg, Light)

    def paint(self, colours):
        """Change the colour of distractors and backdrops: {model name: rgb}."""
        for name, rgb in colours.items():
            msg = MaterialColor(entity_match=MaterialColor.EntityMatch.FIRST)
            msg.entity.name = f'{name}_visual'
            msg.entity.type = msg.entity.VISUAL
            _colour(msg.ambient, rgb)
            _colour(msg.diffuse, rgb)
            # The service has no reply; publishing is how Gazebo takes it.
            self.publisher(MaterialColor, f'/world/{world.NAME}/material_color').publish(msg)

    def publisher(self, kind, topic):
        """Return a publisher, made once."""
        if not hasattr(self, '_publishers'):
            self._publishers = {}
        if topic not in self._publishers:
            self._publishers[topic] = self.node.advertise(topic, kind)
        return self._publishers[topic]


def image(msg):
    """Return a picture as a NumPy array: RGB (h, w, 3) or float (h, w) or labels (h, w)."""
    if msg.pixel_format_type == 13:          # R_FLOAT32
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    return picture


def depth_mm(msg):
    """Return the depth picture in millimetres, 0 where there is no reading."""
    metres = image(msg)
    good = np.isfinite(metres) & (metres > 0)
    return np.where(good, np.clip(np.round(metres * 1000), 0, 65535), 0).astype(np.uint16)


def boxes(msg):
    """Return (label, (x0, y0, x1, y1)) from a box camera message."""
    return [(b.label, (b.box.min_corner.x, b.box.min_corner.y,
                       b.box.max_corner.x, b.box.max_corner.y)) for b in msg.annotated_box]
