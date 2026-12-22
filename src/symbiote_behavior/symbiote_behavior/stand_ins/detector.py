"""Publishes detections as symbiote_perception will, without looking at the picture."""

import math
import random

from geometry_msgs.msg import Pose
import rclpy
from symbiote_behavior import field
from symbiote_behavior.match.rules import SPOTS
from symbiote_behavior.stand_ins.base import run, StandIn
import tf2_geometry_msgs
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

FRAME = 'camera_link'               # x forward, y left, z up
# The D435i in symbiote_description: half the view, and the range of its depth camera.
HALF_WIDTH, HALF_HEIGHT = math.tan(1.204 / 2), math.tan(1.204 / 2) * 480 / 848
NEAREST, FARTHEST = 0.3, 4.0


def quaternion(turn):
    """Return x, y, z, w of a rotation matrix."""
    (a, b, c), (d, e, f), (g, h, i) = turn
    w = math.sqrt(max(0.0, 1 + a + e + i)) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + a - e - i)) / 2, h - f)
    y = math.copysign(math.sqrt(max(0.0, 1 - a + e - i)) / 2, c - g)
    z = math.copysign(math.sqrt(max(0.0, 1 - a - e + i)) / 2, d - b)
    return x, y, z, w


def visible(p):
    """Whether a point in the camera's frame is in the picture."""
    return (NEAREST < p.x < FARTHEST and abs(p.y) < p.x * HALF_WIDTH and
            abs(p.z) < p.x * HALF_HEIGHT)


def hidden(p, others):
    """Whether another object stands in front of a point; others are (point, radius)."""
    length = math.hypot(p.x, p.y, p.z)
    for q, radius in others:
        t = (q.x * p.x + q.y * p.y + q.z * p.z) / length ** 2
        if 0 < t < 0.95 and math.dist(
                (q.x, q.y, q.z), (t * p.x, t * p.y, t * p.z)) < radius:
            return True
    return False


class SimDetector(StandIn):
    """Takes the true positions, keeps what the camera could see, and adds noise."""

    def __init__(self):
        """Publish ten times a second."""
        super().__init__('sim_detector')
        self.noise = self.declare_parameter('noise', 0.004).value
        self.frame = self.declare_parameter('field_frame', 'odom').value
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._output = self.create_publisher(Detection3DArray, 'detections', 10)
        self.create_timer(0.1, self._look)

    def _look(self):
        try:
            change = self._tf.lookup_transform(FRAME, self.frame, rclpy.time.Time())
        except TransformException:
            return
        blocks = []
        for thing in list(self.body.things.values()):
            size = field.HEIGHT[thing.kind]
            pose = self._seen_from(change, thing.x, thing.y, thing.z, quaternion(thing.turn))
            blocks.append((thing.kind, pose, (size,) * 3))
        spots = [('spot', self._seen_from(change, s.x, s.y, s.floor, (0.0, 0.0, 0.0, 1.0)),
                  (0.5, 0.5, 0.0)) for s in SPOTS.values()]
        solid = [(pose.position, size[0] / 2) for _, pose, size in blocks]
        msg = Detection3DArray()
        msg.header.frame_id, msg.header.stamp = FRAME, change.header.stamp
        for kind, pose, size in blocks + spots:
            others = [o for o in solid if o[0] is not pose.position]
            covered = kind == 'spot' and any(
                math.dist((q.x, q.y, q.z), (pose.position.x, pose.position.y,
                                            pose.position.z)) < 0.25 for q, _ in solid)
            if visible(pose.position) and not covered and not hidden(pose.position, others):
                msg.detections.append(self._detection(kind, pose, size, msg.header))
        self._output.publish(msg)

    @staticmethod
    def _seen_from(change, x, y, z, turn):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        q = pose.orientation
        q.x, q.y, q.z, q.w = turn
        return tf2_geometry_msgs.do_transform_pose(pose, change)

    def _detection(self, kind, pose, size, header):
        detection = Detection3D(header=header)
        for axis in 'xyz':
            value = getattr(pose.position, axis) + random.gauss(0, self.noise)
            setattr(pose.position, axis, value)
        detection.bbox.center = pose
        box = detection.bbox.size
        box.x, box.y, box.z = map(float, size)
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id, result.hypothesis.score = kind, 0.9
        result.pose.pose = pose
        detection.results.append(result)
        return detection


def main():
    """Run."""
    run(SimDetector)
