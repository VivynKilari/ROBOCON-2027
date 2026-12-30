"""What the stand-ins have in common."""

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from symbiote_behavior.skills_node import LATEST, RosBody


class StandIn(Node):
    """A node that knows everything the simulator knows."""

    def __init__(self, name):
        """Connect to the simulation."""
        super().__init__(name)
        self.body = RosBody(self)
        self.create_subscription(Odometry, 'odom', self.body.odometry, LATEST)
        self.get_logger().warning('This is a stand-in, for simulation only')


def run(kind, args=None):
    """Run a stand-in until stopped."""
    rclpy.init(args=args)
    node, executor = kind(), MultiThreadedExecutor(3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.body.close()
    executor.shutdown()
    rclpy.try_shutdown()
