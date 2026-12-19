"""Check the code style."""

from ament_pep257.main import main


def test_pep257():
    """The package follows the ROS 2 style."""
    assert main(argv=['.', 'test']) == 0
