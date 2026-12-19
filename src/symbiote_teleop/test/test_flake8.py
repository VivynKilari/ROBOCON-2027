"""Check the code style."""

from ament_flake8.main import main_with_errors


def test_flake8():
    """The package follows the ROS 2 style."""
    code, errors = main_with_errors(argv=[])
    assert code == 0, '\n'.join(errors)
