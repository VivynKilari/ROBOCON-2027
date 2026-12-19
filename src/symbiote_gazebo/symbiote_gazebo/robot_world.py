"""
Put the robot inside the arena world.

Gazebo's reset button restores what was in the world file. A robot spawned later
is deleted by a reset, so the robot has to be part of the world from the start.
"""

from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ElementTree


def robot_to_sdf(urdf, name, pose):
    """Convert URDF text to an SDF model element placed at pose (x y z r p y)."""
    with tempfile.NamedTemporaryFile('w', suffix='.urdf') as file:
        file.write(urdf)
        file.flush()
        result = subprocess.run(
            ['gz', 'sdf', '-p', file.name],
            capture_output=True, text=True, check=False)
    start = result.stdout.find('<sdf')
    if result.returncode != 0 or start < 0:
        raise RuntimeError(f'gz could not convert the robot:\n{result.stderr}')
    model = ElementTree.fromstring(result.stdout[start:]).find('model')
    model.set('name', name)
    for old in model.findall('pose'):
        model.remove(old)
    element = ElementTree.Element('pose')
    element.text = ' '.join(f'{value:g}' for value in pose)
    model.insert(0, element)
    return model


def world_with_robot(world_path, urdf, name, pose):
    """Return the world file's text with the robot added."""
    tree = ElementTree.fromstring(Path(world_path).read_text())
    tree.find('world').append(robot_to_sdf(urdf, name, pose))
    return ElementTree.tostring(tree, encoding='unicode')
