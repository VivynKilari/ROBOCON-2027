"""Make a small dataset in the simulator and check what is written."""

import json
import os
import subprocess

import pytest

cv2 = pytest.importorskip('cv2')


def run(out, *arguments, timeout=300):
    """Run make_dataset in its own Gazebo partition."""
    env = dict(os.environ, GZ_PARTITION=f'test_dataset_{os.getpid()}')
    return subprocess.run(['ros2', 'run', 'symbiote_perception', 'make_dataset',
                           '--out', str(out), *arguments],
                          env=env, capture_output=True, text=True, timeout=timeout)


@pytest.fixture(scope='module')
def small(tmp_path_factory):
    """Make a dataset of 32 pictures."""
    out = tmp_path_factory.mktemp('small')
    result = run(out, '--count', '32', '--seed', '3')
    assert result.returncode == 0, result.stdout + result.stderr
    return out


def test_small_dataset(small):
    """Pictures, depth and labels match, in YOLO's layout."""
    images = sorted(small.glob('images/*/*.png'))
    assert len(images) == 32
    seen = set()
    for image in images:
        split, name = image.parent.name, image.stem
        picture = cv2.imread(str(image))
        assert picture.shape == (480, 848, 3)
        depth = cv2.imread(str(small / 'depth' / split / f'{name}.png'), cv2.IMREAD_UNCHANGED)
        assert depth.dtype == 'uint16' and depth.shape == (480, 848)
        assert 0 < depth.max() <= 10000
        for line in (small / 'labels' / split / f'{name}.txt').read_text().splitlines():
            cls, *box = line.split()
            assert int(cls) in range(5) and len(box) == 4
            assert all(0 <= float(v) <= 1 for v in box)
            seen.add(int(cls))
    assert seen == set(range(5))
    yaml = (small / 'data.yaml').read_text()
    assert 'train: images/train' in yaml and '4: building_spot' in yaml
    stats = json.loads((small / 'stats.json').read_text())
    assert stats['total']['pictures'] == 32
    assert sum(1 for _ in (small / 'scenes.jsonl').open()) == 32


def test_same_scene_same_split(small):
    """All pictures of a scene are in one split."""
    splits = {}
    for image in small.glob('images/*/*.png'):
        splits.setdefault(image.stem.split('_')[0], set()).add(image.parent.name)
    assert all(len(s) == 1 for s in splits.values())


def test_refuses_to_overwrite(tmp_path):
    """An existing dataset is kept unless asked."""
    (tmp_path / 'stats.json').write_text('{}')
    result = run(tmp_path, '--count', '1', timeout=60)
    assert result.returncode != 0
    assert '--overwrite' in result.stderr
    assert (tmp_path / 'stats.json').read_text() == '{}'


def test_times_out_without_pictures(tmp_path):
    """If Gazebo sends nothing in time, it says so and stops."""
    result = run(tmp_path, '--count', '1', '--timeout', '0.5', timeout=60)
    assert result.returncode != 0
    assert 'no pictures within 0.5 s' in result.stderr
    assert not list(tmp_path.glob('images/*/*.png'))
