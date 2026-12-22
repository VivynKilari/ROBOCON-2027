"""Tests of the parts of the dataset maker that do not need Gazebo."""

import math
import random

import pytest
from symbiote_perception.dataset import labels, scene

W, H = 848, 480


def test_classes():
    """The five classes, in YOLO order."""
    assert labels.CLASSES == ('earth_red', 'earth_blue', 'sky', 'mustika', 'building_spot')


def test_yolo_line_is_normalised():
    """Centre and size as fractions of the picture."""
    assert labels.yolo_line(2, (100, 40, 200, 140), W, H) == \
        '2 0.176887 0.187500 0.117925 0.208333'


def test_box_is_clipped():
    """A box partly outside the picture is cut at the edge."""
    line = labels.yolo_line(0, (-50, 400, 60, 530), W, H)
    numbers = [float(v) for v in line.split()[1:]]
    assert all(0 <= v <= 1 for v in numbers)
    assert numbers == pytest.approx([30 / W, 440 / H, 60 / W, 80 / H], abs=1e-6)


def test_small_box_dropped():
    """Under 12 pixels on a side, a box is not written."""
    assert labels.yolo_line(1, (10, 10, 21, 100), W, H) is None
    assert labels.yolo_line(1, (10, 10, 22, 22), W, H) is not None
    assert labels.yolo_line(1, (840, 10, 900, 100), W, H) is None    # 8 px left inside


def test_visibility_threshold():
    """At least 25 % of the full box must show the class."""
    assert labels.visible_enough(2500, (0, 0, 100, 100))
    assert not labels.visible_enough(2499, (0, 0, 100, 100))
    assert not labels.visible_enough(10, (5, 5, 5, 5))


def test_split_is_by_scene_and_close_to_70_20_10():
    """Each scene goes to one split; the shares are 70/20/10."""
    splits = [labels.split_of(n, 7) for n in range(10000)]
    for name, share in (('train', 0.7), ('val', 0.2), ('test', 0.1)):
        assert splits.count(name) / len(splits) == pytest.approx(share, abs=0.02)
    assert splits == [labels.split_of(n, 7) for n in range(10000)]
    assert splits != [labels.split_of(n, 8) for n in range(10000)]


def test_balance(tmp_path):
    """Objects per class, and pictures without any object."""
    (tmp_path / 'a.txt').write_text('0 0.5 0.5 0.1 0.1\n4 0.5 0.5 0.1 0.1\n0 0.2 0.2 0.1 0.1\n')
    (tmp_path / 'b.txt').write_text('')
    count = labels.balance(sorted(tmp_path.glob('*.txt')))
    assert count == {'earth_red': 2, 'earth_blue': 0, 'sky': 0, 'mustika': 0,
                     'building_spot': 1, 'empty_pictures': 1}


def test_boxes_from_cameras():
    """Visible boxes matched with full boxes and filtered by visible pixels."""
    seg = [[0] * 100 for _ in range(100)]
    for y in range(10, 30):
        for x in range(10, 30):
            seg[y][x] = 1                 # class 0 fully visible, 20 x 20
    for y in range(50, 54):
        for x in range(50, 70):
            seg[y][x] = 3                 # class 2 mostly hidden
    visible = [(1, (10, 10, 29, 29)), (3, (50, 50, 69, 53))]
    full = [(3, (50, 50, 69, 69)), (1, (10, 10, 29, 29))]
    boxes = labels.boxes(visible, full, lambda label, box: sum(
        row[box[0]:box[2] + 1].count(label) for row in seg[box[1]:box[3] + 1]))
    assert boxes == [(0, (10, 10, 29, 29))]


@pytest.fixture(scope='module')
def layouts():
    """Return 150 scenes."""
    return [scene.sample(random.Random(n), scene.example_objects()) for n in range(150)]


def test_sample_is_reproducible():
    """The same seed gives the same scene."""
    objects = scene.example_objects()
    assert scene.sample(random.Random(3), objects) == scene.sample(random.Random(3), objects)
    assert scene.sample(random.Random(3), objects) != scene.sample(random.Random(4), objects)


def test_every_object_has_a_pose(layouts):
    """Each scene says where every movable object is."""
    names = {n for group in scene.example_objects().values() for n in group}
    for layout in layouts:
        assert set(layout.poses) == names


def test_moved_objects_do_not_overlap(layouts):
    """Objects on the same surface keep apart; stacked ones are exactly on top."""
    for layout in layouts:
        placed = [(n, p) for n, p in layout.poses.items() if p[2] > -1]
        changed = set(layout.moved) | set(scene.DISTRACTORS)
        for i, (a, pa) in enumerate(placed):
            for b, pb in placed[i + 1:]:
                if a not in changed and b not in changed:
                    continue
                ra, rb = scene.radius(a), scene.radius(b)
                apart = math.dist(pa[:2], pb[:2]) >= ra + rb + 0.01
                above = abs(pa[2] - pb[2]) >= (scene.height(a) + scene.height(b)) / 2 - 1e-6
                assert apart or above, (a, pa, b, pb)


def test_objects_rest_on_something(layouts):
    """Every object stands on a floor or on another object."""
    for layout in layouts:
        for name, p in layout.poses.items():
            if p[2] < -1 or (name not in layout.moved and name not in scene.DISTRACTORS):
                continue
            bottom = p[2] - scene.height(name) / 2
            floors = {scene.surface(p[0], p[1])} | {
                q[2] + scene.height(m) / 2 for m, q in layout.poses.items() if m != name}
            assert any(f is not None and abs(bottom - f) < 1e-6 for f in floors), (name, p)


def test_robot_camera_height(layouts):
    """Robot views are 0.21 m above a floor the robot can stand on."""
    robot = [v for layout in layouts for v in layout.views if v.robot]
    assert len(robot) > 0.7 * sum(len(layout.views) for layout in layouts)
    for view in robot:
        floor = scene.surface(*scene.base_of(view.pose)[:2])
        assert view.pose[2] == pytest.approx(floor + 0.21)


def test_sky_on_one_of_six_faces(layouts):
    """A Sky Block lies flat on one of its faces."""
    for layout in layouts:
        for name, p in layout.poses.items():
            if name.startswith('sky') and p[2] > -1:
                for angle in p[3:5]:
                    assert abs(math.remainder(angle, math.pi / 2)) < 1e-9


def test_views_look_at_the_objects(layouts):
    """Most pictures have a moved object in front of the camera."""
    seen = 0
    total = 0
    for layout in layouts:
        moved = [layout.poses[n] for n in layout.moved]
        for view in layout.views:
            total += 1
            seen += any(scene.in_view(view.pose, p[:3]) for p in moved)
    assert seen / total > 0.8


def test_lights(layouts):
    """The sun always shines; the other lights are sometimes on."""
    for layout in layouts:
        for view in layout.views:
            assert 0.5 <= view.sun.intensity <= 1.6
            assert view.sun.direction[2] < 0
    on = [lamp.intensity > 0 for layout in layouts for v in layout.views for lamp in v.lamps]
    assert 0.2 < sum(on) / len(on) < 0.5


@pytest.fixture(scope='module')
def dataset_world(tmp_path_factory):
    """Write the dataset world from the installed arena."""
    pytest.importorskip('ament_index_python')
    from symbiote_perception.dataset import world
    path = tmp_path_factory.mktemp('world') / 'dataset.sdf'
    try:
        objects = world.write(path)
    except Exception as error:     # noqa: B902 - symbiote_gazebo not installed
        pytest.skip(f'No arena world: {error}')
    return path, objects


def _labels_of(model):
    return {int(p.find('label').text) for p in model.iter('plugin')
            if p.get('name') == 'gz::sim::systems::Label'}


def test_dataset_world_labels(dataset_world):
    """Every block, the Mustika and every Building Spot carry their label; nothing else does."""
    import xml.etree.ElementTree as ElementTree
    path, objects = dataset_world
    world = ElementTree.parse(path).getroot().find('world')
    assert world.get('name') == 'dataset'
    found = {}
    for model in world.findall('model'):
        found[model.get('name')] = model
    assert len(objects['earth_red']) == len(objects['earth_blue']) == 20
    assert len(objects['sky']) == 12 and list(objects['mustika']) == ['mustika']
    for group, number in (('earth_red', 1), ('earth_blue', 2), ('sky', 3), ('mustika', 4)):
        for name in objects[group]:
            assert _labels_of(found[name]) == {number}
            assert found[name].find('static').text == 'true'
    # Gazebo draws one box per model, so every Building Spot must be a model of its own.
    spots = [m for n, m in found.items() if '_spot_' in n]
    assert len(spots) == len(scene.SPOTS) == 10
    for spot in spots:
        assert len(list(spot.iter('visual'))) == 1 and _labels_of(spot) == {5}
    for level in ('level_1', 'level_2'):
        assert not _labels_of(found[level])
        assert not [v for v in found[level].iter('visual') if 'spot' in v.get('name')]
    labelled = {n for n, m in found.items() if _labels_of(m)}
    assert labelled == {n for g in ('earth_red', 'earth_blue', 'sky', 'mustika')
                        for n in objects[g]} | {m.get('name') for m in spots}


def test_rig_has_four_cameras(dataset_world):
    """RGB-D, visible boxes, full boxes and segmentation, all alike."""
    import xml.etree.ElementTree as ElementTree
    path, _ = dataset_world
    rig = [m for m in ElementTree.parse(path).getroot().iter('model') if m.get('name') == 'rig'][0]
    sensors = {s.get('name'): s for s in rig.iter('sensor')}
    assert {n: s.get('type') for n, s in sensors.items()} == {
        'rgbd': 'rgbd_camera', 'visible': 'boundingbox_camera', 'full': 'boundingbox_camera',
        'segmentation': 'segmentation'}
    for s in sensors.values():
        assert s.find('camera/horizontal_fov').text == '1.204'
        assert s.find('camera/image/width').text == '848'
        assert s.find('camera/image/height').text == '480'


def test_homes_match_example(dataset_world):
    """The example objects in the tests are the real ones."""
    _, objects = dataset_world
    example = scene.example_objects()
    for group in ('earth_red', 'earth_blue'):
        assert objects[group].keys() == example[group].keys()
        for name, pose in objects[group].items():
            assert pose == pytest.approx(example[group][name], abs=1e-3)


def test_robot_sees_the_floor_it_looks_at(layouts):
    """The low robot camera stands on the floor it looks at, or on Level 1 looking at Level 2."""
    for layout in layouts:
        target = layout.focus[2]
        for view in layout.views:
            floor = view.pose[2] - 0.21
            if view.robot:
                assert floor == pytest.approx(target) or (
                    target == scene.L2_Z and floor == pytest.approx(scene.L1_Z))
            else:
                assert view.pose[2] >= target + 0.3 - 1e-9
