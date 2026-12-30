"""The arena world for making pictures: labelled objects, distractors, lamps and a camera rig."""

from pathlib import Path
import xml.etree.ElementTree as ElementTree

from symbiote_perception.dataset import labels, scene

NAME = 'dataset'
TOPIC = 'dataset'
LABEL = {k: labels.CLASSES.index(k) + 1 for k in labels.CLASSES}


def source_world():
    """Return the arena world installed by symbiote_gazebo."""
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('symbiote_gazebo')) / 'worlds' / 'robocon2027.sdf'


def _sub(parent, tag, text=None, **attributes):
    element = ElementTree.SubElement(parent, tag, attributes)
    if text is not None:
        element.text = str(text)
    return element


def _label(visual, number):
    plugin = _sub(visual, 'plugin', filename='gz-sim-label-system',
                  name='gz::sim::systems::Label')
    _sub(plugin, 'label', number)


def _pose(model):
    element = model.find('pose')
    values = [float(v) for v in element.text.split()] if element is not None else []
    return tuple(values + [0.0] * (6 - len(values)))


def _material(visual, rgb=(0.5, 0.5, 0.5)):
    material = _sub(visual, 'material')
    colour = ' '.join(f'{c:g}' for c in rgb) + ' 1'
    _sub(material, 'ambient', colour)
    _sub(material, 'diffuse', colour)
    _sub(material, 'specular', '0.1 0.1 0.1 1')


def _static_model(world, name, pose, geometry, size, rgb=(0.5, 0.5, 0.5)):
    model = _sub(world, 'model', name=name)
    _sub(model, 'static', 'true')
    _sub(model, 'pose', ' '.join(f'{v:g}' for v in pose))
    link = _sub(model, 'link', name='link')
    visual = _sub(link, 'visual', name=f'{name}_visual')
    shape = _sub(_sub(visual, 'geometry'), geometry)
    if geometry == 'box':
        _sub(shape, 'size', ' '.join(f'{v:g}' for v in size))
    else:
        _sub(shape, 'radius', size[0])
        _sub(shape, 'length', size[1])
    _material(visual, rgb)
    return model


def _camera(link, name, kind, topic, rate, extra=()):
    sensor = _sub(link, 'sensor', name=name, type=kind)
    _sub(sensor, 'topic', topic)
    _sub(sensor, 'update_rate', rate)
    camera = _sub(sensor, 'camera')
    for tag, value in extra:
        _sub(camera, tag, value)
    _sub(camera, 'horizontal_fov', scene.HFOV)
    image = _sub(camera, 'image')
    _sub(image, 'width', scene.WIDTH)
    _sub(image, 'height', scene.HEIGHT)
    clip = _sub(camera, 'clip')
    _sub(clip, 'near', 0.1)
    _sub(clip, 'far', 15)
    return camera


def _rig(world, rate):
    model = _sub(world, 'model', name='rig')
    _sub(model, 'static', 'true')
    _sub(model, 'pose', f'0 0 {scene.PARKED} 0 0 0')
    link = _sub(model, 'link', name='link')
    rgbd = _camera(link, 'rgbd', 'rgbd_camera', f'{TOPIC}/rgbd', rate)
    depth = _sub(_sub(rgbd, 'depth_camera'), 'clip')
    _sub(depth, 'near', 0.3)
    _sub(depth, 'far', 10.0)
    _camera(link, 'visible', 'boundingbox_camera', f'{TOPIC}/visible', rate, [('box_type', '2d')])
    _camera(link, 'full', 'boundingbox_camera', f'{TOPIC}/full', rate, [('box_type', 'full_2d')])
    _camera(link, 'segmentation', 'segmentation', f'{TOPIC}/segmentation', rate,
            [('segmentation_type', 'semantic')])


def _separate_spots(world, level):
    """
    Move each Building Spot of a level into a labelled model of its own.

    Gazebo draws one box per model; left in the level, all its spots would get one box.
    The spots are paint without collision, so nothing else changes.
    """
    link = level.find('link')
    for visual in list(link.findall('visual')):
        if not visual.get('name').startswith('spot_'):
            continue
        link.remove(visual)
        model = _sub(world, 'model', name=f"{level.get('name')}_{visual.get('name')[:-7]}")
        _sub(model, 'static', 'true')
        _sub(model, 'link', name='link').append(visual)
        _label(visual, LABEL['building_spot'])


def write(path, source=None, rate=10):
    """
    Write the dataset world and return the movable objects at home, by group.

    The groups are earth_red, earth_blue, sky, mustika and distractor; each maps a model name to
    its home pose.
    """
    tree = ElementTree.parse(source or source_world())
    world = tree.getroot().find('world')
    world.set('name', NAME)
    world.find('physics/real_time_factor').text = '0'
    world.find('scene/ambient').text = '0.45 0.45 0.45 1'
    objects = {'earth_red': {}, 'earth_blue': {}, 'sky': {}, 'mustika': {}, 'distractor': {}}
    for model in world.findall('model'):
        name = model.get('name')
        if name in ('level_1', 'level_2'):
            _separate_spots(world, model)
            continue
        try:
            group = scene.kind(name)
        except ValueError:
            continue
        model.insert(0, ElementTree.Element('static'))
        model[0].text = 'true'
        for visual in model.iter('visual'):
            _label(visual, LABEL[group])
        objects[group][name] = _pose(model)
    for name, (shape, size) in scene.DISTRACTORS.items():
        _static_model(world, name, (0, 0, scene.PARKED, 0, 0, 0), shape, size)
        objects['distractor'][name] = (0.0, 0.0, scene.PARKED, 0.0, 0.0, 0.0)
    for i, name in enumerate(scene.BACKDROPS):
        x, y, yaw = ((8.0, 0, 0), (-8.0, 0, 0), (0, 8.0, 1.5708), (0, -8.0, 1.5708))[i]
        _static_model(world, name, (x, y, 2.0, 0, 0, yaw), 'box', (0.1, 17.0, 4.0))
    for name in scene.LAMPS:
        light = _sub(world, 'light', type='point', name=name)
        _sub(light, 'pose', '0 0 3 0 0 0')
        _sub(light, 'diffuse', '1 1 1 1')
        _sub(light, 'specular', '0.1 0.1 0.1 1')
        _sub(light, 'intensity', 0)
        _sub(_sub(light, 'attenuation'), 'range', 8)
        _sub(light, 'cast_shadows', 'false')
    _rig(world, rate)
    ElementTree.indent(tree)
    Path(path).write_text(ElementTree.tostring(tree.getroot(), encoding='unicode'))
    return objects
