# symbiote_perception

Perception of the Builder Robot. For now: a labelled picture dataset made in the simulated arena,
to train the block detector. There is no detector yet.

## Dataset

```bash
cd ~/symbiote_ws && colcon build && source install/setup.bash
ros2 run symbiote_perception make_dataset --count 6000 --out ~/symbiote_dataset
```

This starts its own headless Gazebo (it does not disturb an open simulation) and takes about
22 minutes for 6000 pictures on a GTX 1650. The same `--seed` always gives the same
dataset. Options: `--count`, `--out`, `--seed`, `--views` (pictures per scene, 4),
`--overwrite` (an existing dataset is never replaced without it), `--timeout`.

![Examples](docs/examples.jpg)

*Examples with their labels drawn on, and the depth picture next to each. Red: red Earth Block,
blue: blue Earth Block, magenta: Sky Block, orange: Mustika, green: Building Spot.*

### What is in it

```text
~/symbiote_dataset/
├── data.yaml                  # for YOLO: paths and class names
├── images/{train,val,test}/   # RGB, 848 x 480 PNG
├── depth/{train,val,test}/    # depth, 16-bit PNG in millimetres, 0 = no reading
├── labels/{train,val,test}/   # YOLO: class x_centre y_centre width height, 0..1
├── scenes.jsonl               # per picture: camera pose, light, number of objects
├── stats.json                 # the numbers below
└── world.sdf, gazebo.log      # the world used, and Gazebo's output
```

| Class | Number | Object |
|---|---|---|
| 0 | `earth_red` | Red Earth Block |
| 1 | `earth_blue` | Blue Earth Block |
| 2 | `sky` | Sky Block |
| 3 | `mustika` | Mustika |
| 4 | `building_spot` | Building Spot, Level 1 and Level 2 |

Red and blue Earth Blocks are separate classes because the robot may only take its own.

### Size and class balance

**6000 pictures** (seed 0): 4376 train, 1016 val, 608 test; 1.4 GB with depth. 30 068 labelled
objects; 613 pictures (10 %) have none, which teaches the detector what is *not* a block.

| Class | Objects | Train | Val | Test | Pictures with it | Median box |
|---|---|---|---|---|---|---|
| `earth_red` | 9411 (31 %) | 6843 | 1476 | 1092 | 3163 (53 %) | 64 px |
| `earth_blue` | 9314 (31 %) | 6607 | 1661 | 1046 | 3105 (52 %) | 64 px |
| `sky` | 5683 (19 %) | 4071 | 1039 | 573 | 2517 (42 %) | 58 px |
| `mustika` | 2323 (8 %) | 1694 | 389 | 240 | 2323 (39 %) | 62 px |
| `building_spot` | 3337 (11 %) | 2418 | 560 | 359 | 2221 (37 %) | 73 px |

*Median box: square root of the box area. About 14 % of the blocks are under 32 px, far away;
the robot will see them bigger as it drives closer.*

Every class is in more than a third of the pictures.

Earth Blocks are most common because there are 40 of them and they stand in rows in the Storage
Areas. The Mustika exists only once, so it is at most one per picture; scenes choose it often to
make up for that (see below).

### How a picture is made

The arena is the match arena (`symbiote_gazebo`), with every object fixed in place so
nothing falls while the scene changes. For each **scene**:

- **Where to look:** a Building Spot (50 %), a Transfer, Storage, Sky or Mustika Area (20 %),
  or any free floor (30 %).
- **Objects:** 1 to 7 blocks or the Mustika are moved there, at a random angle: on the floor,
  on Level 1 or 2, on a Building Spot, or stacked up to three high (earth on earth, sky on
  either). Sky Blocks lie on any of their six faces. All other blocks stay in their storage
  places and are in the picture too when the camera looks there.
- **Distractors:** 0 to 6 objects that are not blocks: plates, posts, bags, bins, a drum, two
  robot-sized boxes and two person-sized cylinders. Half of them stand between the camera and a
  block, to hide part of it. None is a cube, so none can be mistaken for a block; their colours
  are random, often red or blue on purpose.
- **Colour of the hall:** four walls around the field get random colours.

Each scene is seen from **4 views**:

- **80 % from the robot's camera:** the D435i 0.35 m ahead of and 0.21 m above the robot's
  centre, with the robot standing where it can stand (ground, Level 1 or Level 2; not on a
  ramp, the stairs or a wall). It stands on the floor it looks at, or on Level 1 looking at
  Level 2, because from 0.21 m up it cannot see over the 0.6 m wall of Level 1. Distance 0.6 to
  5 m, turned up to 26 degrees away from the objects, tilted up to 6 degrees.
- **20 % free views** 0.3 to 1.5 m above the objects, looking down at them.
- **Light, new for every view:** the sun from any direction 20 to 85 degrees high,
  intensity 0.5 to 1.6, from warm to cool white, with shadows; four lamps, each on in 35 % of
  the pictures.

**Labels** come from Gazebo itself: every block, the Mustika and every Building Spot is a model
of its own with a label number (Gazebo makes one box per model), and three extra cameras at the same place give each object's visible box, its
whole box and a picture of which class each pixel shows. A box is kept if it is at least
12 pixels wide and high, and at least 25 % of its whole box shows its class. So an object that
is mostly hidden, or mostly outside the picture, is not labelled.

**Split:** 70 % train, 20 % val, 10 % test, by scene: the four views of one scene are always in
the same split, so the test set never contains a near copy of a training picture.

### Augmentation plan for training

The dataset is saved without augmentation; it is added while training, so each epoch looks
different. With [Ultralytics YOLO](https://docs.ultralytics.com/modes/train/#augmentation-settings-and-hyperparameters):

| Augmentation | Setting | Why |
|---|---|---|
| Colour (HSV) | `hsv_h=0.015 hsv_s=0.6 hsv_v=0.5` | Venue light and camera white balance; the hue stays small so red stays red and blue stays blue |
| Mosaic | `mosaic=1.0`, off for the last 10 epochs | Many objects, small objects, new backgrounds |
| Scale and shift | `scale=0.5 translate=0.1` | Distance to the blocks |
| Left-right flip | `fliplr=0.5` | The field is mirror-symmetric; colours do not change |
| Up-down flip, rotation | `flipud=0`, `degrees=0` | The camera is level and blocks stand on floors |
| Cut-outs | Albumentations `CoarseDropout`, 30 % | More partial occlusion |
| Blur, noise, JPEG | Albumentations, 10 % each | A moving robot, a real sensor, compressed video |
| Rare classes | Only if the Mustika or Building Spots score clearly lower: list their pictures twice in the training list | Class balance |

**From simulation to the real robot:** these pictures are cleaner than real ones. As soon as there
are real blocks, take a few hundred D435i pictures of them, label them, add them to training and
judge the detector **only on real pictures**. Good scores on the simulated test set say little
about the real robot.

### Limits

- Plain colours: no cardboard texture, print or wear, and no reflections from the floor.
- A perfect camera: no noise, motion blur, lens distortion or exposure changes. Depth has no holes
  or noise, unlike a real D435i.
- Distractors are simple shapes; there are no real robots or people.
- When two objects of the same class overlap, both are counted as visible pixels, so a hidden
  object may keep its label a little too often.
- The robot camera is always level within 6 degrees; if the real camera is tilted, change
  `scene.py`.
- A long run gets slower: from 7.6 to 3.6 pictures per second over 6000 pictures. Gazebo's
  memory stays the same; the time is spent inside Gazebo while it renders. The cause is not
  found yet.

| File | Contents |
|---|---|
| `scripts/make_dataset` | The command |
| `symbiote_perception/dataset/scene.py` | Random scenes, views and light; the arena's floors |
| `symbiote_perception/dataset/world.py` | The world: labels, distractors, lamps, camera rig |
| `symbiote_perception/dataset/render.py` | Talking to Gazebo, catching matching pictures |
| `symbiote_perception/dataset/labels.py` | YOLO labels, visibility, split, class balance |
| `test/test_dataset.py` | Scenes, labels, world; seconds, no Gazebo |
| `test/test_make_dataset.py` | Makes 32 pictures in Gazebo and checks them |
