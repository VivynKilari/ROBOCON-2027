# Labelled dataset from the Gazebo arena: design

## Why
Train the real Builder Robot's block detector (YOLO) for the Stage I document and the match.
The pictures must look like the robot's own D435i: 848 x 480, 69 degree field of view, 0.21 m
above the floor (Level 1 or ground).

## Goals
- One command makes the whole dataset, reproducible from one seed.
- Each picture: random robot pose, lighting, block positions and orientations, stacks,
  partial occlusion and distractors.
- Saves RGB (PNG), depth (16-bit PNG, millimetres), YOLO labels; train/val/test 70/20/10.
- Five classes: 0 earth_red, 1 earth_blue, 2 sky, 3 mustika, 4 building_spot
  (confirmed by the user).
- README section with size, class balance (measured) and the augmentation plan.

## Non-goals
Training a model; real pictures; the localization work (parked).

## Approaches
1. **Gazebo label system + bounding-box and segmentation cameras (chosen).** Gazebo gives the
   boxes itself, with occlusion. Moving static models with `set_pose_vector` re-renders (checked
   in a spike).
2. Project 3D boxes into the image by hand: no occlusion handling, more code.
3. Segmentation only, boxes from masks: same-class neighbours merge into one box.

## Design
- `symbiote_perception/scripts/make_dataset` + Python module `symbiote_perception/dataset/`.
- A dataset world: the arena from `generate_world.py` with all objects static, label plugins on
  blocks, Mustika and Building Spot visuals, distractor models, extra lights, and a free camera
  model with rgbd, bounding-box (visible and full) and semantic segmentation cameras at the same
  pose.
- Scenes: one block layout per scene, 4 camera views per scene. The split is by scene, so near
  copies never land in two splits.
- Camera: 80 % at robot camera height from a random robot pose where the robot can stand
  (`field.py`), with small tilt jitter; 20 % free views 0.3 to 1.5 m high looking down.
- Blocks: some are moved in front of the camera (0.4 to 6 m, inside the view), on the floor,
  on Building Spots or stacked up to 3; random yaw; Sky Blocks on one of 6 faces. The rest stay
  in their storage places.
- Lighting: sun direction, intensity and colour, plus point lights switched on and off, through
  the `light_config` service.
- Distractors: boxes, cones, cylinders and person-sized shapes, some red or blue on purpose,
  placed partly between camera and blocks.
- Filtering: a box is dropped if it is under 12 pixels on a side, or if fewer than 25 % of its
  full box's area shows the class in the segmentation picture.
- Sync: Gazebo stays paused; after moving things, it is stepped by two camera periods and the
  last full set of pictures is taken. (Running freely, it made pictures faster than they could be
  read; they piled up and the run slowed from 6 to under 2 pictures per second.)
- Gazebo makes one box per model: each Building Spot is moved out of its level into a model of
  its own. (Left in the level, all spots of a level got one box.)

## Left to the builder
Exact number of distractors, light ranges, test sizes.
